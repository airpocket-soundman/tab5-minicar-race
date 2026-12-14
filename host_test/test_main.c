/* Host tests for platform-independent firmware code.
 * Build: make -C host_test run   (gcc, no ESP-IDF needed)
 * Covers: course build, autopilot lap + race flow, off-course driving,
 * seam projection consistency, link packet round-trip + negotiation,
 * HID descriptor parse/decode, renderer benchmark at 640x360/1280x720.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "../firmware/main/race_core.h"
#include "../firmware/main/render.h"
#include "../firmware/main/link_proto.h"
#include "../firmware/main/hid_gamepad.h"

static int failures = 0;
#define CHECK(cond, msg) do { \
    if (cond) printf("  ok   %s\n", msg); \
    else { printf("  FAIL %s\n", msg); failures++; } } while (0)

static course_t course;
static collider_t colliders[MAX_COLLIDERS];
static int n_colliders;

static void test_course_and_autopilot(void) {
    printf("[course + autopilot race]\n");
    course_init(&course, colliders, &n_colliders);
    printf("  course length %.1f m, %d pts, %d colliders\n",
           course.length, course.n, n_colliders);
    CHECK(course.length > 1500 && course.length < 2500, "course length sane");

    race_state_t st;
    race_reset(&st, &course, 1); /* 1-lap race */
    driver_input_t in = {0, 0, 0, true};
    float max_lat_g = 0, min_roll_in_right = 0;
    int ticks = 0;
    while (st.phase != RACE_FINISHED && ticks < 60 * 300) {
        race_step(&st, &course, colliders, n_colliders, &in, 1.0f / 60);
        ticks++;
        if (st.lat_g > max_lat_g) max_lat_g = st.lat_g;
        if (st.lat_g > 0.3f && st.roll_deg < min_roll_in_right)
            min_roll_in_right = st.roll_deg;
        if (st.near.dist > 60.0f) break; /* autopilot lost the course */
    }
    printf("  finished=%d ticks=%d (%.1f s) best_lap=%.2f max_lat_g=%.2f "
           "min_roll_in_right_turn=%.2f deg final_dist=%.1f m\n",
           st.phase == RACE_FINISHED, ticks, ticks / 60.0f, st.best_lap,
           max_lat_g, min_roll_in_right, st.near.dist);
    CHECK(st.phase == RACE_FINISHED, "autopilot completes 1-lap race (countdown->finish)");
    CHECK(st.best_lap > 30 && st.best_lap < 240, "lap time sane");
    CHECK(min_roll_in_right < -0.5f, "roll leans outward (opposite steering)");
}

static void test_off_course(void) {
    printf("[off-course spatial driving]\n");
    race_state_t st;
    race_reset(&st, &course, 3);
    st.phase = RACE_RACING;
    /* Drive straight-ish with full right lock off the road for 20 s:
     * car must leave the course (spatial, not rail) and slow on grass. */
    driver_input_t in = {0.4f, 1.0f, 0, false};
    float max_dist = 0;
    bool saw_grass = false;
    for (int i = 0; i < 60 * 20; i++) {
        race_step(&st, &course, colliders, n_colliders, &in, 1.0f / 60);
        if (st.near.dist > max_dist) max_dist = st.near.dist;
        if (st.surface.id == SURF_GRASS) saw_grass = true;
    }
    printf("  max_dist_from_centreline=%.1f m saw_grass=%d v=%.1f m/s\n",
           max_dist, saw_grass, st.v);
    CHECK(max_dist > ROAD_HALF + 5, "car can leave the course");
    CHECK(saw_grass, "grass surface detected off-course");
}

static void test_seam(void) {
    printf("[seam projection consistency]\n");
    const int widths[] = {640, 1280, 733};
    for (int wi = 0; wi < 3; wi++) {
        int w = widths[wi];
        float max_err = 0;
        for (float r = -30; r <= 30; r += 0.5f) {
            float xf = render_front_x(w, SEAM_D, r);
            float xl = render_flat_x(w, SEAM_D, r);
            float err = fabsf(xf - xl);
            if (err > max_err) max_err = err;
        }
        printf("  width=%d seam lateral scale=%.4f px/m max_x_err=%.6f px\n",
               w, render_seam_scale(w), max_err);
        CHECK(max_err < 0.001f, "front/flat x identical at seam");
    }
    /* Seam rows: flat top (d=SEAM_D -> y=0), front bottom (d=SEAM_D -> y=h). */
    float y_flat = render_flat_y(360, SEAM_D);
    float y_front = render_front_y(360, 360 * 0.415f, SEAM_D);
    printf("  flat seam y=%.3f (want 0), front seam y=%.3f (want 360)\n",
           y_flat, y_front);
    CHECK(fabsf(y_flat) < 0.01f && fabsf(y_front - 360) < 0.01f,
          "seam rows at screen edges");
    /* Car marker position is pose-independent by construction:
     * flat projection of fwd=0,right=0 is always screen centre x. */
    CHECK(fabsf(render_flat_x(640, 0, 0) - 320) < 0.001f,
          "minicar anchor fixed at flat screen centre");
}

static void test_link(void) {
    printf("[link protocol]\n");
    race_state_t st;
    race_reset(&st, &course, 3);
    st.phase = RACE_RACING;
    st.px = 123.45f; st.py = -67.89f; st.yaw = 1.234f; st.v = 23.4f;
    st.steer = -0.5f; st.lat_g = 0.42f; st.roll_deg = -1.8f;
    st.lap = 2; st.lap_time = 65.43f; st.tick = 123456;
    uint8_t pkt[LINK_PACKET_SIZE];
    link_encode_state(pkt, &st, 42, false);
    printf("  packet size=%d bytes\n", LINK_PACKET_SIZE);
    CHECK(LINK_PACKET_SIZE <= 40, "packet <= 40 bytes");
    link_state_t ls;
    CHECK(link_decode_state(pkt, &ls), "decode ok");
    printf("  round-trip px=%.2f py=%.2f yaw=%.3f v=%.1f lap=%d tick=%u\n",
           ls.px, ls.py, ls.yaw, ls.v, ls.lap, ls.tick);
    CHECK(fabsf(ls.px - 123.45f) < 0.01f && fabsf(ls.yaw - 1.234f) < 0.002f &&
          ls.lap == 2 && ls.tick == 123456, "round-trip values");
    pkt[10] ^= 0xFF;
    CHECK(!link_decode_state(pkt, &ls), "CRC rejects corrupted packet");

    /* Negotiation determinism: both sides agree. */
    unit_role_t a = link_negotiate_role(ROLE_UNDECIDED, 111, ROLE_UNDECIDED, 222);
    unit_role_t b = link_negotiate_role(ROLE_UNDECIDED, 222, ROLE_UNDECIDED, 111);
    CHECK(a == ROLE_FLAT && b == ROLE_FRONT, "auto negotiation complementary");
    a = link_negotiate_role(ROLE_FLAT, 999, ROLE_FRONT, 111);
    b = link_negotiate_role(ROLE_FRONT, 111, ROLE_FLAT, 999);
    CHECK(a == ROLE_FLAT && b == ROLE_FRONT, "preference negotiation complementary");
    a = link_negotiate_role(ROLE_FLAT, 111, ROLE_FLAT, 222);
    b = link_negotiate_role(ROLE_FLAT, 222, ROLE_FLAT, 111);
    CHECK(a == ROLE_FLAT && b == ROLE_FRONT, "conflicting prefs resolved by boot_id");

    /* Latency arithmetic (also in docs/design.md). */
    double ser_ms = LINK_PACKET_SIZE * 10.0 / LINK_BAUD_DEFAULT * 1000.0;
    printf("  serialization at %d baud: %.3f ms, bandwidth %.0f B/s at 60 Hz\n",
           LINK_BAUD_DEFAULT, ser_ms, LINK_PACKET_SIZE * 60.0);
    CHECK(ser_ms < 0.5, "serialization latency < 0.5 ms");
}

/* Minimal Xbox-style HID report descriptor: X,Y,Z,Rx,Ry,Rz axes
 * (16-bit, 0..65535), hat, 16 buttons, report ID 1. */
static const uint8_t test_desc[] = {
    0x05,0x01, 0x09,0x05, 0xA1,0x01, 0x85,0x01,
    0x05,0x01, 0x09,0x30,0x09,0x31,0x09,0x32,0x09,0x33,0x09,0x34,0x09,0x35,
    0x15,0x00, 0x26,0xFF,0xFF, 0x75,0x10, 0x95,0x06, 0x81,0x02,
    0x09,0x39, 0x15,0x00, 0x25,0x07, 0x75,0x04, 0x95,0x01, 0x81,0x42,
    0x75,0x04, 0x95,0x01, 0x81,0x03, /* padding to byte boundary */
    0x05,0x09, 0x19,0x01, 0x29,0x10, 0x15,0x00, 0x25,0x01,
    0x75,0x01, 0x95,0x10, 0x81,0x02,
    0xC0
};

static void test_hid(void) {
    printf("[hid gamepad parse/decode]\n");
    hid_layout_t layout;
    int n = hid_parse_descriptor(test_desc, sizeof(test_desc), &layout);
    printf("  fields=%d report_id=%d\n", n, layout.report_id);
    CHECK(n == 6 + 1 + 16, "descriptor field count");
    /* Report: ID, X=full right, Y=center, Z=0, Rx/Ry=center,
     * Rz=half, hat=0, buttons: A(1)+Start(8) */
    uint8_t report[1 + 12 + 1 + 2];
    memset(report, 0, sizeof(report));
    report[0] = 1;
    uint16_t axes[6] = {65535, 32768, 0, 32768, 32768, 32768};
    memcpy(report + 1, axes, 12);
    report[13] = 0;
    report[14] = (1 << 0) | (1 << 7);
    gamepad_state_t gs;
    CHECK(hid_decode_report(&layout, report, sizeof(report), &gs), "decode ok");
    printf("  steer=%.2f throttle=%.2f brake=%.2f btnA=%d btnStart=%d\n",
           gs.steer, gs.throttle, gs.brake, gs.buttons[0], gs.buttons[7]);
    CHECK(gs.steer > 0.95f, "full-right stick -> steer +1");
    CHECK(gs.throttle > 0.45f && gs.throttle < 0.55f, "RT half -> throttle 0.5");
    CHECK(gs.buttons[0] && gs.buttons[7], "buttons decoded");
    report[0] = 2;
    CHECK(!hid_decode_report(&layout, report, sizeof(report), &gs),
          "wrong report ID rejected");
}

static double bench_render(int w, int h, view_role_t role) {
    uint16_t *buf = malloc((size_t)w * h * sizeof(uint16_t));
    framebuffer_t fb = {buf, w, h, w};
    race_state_t st;
    race_reset(&st, &course, 3);
    st.phase = RACE_RACING;
    driver_input_t in = {0, 0, 0, true};
    /* Warm up into a representative pose at speed. */
    for (int i = 0; i < 60 * 20; i++)
        race_step(&st, &course, colliders, n_colliders, &in, 1.0f / 60);
    hud_t hud = {true, 60, 16.7f, true};
    const int frames = 120;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int i = 0; i < frames; i++) {
        race_step(&st, &course, colliders, n_colliders, &in, 1.0f / 60);
        render_frame(&fb, role, &st, &course, &hud);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double ms = ((t1.tv_sec - t0.tv_sec) * 1e3 +
                 (t1.tv_nsec - t0.tv_nsec) / 1e6) / frames;
    /* Touch the buffer so rendering cannot be optimized away. */
    volatile uint32_t sum = 0;
    for (int i = 0; i < w * h; i += 997) sum += buf[i];
    (void)sum;
    free(buf);
    return ms;
}

static void test_render_bench(void) {
    printf("[renderer benchmark, host CPU - indicative only]\n");
    double f1 = bench_render(640, 360, VIEW_FLAT);
    double f2 = bench_render(640, 360, VIEW_FRONT);
    double f3 = bench_render(1280, 720, VIEW_FLAT);
    double f4 = bench_render(1280, 720, VIEW_FRONT);
    printf("  640x360  flat %.3f ms/frame, front %.3f ms/frame\n", f1, f2);
    printf("  1280x720 flat %.3f ms/frame, front %.3f ms/frame\n", f3, f4);
    printf("  (host x86; ESP32-P4 will differ - see docs/design.md budget)\n");
    CHECK(f1 < 16.7 && f2 < 16.7, "640x360 within 60fps budget on host");
}

int main(void) {
    test_course_and_autopilot();
    test_off_course();
    test_seam();
    test_link();
    test_hid();
    test_render_bench();
    printf(failures ? "\n%d FAILURES\n" : "\nALL TESTS PASSED\n", failures);
    return failures ? 1 : 0;
}
