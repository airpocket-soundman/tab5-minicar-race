/* app_main.c - Tab5 x2 minicar race firmware entry point.
 *
 * One firmware image for both units. Role (FLAT/FRONT) is negotiated
 * over the Port A UART link at boot, seeded by an NVS preference
 * (set once per unit; see README). FLAT runs the simulation, reads
 * the USB gamepad / touch, renders the flat road view, and streams
 * 36-byte state packets at 60 Hz. FRONT renders the forward view
 * from received state with extrapolation. If no peer appears within
 * the negotiation window, the unit runs single-unit (flat view +
 * autopilot available), so one Tab5 alone is still playable.
 *
 * Link wiring (straight Grove cable, 5V wire REMOVED):
 *   FLAT  TX=GPIO53 (yellow)  RX=GPIO54 (white)
 *   FRONT TX=GPIO54 (white)   RX=GPIO53 (yellow)
 *   GND black to GND. Do not connect red 5V between powered units.
 */
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "sdkconfig.h"

#include "race_core.h"
#include "render.h"
#include "link_proto.h"
#include "display_tab5.h"
#include "usb_gamepad.h"

static const char *TAG = "tab5_race";

#define LINK_UART UART_NUM_1
#define PORT_A_GPIO_YELLOW 53
#define PORT_A_GPIO_WHITE  54
#define SIM_DT (1.0f / 60.0f)
#define LINK_TIMEOUT_US (500 * 1000)   /* front: waiting screen after 0.5 s */
#define NEGOTIATE_MS 3000

static course_t s_course;
static collider_t s_colliders[MAX_COLLIDERS];
static int s_n_colliders;
static race_state_t s_state;
static unit_role_t s_role = ROLE_UNDECIDED;
static uint32_t s_boot_id;
static bool s_autopilot = false;
static bool s_show_fps = true;

/* ---------- NVS role preference ---------- */
static unit_role_t load_role_pref(void) {
    nvs_handle_t h;
    unit_role_t pref = ROLE_UNDECIDED;
    if (nvs_open("tab5race", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v = 0;
        if (nvs_get_u8(h, "role_pref", &v) == ESP_OK && v <= ROLE_FRONT)
            pref = (unit_role_t)v;
        nvs_close(h);
    }
#if CONFIG_TAB5_RACE_ROLE_FLAT
    if (pref == ROLE_UNDECIDED) pref = ROLE_FLAT;
#elif CONFIG_TAB5_RACE_ROLE_FRONT
    if (pref == ROLE_UNDECIDED) pref = ROLE_FRONT;
#endif
    return pref;
}

/* ---------- UART link ---------- */
static void link_uart_init(int tx_gpio, int rx_gpio) {
    uart_config_t cfg = {
        .baud_rate = CONFIG_TAB5_RACE_LINK_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(LINK_UART, 1024, 1024, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(LINK_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(LINK_UART, tx_gpio, rx_gpio,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

/* Reconfigure pins after role is known (TX/RX swap per role). */
static void link_uart_set_role(unit_role_t role) {
    int tx = role == ROLE_FLAT ? PORT_A_GPIO_YELLOW : PORT_A_GPIO_WHITE;
    int rx = role == ROLE_FLAT ? PORT_A_GPIO_WHITE : PORT_A_GPIO_YELLOW;
    uart_set_pin(LINK_UART, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

/* Byte-stream packet framer: resync on magic, fixed 36-byte frames. */
typedef struct {
    uint8_t buf[LINK_PACKET_SIZE];
    int pos;
} framer_t;

static bool framer_feed(framer_t *f, uint8_t byte, uint8_t out[LINK_PACKET_SIZE]) {
    if (f->pos == 0 && byte != LINK_MAGIC0) return false;
    if (f->pos == 1 && byte != LINK_MAGIC1) { f->pos = byte == LINK_MAGIC0 ? 1 : 0; return false; }
    f->buf[f->pos++] = byte;
    if (f->pos == LINK_PACKET_SIZE) {
        memcpy(out, f->buf, LINK_PACKET_SIZE);
        f->pos = 0;
        return true;
    }
    return false;
}

/* Negotiate role: broadcast HELLO with both pin assignments tried in
 * turn (we do not yet know which pin the peer transmits on, so listen
 * on one pin while transmitting on the other, then swap halfway).
 * Once a peer HELLO is heard, both sides compute the same role via
 * link_negotiate_role(). Returns ROLE_UNDECIDED on timeout. */
static unit_role_t negotiate_role(unit_role_t my_pref) {
    framer_t fr = {0};
    int64_t deadline = esp_timer_get_time() + NEGOTIATE_MS * 1000LL;
    int64_t swap_at = esp_timer_get_time() + (NEGOTIATE_MS / 2) * 1000LL;
    bool swapped = false;
    /* Phase 1: TX yellow / RX white (as if FLAT). */
    link_uart_set_role(ROLE_FLAT);
    while (esp_timer_get_time() < deadline) {
        uint8_t pkt[LINK_PACKET_SIZE];
        link_encode_hello(pkt, s_boot_id, my_pref);
        uart_write_bytes(LINK_UART, pkt, LINK_PACKET_SIZE);
        uint8_t rx[64];
        int n = uart_read_bytes(LINK_UART, rx, sizeof(rx), pdMS_TO_TICKS(50));
        for (int i = 0; i < n; i++) {
            uint8_t frame[LINK_PACKET_SIZE];
            if (framer_feed(&fr, rx[i], frame)) {
                uint32_t peer_id;
                unit_role_t peer_pref;
                if (link_decode_hello(frame, &peer_id, &peer_pref) &&
                    peer_id != s_boot_id) {
                    unit_role_t role = link_negotiate_role(
                        my_pref, s_boot_id, peer_pref, peer_id);
                    ESP_LOGI(TAG, "peer boot_id=%08lx pref=%d -> my role=%d",
                             (unsigned long)peer_id, peer_pref, role);
                    /* Keep announcing briefly so the peer also hears us
                     * on the pin it is currently listening to. */
                    for (int k = 0; k < 10; k++) {
                        link_encode_hello(pkt, s_boot_id, my_pref);
                        uart_write_bytes(LINK_UART, pkt, LINK_PACKET_SIZE);
                        vTaskDelay(pdMS_TO_TICKS(20));
                    }
                    return role;
                }
            }
        }
        if (!swapped && esp_timer_get_time() > swap_at) {
            swapped = true;
            fr.pos = 0;
            link_uart_set_role(ROLE_FRONT); /* TX white / RX yellow */
        }
    }
    ESP_LOGW(TAG, "no peer found; single-unit mode");
    return ROLE_UNDECIDED;
}

/* ---------- input ---------- */
static driver_input_t read_input(bool *btn_start, bool *btn_reset) {
    driver_input_t in = {0, 0, 0, s_autopilot};
    *btn_start = *btn_reset = false;
    gamepad_state_t pad;
    static gamepad_state_t prev_pad;
    if (usb_gamepad_poll(&pad)) {
        in.steer = pad.steer;
        in.throttle = pad.throttle;
        in.brake = pad.brake;
        /* Edge-triggered buttons (indices are 0-based here):
         * 7=Start/Menu, 6=Back/Select, 3=Y (autopilot), 2=X (FPS). */
        if (pad.buttons[7] && !prev_pad.buttons[7]) *btn_start = true;
        if (pad.buttons[6] && !prev_pad.buttons[6]) *btn_reset = true;
        if (pad.buttons[3] && !prev_pad.buttons[3]) s_autopilot = !s_autopilot;
        if (pad.buttons[2] && !prev_pad.buttons[2]) s_show_fps = !s_show_fps;
        prev_pad = pad;
        in.autopilot = s_autopilot;
        return in;
    }
    /* Touch fallback: left/right thirds steer, top-right throttle,
     * bottom-right brake. UNVERIFIED until touch driver is wired. */
    int tx, ty;
    if (display_touch(&tx, &ty)) {
        if (tx < TAB5_PANEL_W / 3) in.steer = -1;
        else if (tx > TAB5_PANEL_W * 2 / 3) in.steer = 1;
        if (ty < TAB5_PANEL_H / 2 && tx > TAB5_PANEL_W / 3) in.throttle = 1;
        if (ty >= TAB5_PANEL_H / 2 && tx > TAB5_PANEL_W / 3) in.brake = 1;
    }
    return in;
}

/* ---------- main loops ---------- */
static void run_flat(bool single_unit) {
    framer_t fr = {0};
    uint16_t seq = 0;
    int64_t next_tick = esp_timer_get_time();
    float fps_ema = 60.0f, frame_ms_ema = 16.7f;
    while (1) {
        int64_t t0 = esp_timer_get_time();
        bool btn_start, btn_reset;
        driver_input_t in = read_input(&btn_start, &btn_reset);
        if (btn_reset) {
            race_reset(&s_state, &s_course, 3);
        } else if (btn_start && s_state.phase == RACE_FINISHED) {
            race_reset(&s_state, &s_course, 3);
        }
        race_step(&s_state, &s_course, s_colliders, s_n_colliders, &in, SIM_DT);

        if (!single_unit) {
            uint8_t pkt[LINK_PACKET_SIZE];
            link_encode_state(pkt, &s_state, seq++, s_autopilot);
            uart_write_bytes(LINK_UART, pkt, LINK_PACKET_SIZE);
            /* Drain any peer traffic (ACK/heartbeat) to keep RX clean. */
            uint8_t rx[64];
            int n = uart_read_bytes(LINK_UART, rx, sizeof(rx), 0);
            uint8_t frame[LINK_PACKET_SIZE];
            for (int i = 0; i < n; i++) (void)framer_feed(&fr, rx[i], frame);
        }

        framebuffer_t fb = display_back_buffer();
        hud_t hud = {s_show_fps, fps_ema, frame_ms_ema, true};
        render_frame(&fb, VIEW_FLAT, &s_state, &s_course, &hud);
        display_present();

        int64_t now = esp_timer_get_time();
        float frame_ms = (now - t0) / 1000.0f;
        frame_ms_ema = frame_ms_ema * 0.9f + frame_ms * 0.1f;
        fps_ema = fps_ema * 0.9f + (frame_ms > 0 ? 1000.0f / frame_ms : 60) * 0.1f;
        next_tick += (int64_t)(SIM_DT * 1e6f);
        int64_t sleep_us = next_tick - esp_timer_get_time();
        if (sleep_us > 0) vTaskDelay(pdMS_TO_TICKS(sleep_us / 1000));
        else next_tick = esp_timer_get_time(); /* fell behind; resync */
    }
}

static void run_front(void) {
    framer_t fr = {0};
    link_state_t last;
    bool have_state = false;
    int64_t last_rx_us = 0;
    uint32_t last_tick = 0;
    float fps_ema = 60.0f, frame_ms_ema = 16.7f;
    while (1) {
        int64_t t0 = esp_timer_get_time();
        uint8_t rx[256];
        int n = uart_read_bytes(LINK_UART, rx, sizeof(rx), pdMS_TO_TICKS(2));
        for (int i = 0; i < n; i++) {
            uint8_t frame[LINK_PACKET_SIZE];
            if (framer_feed(&fr, rx[i], frame)) {
                link_state_t ls;
                if (link_decode_state(frame, &ls)) {
                    last = ls;
                    have_state = true;
                    last_rx_us = esp_timer_get_time();
                    last_tick = ls.tick;
                }
            }
        }
        int64_t now = esp_timer_get_time();
        bool link_ok = have_state && (now - last_rx_us) < LINK_TIMEOUT_US;
        if (have_state) {
            float age = (now - last_rx_us) / 1e6f;
            link_apply_state(&s_state, &last, age); /* capped extrapolation */
            s_state.near = course_nearest(&s_course, s_state.px, s_state.py);
            s_state.surface = surface_at(s_state.px, s_state.py, &s_state.near);
        }
        framebuffer_t fb = display_back_buffer();
        hud_t hud = {s_show_fps, fps_ema, frame_ms_ema, link_ok};
        render_frame(&fb, VIEW_FRONT, &s_state, &s_course, &hud);
        display_present();
        (void)last_tick;

        float frame_ms = (esp_timer_get_time() - t0) / 1000.0f;
        frame_ms_ema = frame_ms_ema * 0.9f + frame_ms * 0.1f;
        fps_ema = fps_ema * 0.9f + (frame_ms > 0 ? 1000.0f / frame_ms : 60) * 0.1f;
        /* Pace to ~60 fps; frame phase follows packet arrival because
         * we render the newest tick immediately after receiving it. */
        int64_t elapsed = esp_timer_get_time() - t0;
        if (elapsed < 16000) vTaskDelay(pdMS_TO_TICKS((16000 - elapsed) / 1000));
    }
}

void app_main(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }
    s_boot_id = esp_random();
    if (s_boot_id == 0) s_boot_id = 1;

    course_init(&s_course, s_colliders, &s_n_colliders);
    race_reset(&s_state, &s_course, 3);
    ESP_LOGI(TAG, "course %.0f m, %d pts, %d colliders",
             s_course.length, s_course.n, s_n_colliders);

    display_init();
    usb_gamepad_init();

    unit_role_t pref = load_role_pref();
    link_uart_init(PORT_A_GPIO_YELLOW, PORT_A_GPIO_WHITE);
    s_role = negotiate_role(pref);

    if (s_role == ROLE_FRONT) {
        link_uart_set_role(ROLE_FRONT);
        ESP_LOGI(TAG, "role: FRONT (forward view)");
        run_front();
    } else {
        bool single = (s_role == ROLE_UNDECIDED);
        link_uart_set_role(ROLE_FLAT);
        ESP_LOGI(TAG, "role: FLAT%s (road view + simulation)",
                 single ? " single-unit" : "");
        if (single) s_autopilot = false; /* player drives; Y toggles demo */
        run_flat(single);
    }
}
