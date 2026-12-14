/* race_core.c - see race_core.h. Logic ported from prototype/index.html:
 * Catmull-Rom centreline resampled every 2 m, curvature smoothing,
 * bicycle model with grip limit, surface model, colliders, pure-pursuit
 * autopilot, checkpoint lap detection, outward roll / pitch targets.
 * Added for the game: countdown / laps / finish race flow, analog input.
 */
#include "race_core.h"
#include <math.h>
#include <string.h>

float race_clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

float race_ang_diff(float a, float b) {
    float d = a - b;
    while (d > (float)M_PI) d -= 2.0f * (float)M_PI;
    while (d < -(float)M_PI) d += 2.0f * (float)M_PI;
    return d;
}
static float lerpf(float a, float b, float t) { return a + (b - a) * t; }
static float hashf(float n) {
    float x = sinf(n * 127.1f + 311.7f) * 43758.5453f;
    return x - floorf(x);
}

/* Control points of the course centreline [m], verbatim from prototype. */
static const float CTRL[][2] = {
    {0,-250},{170,-230},{300,-130},{290,10},{175,55},{205,175},{95,270},
    {-70,255},{-125,140},{-255,175},{-330,35},{-285,-125},{-165,-195}
};
#define NCTRL ((int)(sizeof(CTRL) / sizeof(CTRL[0])))

static void catmull(const float *p0, const float *p1, const float *p2,
                    const float *p3, float t, float *out) {
    float t2 = t * t, t3 = t2 * t;
    for (int i = 0; i < 2; i++) {
        out[i] = 0.5f * ((2.0f * p1[i]) + (-p0[i] + p2[i]) * t +
                 (2.0f * p0[i] - 5.0f * p1[i] + 4.0f * p2[i] - p3[i]) * t2 +
                 (-p0[i] + 3.0f * p1[i] - 3.0f * p2[i] + p3[i]) * t3);
    }
}

static bool in_rect(float x, float y, float x0, float x1, float y0, float y1, float pad) {
    return x >= x0 - pad && x <= x1 + pad && y >= y0 - pad && y <= y1 + pad;
}

void course_init(course_t *c, collider_t *colliders, int *n_colliders) {
    /* Dense Catmull-Rom polyline, then resample at COURSE_DS spacing. */
    enum { RAW_PER_SEG = 90, RAW_MAX = 13 * 90 };
    static float raw[RAW_MAX][2];
    static float cum[RAW_MAX + 1];
    int nraw = 0;
    for (int i = 0; i < NCTRL; i++) {
        const float *p0 = CTRL[(i - 1 + NCTRL) % NCTRL];
        const float *p1 = CTRL[i];
        const float *p2 = CTRL[(i + 1) % NCTRL];
        const float *p3 = CTRL[(i + 2) % NCTRL];
        for (int j = 0; j < RAW_PER_SEG; j++)
            catmull(p0, p1, p2, p3, (float)j / RAW_PER_SEG, raw[nraw++]);
    }
    cum[0] = 0;
    for (int i = 1; i <= nraw; i++) {
        float *a = raw[i - 1], *b = raw[i % nraw];
        cum[i] = cum[i - 1] + hypotf(b[0] - a[0], b[1] - a[1]);
    }
    c->length = cum[nraw];
    c->n = (int)(c->length / COURSE_DS);
    if (c->n > COURSE_MAX_PTS) c->n = COURSE_MAX_PTS;
    int seg = 0;
    for (int k = 0; k < c->n; k++) {
        float target = k * COURSE_DS;
        while (seg < nraw - 1 && cum[seg + 1] < target) seg++;
        float span = (cum[seg + 1] - cum[seg]);
        if (span == 0) span = 1;
        float f = (target - cum[seg]) / span;
        float *pa = raw[seg % nraw], *pb = raw[(seg + 1) % nraw];
        c->pts[k].x = lerpf(pa[0], pb[0], f);
        c->pts[k].y = lerpf(pa[1], pb[1], f);
        c->pts[k].h = 0; c->pts[k].k = 0;
    }
    int n = c->n;
    for (int m = 0; m < n; m++) {
        course_pt_t *pn = &c->pts[(m + 2) % n], *pp = &c->pts[(m - 2 + n) % n];
        c->pts[m].h = atan2f(pn->y - pp->y, pn->x - pp->x);
    }
    for (int m = 0; m < n; m++)
        c->pts[m].k = race_ang_diff(c->pts[(m + 3) % n].h,
                                    c->pts[(m - 3 + n) % n].h) / (6.0f * COURSE_DS);
    for (int pass = 0; pass < 3; pass++) {
        static float ks[COURSE_MAX_PTS];
        for (int m = 0; m < n; m++) ks[m] = c->pts[m].k;
        for (int m = 0; m < n; m++) {
            float sum = 0;
            for (int o = -5; o <= 5; o++) sum += ks[(m + o + n) % n];
            c->pts[m].k = sum / 11.0f;
        }
    }

    /* Colliders: corner tire stacks / signs / poles, trees, parked cars,
     * grandstand. Placement rules ported from the prototype. */
    int nc = 0;
    #define ADD_COL(cx, cy, cr) do { if (nc < MAX_COLLIDERS) { \
        colliders[nc].x = (cx); colliders[nc].y = (cy); \
        colliders[nc].r = (cr); nc++; } } while (0)
    for (int i = 0; i * 16 < (int)c->length; i++) {
        course_pt_t tp = course_at(c, i * 16.0f);
        float rvx = -sinf(tp.h), rvy = cosf(tp.h);
        float r = hashf((float)i);
        if (fabsf(tp.k) > 0.0075f) {
            float out = (tp.k > 0) ? -1.0f : 1.0f;
            ADD_COL(tp.x + rvx * out * 9.4f, tp.y + rvy * out * 9.4f, 1.25f);
            if (r > 0.55f)
                ADD_COL(tp.x + rvx * out * 11.8f, tp.y + rvy * out * 11.8f, 0.35f);
        }
        if (i % 3 == 0) {
            float side = (i % 6 == 0) ? 1.0f : -1.0f;
            float px = tp.x + rvx * side * 11.6f, py = tp.y + rvy * side * 11.6f;
            if (!in_rect(px, py, PARK_X0, PARK_X1, PARK_Y0, PARK_Y1, 2) &&
                !in_rect(px, py, LANE_X0, LANE_X1, LANE_Y0, LANE_Y1, 2))
                ADD_COL(px, py, 0.35f);
        }
    }
    for (int ti = 0; ti < 340; ti++) {
        float gx = -430.0f + hashf(ti * 3 + 11) * 840.0f;
        float gy = -350.0f + hashf(ti * 5 + 23) * 720.0f;
        if (course_nearest(c, gx, gy).dist < 16.0f) continue;
        if (in_rect(gx, gy, PARK_X0, PARK_X1, PARK_Y0, PARK_Y1, 7)) continue;
        if (in_rect(gx, gy, LANE_X0, LANE_X1, LANE_Y0, LANE_Y1, 7)) continue;
        if (fabsf(gx - 55.0f) < 35.0f && fabsf(gy + 286.0f) < 15.0f) continue;
        ADD_COL(gx, gy, 0.65f);
    }
    for (int bay = 0; bay < 9; bay++) {
        float bx = 42.0f + bay * 12.2f;
        if (hashf(bay * 13 + 5) > 0.32f) ADD_COL(bx, PARK_Y0 + 7.5f, 2.0f);
        if (hashf(bay * 17 + 9) > 0.38f) ADD_COL(bx + 5.0f, PARK_Y1 - 7.5f, 2.0f);
    }
    ADD_COL(55.0f - 18.0f, -286.0f, 6.5f);
    ADD_COL(55.0f, -286.0f, 6.5f);
    ADD_COL(55.0f + 18.0f, -286.0f, 6.5f);
    #undef ADD_COL
    *n_colliders = nc;
}

static float wrap_s(const course_t *c, float s) {
    float r = fmodf(s, c->length);
    return r < 0 ? r + c->length : r;
}

course_pt_t course_at(const course_t *c, float s) {
    float u = wrap_s(c, s) / COURSE_DS;
    int i0 = ((int)floorf(u)) % c->n, i1 = (i0 + 1) % c->n;
    float f = u - floorf(u);
    const course_pt_t *A = &c->pts[i0], *B = &c->pts[i1];
    course_pt_t out;
    out.x = lerpf(A->x, B->x, f);
    out.y = lerpf(A->y, B->y, f);
    out.h = A->h + race_ang_diff(B->h, A->h) * f;
    out.k = lerpf(A->k, B->k, f);
    return out;
}

float course_kappa_at(const course_t *c, float s) { return course_at(c, s).k; }

nearest_t course_nearest(const course_t *c, float x, float y) {
    float best = 1e18f; int bi = 0;
    for (int i = 0; i < c->n; i++) {
        float dx = x - c->pts[i].x, dy = y - c->pts[i].y;
        float d2 = dx * dx + dy * dy;
        if (d2 < best) { best = d2; bi = i; }
    }
    const course_pt_t *p = &c->pts[bi];
    float rvx = -sinf(p->h), rvy = cosf(p->h);
    nearest_t out;
    out.s = bi * COURSE_DS;
    out.dist = sqrtf(best);
    out.signed_lat = (x - p->x) * rvx + (y - p->y) * rvy;
    out.h = p->h; out.k = p->k;
    return out;
}

surface_t surface_at(float x, float y, const nearest_t *near) {
    if (near->dist <= ROAD_HALF)
        return (surface_t){SURF_ASPHALT, 1.0f, 0.0f, 60.0f};
    if (in_rect(x, y, PARK_X0, PARK_X1, PARK_Y0, PARK_Y1, 0) ||
        in_rect(x, y, LANE_X0, LANE_X1, LANE_Y0, LANE_Y1, 0))
        return (surface_t){SURF_PAVEMENT, 0.9f, 0.15f, 34.0f};
    if (near->dist <= ROAD_HALF + 2.8f)
        return (surface_t){SURF_GRAVEL, 0.65f, 1.1f, 25.0f};
    return (surface_t){SURF_GRASS, 0.55f, 2.3f, 17.0f};
}

void race_reset(race_state_t *st, const course_t *c, int total_laps) {
    memset(st, 0, sizeof(*st));
    course_pt_t p = course_at(c, 40.0f); /* start just past start line, as prototype */
    st->px = p.x; st->py = p.y; st->yaw = p.h;
    st->lap = 1;
    st->total_laps = total_laps > 0 ? total_laps : 3;
    st->best_lap = -1.0f;
    st->phase = RACE_COUNTDOWN;
    st->countdown = 3.0f;
    st->near = course_nearest(c, st->px, st->py);
    st->surface = surface_at(st->px, st->py, &st->near);
}

void race_start_countdown(race_state_t *st) {
    st->phase = RACE_COUNTDOWN;
    st->countdown = 3.0f;
    st->v = 0;
}

static float delta_max(float v) { return 0.58f / (1.0f + fabsf(v) * 0.045f); }

driver_input_t race_autopilot(const race_state_t *st, const course_t *c) {
    driver_input_t in = {0, 0, 0, true};
    float look = race_clampf(st->v * 3.2f, 40.0f, 190.0f), kmax = 0;
    for (float d = 10; d < look; d += 10) {
        float k = fabsf(course_kappa_at(c, st->near.s + d));
        if (k > kmax) kmax = k;
    }
    float v_target = kmax > 0.0004f ? sqrtf(0.88f * 9.81f / kmax) : 47.0f;
    v_target = race_clampf(v_target, 12.5f, 47.0f);
    float ahead = st->near.dist > 26.0f ? 8.0f
                                         : race_clampf(11.0f + st->v * 1.15f, 17.0f, 64.0f);
    course_pt_t tp = course_at(c, st->near.s + ahead);
    float dx = tp.x - st->px, dy = tp.y - st->py;
    float dist_t = fmaxf(hypotf(dx, dy), 4.0f);
    float err = race_ang_diff(atan2f(dy, dx), st->yaw);
    if (st->near.dist > ROAD_HALF) {
        v_target = fminf(v_target, st->surface.id == SURF_GRASS ? 15.0f : 21.0f);
        if (fabsf(err) > 0.75f) v_target = fminf(v_target, 8.5f);
    }
    float delta = atan2f(2.0f * 2.7f * sinf(err), dist_t);
    in.steer = race_clampf(delta / delta_max(st->v), -1.0f, 1.0f);
    if (st->v < v_target - 0.4f) in.throttle = race_clampf((v_target - st->v) / 6.0f, 0.25f, 1.0f);
    else if (st->v > v_target + 0.8f) in.brake = race_clampf((st->v - v_target) / 5.0f, 0.2f, 1.0f);
    return in;
}

void race_step(race_state_t *st, const course_t *c,
               const collider_t *colliders, int n_colliders,
               const driver_input_t *in_in, float dt) {
    st->tick++;
    driver_input_t in = *in_in;
    if (in.autopilot) in = race_autopilot(st, c);

    if (st->phase == RACE_COUNTDOWN) {
        st->countdown -= dt;
        in.throttle = 0; in.brake = 1.0f; /* held on the grid */
        if (st->countdown <= 0) { st->phase = RACE_RACING; st->countdown = 0; }
    }

    float steer_target = race_clampf(in.steer, -1.0f, 1.0f);
    float rate = (fabsf(steer_target) > fabsf(st->steer)) ? 5.5f : 8.0f;
    st->steer += race_clampf(steer_target - st->steer, -rate * dt, rate * dt);

    surface_t surf = st->surface;
    float v_prev = st->v, accel = 0;
    float throttle = race_clampf(in.throttle, 0, 1);
    float brake = race_clampf(in.brake, 0, 1);
    if (throttle > 0) {
        if (st->v < -0.1f) accel = throttle * 10.0f;
        else accel = throttle * 8.6f * fmaxf(0.0f, 1.0f - st->v / 60.0f);
    }
    if (brake > 0) {
        if (st->v > 0.15f) accel -= brake * 11.5f;
        else if (st->phase == RACE_RACING) accel -= brake * 4.6f * fmaxf(0.0f, 1.0f + st->v / 9.0f);
    }
    accel -= 0.010f * st->v + 0.00032f * st->v * fabsf(st->v);
    accel -= surf.roll * (st->v > 0 ? 1.0f : (st->v < 0 ? -1.0f : 0.0f)) *
             fminf(1.0f, fabsf(st->v) / 3.0f);
    if (st->v > surf.cap) accel -= (st->v - surf.cap) * 0.45f;
    if (st->v < -9.0f) accel += (-9.0f - st->v) * 0.8f;
    st->v += accel * dt;
    if (st->phase == RACE_COUNTDOWN) st->v = 0;
    if (fabsf(st->v) < 0.04f && throttle == 0 && brake == 0) st->v = 0;

    /* Bicycle model with grip limit. Nothing pulls the car to the course. */
    float delta = st->steer * delta_max(st->v);
    float desired_yaw_rate = st->v / 2.7f * tanf(delta);
    float max_yaw_rate = fminf(1.2f, surf.mu * 9.81f / fmaxf(fabsf(st->v), 4.0f));
    float yaw_rate_t = race_clampf(desired_yaw_rate, -max_yaw_rate, max_yaw_rate);
    st->yaw_rate += (yaw_rate_t - st->yaw_rate) * (1.0f - expf(-dt * 9.0f));
    if (fabsf(st->v) < 0.05f) st->yaw_rate = 0;
    float yaw_mid = st->yaw + st->yaw_rate * dt / 2.0f;
    st->yaw = race_ang_diff(st->yaw + st->yaw_rate * dt, 0);
    st->px += cosf(yaw_mid) * st->v * dt;
    st->py += sinf(yaw_mid) * st->v * dt;

    for (int i = 0; i < n_colliders; i++) {
        float cdx = st->px - colliders[i].x, cdy = st->py - colliders[i].y;
        float rr = colliders[i].r + 1.05f, d2 = cdx * cdx + cdy * cdy;
        if (d2 < rr * rr && d2 > 0.0001f) {
            float cd = sqrtf(d2);
            st->px = colliders[i].x + cdx / cd * rr;
            st->py = colliders[i].y + cdy / cd * rr;
            float into = cosf(st->yaw) * cdx / cd + sinf(st->yaw) * cdy / cd;
            if (into * st->v < 0) st->v *= 0.3f;
        }
    }

    float long_raw = ((st->v - v_prev) / fmaxf(dt, 0.001f)) / 9.81f;
    st->long_g += (race_clampf(long_raw, -1.4f, 1.2f) - st->long_g) *
                  (1.0f - expf(-dt * 6.0f));
    float lat_raw = st->v * st->yaw_rate / 9.81f;
    st->lat_g += (lat_raw - st->lat_g) * (1.0f - expf(-dt * 7.0f));

    nearest_t near_prev = st->near;
    st->near = course_nearest(c, st->px, st->py);
    st->surface = surface_at(st->px, st->py, &st->near);
    st->wrong_way = st->near.dist < ROAD_HALF + 3.0f && fabsf(st->v) > 3.0f &&
                    cosf(race_ang_diff(st->yaw, st->near.h)) < -0.5f;

    if (st->phase == RACE_RACING) {
        st->race_time += dt;
        st->lap_time += dt;
        if (st->near.dist < ROAD_HALF + 2.0f &&
            st->near.s > c->length * 0.4f && st->near.s < c->length * 0.65f)
            st->checkpoint = true;
        if (st->checkpoint && st->near.dist < ROAD_HALF + 2.0f &&
            near_prev.s > c->length - 60.0f && st->near.s < 60.0f &&
            cosf(race_ang_diff(st->yaw, st->near.h)) > 0.5f) {
            if (st->best_lap < 0 || st->lap_time < st->best_lap)
                st->best_lap = st->lap_time;
            st->lap_time = 0;
            st->checkpoint = false;
            if (st->lap >= st->total_laps) st->phase = RACE_FINISHED;
            else st->lap++;
        }
    }

    /* Visual tilt targets (software only).
     * roll + = right side down. Right turn (lat_g > 0) rolls the body
     * OUTWARD to the left: roll negative, opposite the steering.
     * pitch + = nose up: acceleration squats, braking dives. */
    float roll_t = race_clampf(-st->lat_g * 4.3f, -10.0f, 10.0f);
    float pitch_t = race_clampf(st->long_g * 7.5f, -8.0f, 8.0f);
    float f = 1.0f - expf(-dt * 4.6f);
    st->roll_deg += (roll_t - st->roll_deg) * f;
    st->pitch_deg += (pitch_t - st->pitch_deg) * f;
}
