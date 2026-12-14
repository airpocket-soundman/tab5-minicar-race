/* render.c - span renderer. See render.h for the seam model.
 *
 * Ground polygons are generated in world space (grass checks, parking
 * lot, access lane, road strips with kerbs/edge lines/dashes, start
 * line), transformed to car coordinates, clipped at fwd = SEAM_D
 * (flat keeps fwd <= SEAM_D, front keeps fwd >= SEAM_D), projected,
 * and filled scanline by scanline in painter order (far to near by
 * layer then distance). Roll/pitch are visual only: front horizon
 * tilts by roll_deg and shifts by pitch_deg; flat view gets a lateral
 * shear that is exactly zero at the seam row so seam registration is
 * preserved.
 */
#include "render.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#define RGB565(r, g, b) ((uint16_t)(((r) & 0xF8) << 8 | ((g) & 0xFC) << 3 | ((b) >> 3)))
#define COL_SKY_TOP   RGB565(0x5f, 0x9e, 0xc9)
#define COL_SKY_BOT   RGB565(0xc7, 0xdd, 0xea)
#define COL_GRASS_A   RGB565(0x3d, 0x7a, 0x3a)
#define COL_GRASS_B   RGB565(0x35, 0x6e, 0x34)
#define COL_ROAD      RGB565(0x3a, 0x3f, 0x46)
#define COL_KERB_R    RGB565(0xc0, 0x39, 0x2b)
#define COL_KERB_W    RGB565(0xec, 0xec, 0xec)
#define COL_LINE      RGB565(0xf2, 0xf2, 0xf2)
#define COL_PAVE      RGB565(0x6b, 0x70, 0x76)
#define COL_PAVE_ALT  RGB565(0x62, 0x67, 0x6e)
#define COL_BLACK     RGB565(0x10, 0x10, 0x12)
#define COL_WHITE     RGB565(0xff, 0xff, 0xff)
#define COL_AMBER     RGB565(0xff, 0xb0, 0x20)
#define COL_RED       RGB565(0xe0, 0x30, 0x30)
#define COL_TEAL      RGB565(0x37, 0xd5, 0xc0)

float render_seam_scale(int w) { return SEAM_PF * (float)w; }
float render_front_scale(int w, float d) { return render_seam_scale(w) * SEAM_D / d; }
float render_flat_scale(int w, float d) {
    float u = SEAM_D - d;
    return render_seam_scale(w) * expf(u / (SEAM_D + 1.6f * u));
}
float render_front_y(int h, float horizon, float d) {
    return horizon + ((float)h - horizon) * powf(SEAM_D / d, 0.92f);
}
float render_flat_y(int h, float d) {
    float t = race_clampf((d - FLAT_BOT) / (SEAM_D - FLAT_BOT), 0, 1);
    return (float)h * (1.0f - powf(t, 1.18f));
}
float render_front_x(int w, float d, float r) {
    return w * 0.5f + r * render_front_scale(w, d);
}
float render_flat_x(int w, float d, float r) {
    return w * 0.5f + r * render_flat_scale(w, d);
}

/* ---------- span filler ---------- */
static void fill_span(framebuffer_t *fb, int y, int x0, int x1, uint16_t col) {
    if (y < 0 || y >= fb->h) return;
    if (x0 < 0) x0 = 0;
    if (x1 > fb->w) x1 = fb->w;
    uint16_t *row = fb->pixels + (size_t)y * fb->stride;
    for (int x = x0; x < x1; x++) row[x] = col;
}

/* Fill a convex-ish polygon given in screen coords (float). Scanline
 * edge walking with fixed-point x (16.16). */
static void fill_poly(framebuffer_t *fb, const float *xs, const float *ys,
                      int n, uint16_t col) {
    if (n < 3) return;
    float ymin = ys[0], ymax = ys[0];
    for (int i = 1; i < n; i++) {
        if (ys[i] < ymin) ymin = ys[i];
        if (ys[i] > ymax) ymax = ys[i];
    }
    int y0 = (int)ceilf(ymin - 0.5f), y1 = (int)floorf(ymax - 0.5f);
    if (y0 < 0) y0 = 0;
    if (y1 >= fb->h) y1 = fb->h - 1;
    for (int y = y0; y <= y1; y++) {
        float yc = y + 0.5f;
        float xa = 1e9f, xb = -1e9f;
        for (int i = 0; i < n; i++) {
            int j = (i + 1) % n;
            float ya = ys[i], yb = ys[j];
            if ((ya <= yc && yb > yc) || (yb <= yc && ya > yc)) {
                float t = (yc - ya) / (yb - ya);
                float x = xs[i] + (xs[j] - xs[i]) * t;
                if (x < xa) xa = x;
                if (x > xb) xb = x;
            }
        }
        if (xb > xa) fill_span(fb, y, (int)ceilf(xa - 0.5f),
                               (int)floorf(xb - 0.5f) + 1, col);
    }
}

/* ---------- ground polygon generation ---------- */
#define MAX_GROUND_POLYS 900
typedef struct {
    float wx[4], wy[4];   /* world coords */
    uint16_t col;
    int layer;            /* painter layer, higher drawn later */
    float dist2;          /* squared distance of centroid to car */
} ground_poly_t;

static ground_poly_t g_polys[MAX_GROUND_POLYS];
static int g_npolys;

static void add_poly(const race_state_t *st, const float wx[4],
                     const float wy[4], uint16_t col, int layer) {
    if (g_npolys >= MAX_GROUND_POLYS) return;
    ground_poly_t *p = &g_polys[g_npolys++];
    float cx = 0, cy = 0;
    for (int i = 0; i < 4; i++) {
        p->wx[i] = wx[i]; p->wy[i] = wy[i];
        cx += wx[i]; cy += wy[i];
    }
    cx *= 0.25f; cy *= 0.25f;
    float dx = cx - st->px, dy = cy - st->py;
    p->dist2 = dx * dx + dy * dy;
    p->col = col; p->layer = layer;
}

static void add_rect(const race_state_t *st, float x0, float y0,
                     float x1, float y1, uint16_t col, int layer) {
    float wx[4] = {x0, x1, x1, x0};
    float wy[4] = {y0, y0, y1, y1};
    add_poly(st, wx, wy, col, layer);
}

/* Strip between two centreline points at lateral offsets off_l..off_r. */
static void add_strip(const race_state_t *st, course_pt_t A, course_pt_t B,
                      float off_l, float off_r, uint16_t col, int layer) {
    float rax = -sinf(A.h), ray = cosf(A.h);
    float rbx = -sinf(B.h), rby = cosf(B.h);
    float wx[4] = {A.x + rax * off_l, B.x + rbx * off_l,
                   B.x + rbx * off_r, A.x + rax * off_r};
    float wy[4] = {A.y + ray * off_l, B.y + rby * off_l,
                   B.y + rby * off_r, A.y + ray * off_r};
    add_poly(st, wx, wy, col, layer);
}

static void build_ground(const race_state_t *st, const course_t *course) {
    g_npolys = 0;
    /* Grass checker cells 16 m, within 210 m (prototype). */
    const float cell = 16.0f;
    int gx0 = (int)floorf((st->px - 210) / cell), gx1 = (int)floorf((st->px + 210) / cell);
    int gy0 = (int)floorf((st->py - 210) / cell), gy1 = (int)floorf((st->py + 210) / cell);
    for (int gi = gx0; gi <= gx1; gi++)
        for (int gj = gy0; gj <= gy1; gj++) {
            float ccx = gi * cell + cell / 2, ccy = gj * cell + cell / 2;
            float dx = ccx - st->px, dy = ccy - st->py;
            if (dx * dx + dy * dy > 230.0f * 230.0f) continue;
            uint16_t col = ((gi + gj) & 1) ? COL_GRASS_A : COL_GRASS_B;
            add_rect(st, gi * cell, gj * cell, (gi + 1) * cell,
                     (gj + 1) * cell, col, 0);
        }
    /* Parking lot + access lane pavement. */
    add_rect(st, PARK_X0, PARK_Y0, PARK_X1, PARK_Y1, COL_PAVE, 1);
    add_rect(st, LANE_X0, LANE_Y0, LANE_X1, LANE_Y1, COL_PAVE_ALT, 1);

    /* Road strips: adaptive segment step by distance (prototype). */
    int idx = 0, guard = 0;
    while (guard++ < course->n * 2) {
        course_pt_t A = course->pts[idx];
        float dA = hypotf(A.x - st->px, A.y - st->py);
        int step = dA < 85 ? 1 : (dA < 175 ? 2 : 4);
        int jdx = (idx + step) % course->n;
        course_pt_t B = course->pts[jdx];
        if (dA < 260.0f) {
            float sA = idx * COURSE_DS;
            int seg_index = idx / step;
            /* kerbs */
            uint16_t kerb = (seg_index & 1) ? COL_KERB_R : COL_KERB_W;
            add_strip(st, A, B, -ROAD_HALF - 0.7f, -ROAD_HALF, kerb, 2);
            add_strip(st, A, B, ROAD_HALF, ROAD_HALF + 0.7f, kerb, 2);
            /* asphalt */
            add_strip(st, A, B, -ROAD_HALF, ROAD_HALF, COL_ROAD, 3);
            /* edge lines */
            add_strip(st, A, B, -ROAD_HALF + 0.25f, -ROAD_HALF + 0.55f, COL_LINE, 4);
            add_strip(st, A, B, ROAD_HALF - 0.55f, ROAD_HALF - 0.25f, COL_LINE, 4);
            /* centre dash every other 6 m block */
            if (((int)(sA / 6.0f) & 1) == 0)
                add_strip(st, A, B, -0.15f, 0.15f, COL_LINE, 4);
        }
        idx = jdx;
        if (idx == 0) break;
    }

    /* Start line checker at s=0. */
    course_pt_t sp = course_at(course, 0);
    float snx = -sinf(sp.h), sny = cosf(sp.h);
    float sfx = cosf(sp.h), sfy = sinf(sp.h);
    for (int r = 0; r < 2; r++)
        for (int cix = 0; cix < 12; cix++) {
            float o0 = -ROAD_HALF + cix * (ROAD_HALF * 2 / 12);
            float o1 = o0 + ROAD_HALF * 2 / 12;
            float a0 = (r - 1) * 1.1f, a1 = a0 + 1.1f;
            float wx[4], wy[4];
            const float offs[4][2] = {{a0, o0}, {a1, o0}, {a1, o1}, {a0, o1}};
            for (int i = 0; i < 4; i++) {
                wx[i] = sp.x + sfx * offs[i][0] + snx * offs[i][1];
                wy[i] = sp.y + sfy * offs[i][0] + sny * offs[i][1];
            }
            add_poly(st, wx, wy, ((r + cix) & 1) ? COL_WHITE : COL_BLACK, 5);
        }
}

/* Clip polygon in car coords (fwd,right) to fwd range; returns count. */
static int clip_fwd(float *fwd, float *rgt, int n, float min_f, float max_f) {
    float of[12], orr[12];
    for (int pass = 0; pass < 2; pass++) {
        float edge = pass == 0 ? min_f : max_f;
        int m = 0;
        for (int i = 0; i < n; i++) {
            int j = (i + n - 1) % n;
            bool cur_in = pass == 0 ? fwd[i] >= edge : fwd[i] <= edge;
            bool prv_in = pass == 0 ? fwd[j] >= edge : fwd[j] <= edge;
            if (cur_in != prv_in) {
                float t = (edge - fwd[j]) / ((fwd[i] - fwd[j]) != 0 ? (fwd[i] - fwd[j]) : 1e-9f);
                of[m] = edge;
                orr[m] = rgt[j] + (rgt[i] - rgt[j]) * t;
                m++;
            }
            if (cur_in) { of[m] = fwd[i]; orr[m] = rgt[i]; m++; }
        }
        n = m;
        memcpy(fwd, of, sizeof(float) * n);
        memcpy(rgt, orr, sizeof(float) * n);
        if (n == 0) break;
    }
    return n;
}

static int poly_cmp(const void *a, const void *b) {
    const ground_poly_t *pa = a, *pb = b;
    if (pa->layer != pb->layer) return pa->layer - pb->layer;
    if (pa->dist2 < pb->dist2) return 1;   /* far first within layer */
    if (pa->dist2 > pb->dist2) return -1;
    return 0;
}
#include <stdlib.h>

static void draw_ground(framebuffer_t *fb, view_role_t role,
                        const race_state_t *st, float horizon) {
    qsort(g_polys, g_npolys, sizeof(ground_poly_t), poly_cmp);
    float cyaw = cosf(st->yaw), syaw = sinf(st->yaw);
    float min_f = role == VIEW_FRONT ? SEAM_D : FLAT_BOT - 6.0f;
    float max_f = role == VIEW_FRONT ? 320.0f : SEAM_D;
    /* Flat-view roll shear: zero at seam row (y=0), grows downward. */
    float shear = role == VIEW_FLAT ? -st->roll_deg * 0.35f : 0.0f;
    for (int i = 0; i < g_npolys; i++) {
        ground_poly_t *p = &g_polys[i];
        float fwd[12], rgt[12];
        for (int k = 0; k < 4; k++) {
            float dx = p->wx[k] - st->px, dy = p->wy[k] - st->py;
            fwd[k] = dx * cyaw + dy * syaw;
            rgt[k] = -dx * syaw + dy * cyaw;
        }
        int n = clip_fwd(fwd, rgt, 4, min_f, max_f);
        if (n < 3) continue;
        float xs[12], ys[12];
        for (int k = 0; k < n; k++) {
            if (role == VIEW_FRONT) {
                xs[k] = render_front_x(fb->w, fwd[k], rgt[k]);
                ys[k] = render_front_y(fb->h, horizon, fwd[k]);
            } else {
                ys[k] = render_flat_y(fb->h, fwd[k]);
                xs[k] = render_flat_x(fb->w, fwd[k], rgt[k]) +
                        shear * (ys[k] / (float)fb->h);
            }
        }
        fill_poly(fb, xs, ys, n, p->col);
    }
}

/* ---------- tiny 5x7 font (subset) ---------- */
static const char *font_glyph(char c, char rows[7][6]) {
    /* Minimal hand-made glyphs for HUD: digits and a few letters. */
    static const struct { char c; const char *r[7]; } G[] = {
        {'0',{"01110","10001","10011","10101","11001","10001","01110"}},
        {'1',{"00100","01100","00100","00100","00100","00100","01110"}},
        {'2',{"01110","10001","00001","00010","00100","01000","11111"}},
        {'3',{"11111","00010","00100","00010","00001","10001","01110"}},
        {'4',{"00010","00110","01010","10010","11111","00010","00010"}},
        {'5',{"11111","10000","11110","00001","00001","10001","01110"}},
        {'6',{"00110","01000","10000","11110","10001","10001","01110"}},
        {'7',{"11111","00001","00010","00100","01000","01000","01000"}},
        {'8',{"01110","10001","10001","01110","10001","10001","01110"}},
        {'9',{"01110","10001","10001","01111","00001","00010","01100"}},
        {'A',{"01110","10001","10001","11111","10001","10001","10001"}},
        {'B',{"11110","10001","10001","11110","10001","10001","11110"}},
        {'C',{"01110","10001","10000","10000","10000","10001","01110"}},
        {'D',{"11100","10010","10001","10001","10001","10010","11100"}},
        {'E',{"11111","10000","10000","11110","10000","10000","11111"}},
        {'F',{"11111","10000","10000","11110","10000","10000","10000"}},
        {'G',{"01110","10001","10000","10111","10001","10001","01111"}},
        {'H',{"10001","10001","10001","11111","10001","10001","10001"}},
        {'I',{"01110","00100","00100","00100","00100","00100","01110"}},
        {'K',{"10001","10010","10100","11000","10100","10010","10001"}},
        {'L',{"10000","10000","10000","10000","10000","10000","11111"}},
        {'M',{"10001","11011","10101","10101","10001","10001","10001"}},
        {'N',{"10001","11001","10101","10011","10001","10001","10001"}},
        {'O',{"01110","10001","10001","10001","10001","10001","01110"}},
        {'P',{"11110","10001","10001","11110","10000","10000","10000"}},
        {'R',{"11110","10001","10001","11110","10100","10010","10001"}},
        {'S',{"01111","10000","10000","01110","00001","00001","11110"}},
        {'T',{"11111","00100","00100","00100","00100","00100","00100"}},
        {'U',{"10001","10001","10001","10001","10001","10001","01110"}},
        {'W',{"10001","10001","10001","10101","10101","11011","10001"}},
        {'Y',{"10001","10001","01010","00100","00100","00100","00100"}},
        {'.',{"00000","00000","00000","00000","00000","01100","01100"}},
        {':',{"00000","01100","01100","00000","01100","01100","00000"}},
        {'/',{"00001","00010","00010","00100","01000","01000","10000"}},
        {'-',{"00000","00000","00000","01110","00000","00000","00000"}},
        {' ',{"00000","00000","00000","00000","00000","00000","00000"}},
    };
    for (size_t i = 0; i < sizeof(G) / sizeof(G[0]); i++) {
        if (G[i].c == c) {
            for (int r = 0; r < 7; r++) memcpy(rows[r], G[i].r[r], 6);
            return rows[0];
        }
    }
    for (int r = 0; r < 7; r++) memcpy(rows[r], "00000", 6);
    return rows[0];
}

static void draw_text(framebuffer_t *fb, int x, int y, int scale,
                      uint16_t col, const char *s) {
    for (; *s; s++) {
        char rows[7][6];
        font_glyph(*s, rows);
        for (int r = 0; r < 7; r++)
            for (int cix = 0; cix < 5; cix++)
                if (rows[r][cix] == '1')
                    for (int dy = 0; dy < scale; dy++)
                        fill_span(fb, y + r * scale + dy,
                                  x + cix * scale, x + (cix + 1) * scale, col);
        x += 6 * scale;
    }
}

static void draw_hud(framebuffer_t *fb, view_role_t role,
                     const race_state_t *st, const hud_t *hud) {
    char buf[64];
    int scale = fb->w >= 1000 ? 3 : 2;
    /* speed km/h top-right */
    snprintf(buf, sizeof(buf), "%d", (int)lroundf(fabsf(st->v) * 3.6f));
    int tw = (int)strlen(buf) * 6 * scale;
    draw_text(fb, fb->w - tw - 12, 10, scale, COL_WHITE, buf);
    draw_text(fb, fb->w - 12 - 5 * 6 * (scale - 1 > 0 ? scale - 1 : 1),
              10 + 8 * scale, scale - 1 > 0 ? scale - 1 : 1, COL_WHITE, "KM/H");
    /* lap top-left */
    snprintf(buf, sizeof(buf), "LAP %d/%d", st->lap, st->total_laps);
    draw_text(fb, 12, 10, scale, COL_WHITE, buf);
    snprintf(buf, sizeof(buf), "%d:%05.2f", (int)(st->lap_time / 60),
             fmodf(st->lap_time, 60.0f));
    draw_text(fb, 12, 10 + 8 * scale, scale, COL_AMBER, buf);
    if (st->best_lap > 0) {
        snprintf(buf, sizeof(buf), "BEST %d:%05.2f", (int)(st->best_lap / 60),
                 fmodf(st->best_lap, 60.0f));
        draw_text(fb, 12, 10 + 16 * scale, scale - 1 > 0 ? scale - 1 : 1,
                  COL_TEAL, buf);
    }
    if (st->wrong_way)
        draw_text(fb, fb->w / 2 - 9 * 6 * scale / 2, fb->h / 4, scale,
                  COL_RED, "WRONG WAY");
    if (st->phase == RACE_COUNTDOWN) {
        snprintf(buf, sizeof(buf), "%d", (int)ceilf(st->countdown));
        draw_text(fb, fb->w / 2 - 3 * scale, fb->h / 3, scale * 4,
                  COL_AMBER, buf);
    } else if (st->phase == RACE_FINISHED) {
        draw_text(fb, fb->w / 2 - 6 * 6 * scale / 2, fb->h / 3, scale * 2,
                  COL_TEAL, "FINISH");
        snprintf(buf, sizeof(buf), "%d:%05.2f", (int)(st->race_time / 60),
                 fmodf(st->race_time, 60.0f));
        draw_text(fb, fb->w / 2 - 4 * 6 * scale / 2, fb->h / 3 + 16 * scale,
                  scale, COL_WHITE, buf);
    }
    if (role == VIEW_FRONT && hud && !hud->link_ok)
        draw_text(fb, fb->w / 2 - 13 * 6 * scale / 2, fb->h / 2, scale,
                  COL_AMBER, "WAITING LINK");
    if (hud && hud->show_fps) {
        snprintf(buf, sizeof(buf), "FPS %.0f %.1fMS", hud->fps, hud->frame_ms);
        draw_text(fb, 12, fb->h - 10 * scale, scale - 1 > 0 ? scale - 1 : 1,
                  COL_TEAL, buf);
    }
}

/* Fixed minicar footprint marker on the flat view. The real minicar sits
 * here and NEVER moves relative to the screen; only the world scrolls.
 * Drawn as a subtle outline so the player can align the physical car. */
static void draw_car_marker(framebuffer_t *fb, const race_state_t *st) {
    (void)st;
    float cy = render_flat_y(fb->h, 0.0f);          /* car at fwd=0 */
    float cx = fb->w * 0.5f;
    float scale = render_flat_scale(fb->w, 0.0f);   /* px per metre */
    float hw = 0.95f * scale, hl = 2.2f * scale;    /* ~1.9 x 4.4 m car */
    int x0 = (int)(cx - hw), x1 = (int)(cx + hw);
    int y0 = (int)(cy - hl), y1 = (int)(cy + hl);
    for (int x = x0; x < x1; x++) {
        fill_span(fb, y0, x, x + 1, COL_AMBER);
        fill_span(fb, y1, x, x + 1, COL_AMBER);
    }
    for (int y = y0; y < y1; y++) {
        fill_span(fb, y, x0, x0 + 2, COL_AMBER);
        fill_span(fb, y, x1 - 2, x1, COL_AMBER);
    }
    /* nose direction tick */
    fill_span(fb, y0 - 6, (int)cx - 2, (int)cx + 2, COL_AMBER);
}

void render_frame(framebuffer_t *fb, view_role_t role,
                  const race_state_t *st, const course_t *course,
                  const hud_t *hud) {
    build_ground(st, course);
    if (role == VIEW_FRONT) {
        float horizon = fb->h * 0.415f + st->pitch_deg * (fb->h / 360.0f) * 1.1f;
        /* Sky with roll tilt: horizon line slopes by roll_deg. */
        float slope = tanf(st->roll_deg * (float)M_PI / 180.0f);
        for (int y = 0; y < fb->h; y++) {
            float t = race_clampf(y / fmaxf(horizon, 1.0f), 0, 1);
            int r = (int)(0x5f + (0xc7 - 0x5f) * t);
            int g = (int)(0x9e + (0xdd - 0x9e) * t);
            int b = (int)(0xc9 + (0xea - 0xc9) * t);
            uint16_t sky = RGB565(r, g, b);
            /* x where the tilted horizon crosses this row */
            int xh = slope != 0 ? (int)(fb->w / 2 + (y - horizon) / slope)
                                : (y < horizon ? fb->w : 0);
            if (slope > 0) {           /* horizon rises to the right */
                fill_span(fb, y, 0, xh, COL_GRASS_B);
                fill_span(fb, y, xh, fb->w, sky);
            } else if (slope < 0) {
                fill_span(fb, y, 0, xh, sky);
                fill_span(fb, y, xh, fb->w, COL_GRASS_B);
            } else {
                fill_span(fb, y, 0, fb->w, y < horizon ? sky : COL_GRASS_B);
            }
        }
        draw_ground(fb, role, st, horizon);
    } else {
        for (int y = 0; y < fb->h; y++)
            fill_span(fb, y, 0, fb->w, COL_GRASS_B);
        draw_ground(fb, role, st, 0);
        draw_car_marker(fb, st);
    }
    draw_hud(fb, role, st, hud);
}
