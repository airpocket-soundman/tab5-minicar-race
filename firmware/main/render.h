/* render.h - span-based software renderer, RGB565, platform independent.
 *
 * Seam model (from prototype): both screens draw the same ground plane
 * in car coordinates (fwd, right). The seam is the cross-section
 * fwd = SEAM_D (20 m ahead). At fwd = SEAM_D both projections give the
 * identical screen x = cx + right * SEAM_PF * width, on the seam row
 * (flat: top row; front: bottom row). Ground polygons are clipped at
 * fwd = SEAM_D, so road edges meet at the seam from any pose.
 *
 * Performance design (1280x720 ESP32-P4, target 60 fps / min 30):
 *  - Scene is ground polygons -> scanline span fills, no generic
 *    triangle rasterizer, no per-pixel shading.
 *  - Internal render resolution is configurable (default 640x360,
 *    upscaled 2x by PPA scale-rotate-mirror on device; see design.md).
 *  - Fixed-point edge walking in the span filler.
 *  - Only polygons within view range are generated; course geometry
 *    is precomputed in race_core.
 */
#ifndef TAB5_RENDER_H
#define TAB5_RENDER_H

#include <stdint.h>
#include <stdbool.h>
#include "race_core.h"

#define SEAM_D   20.0f    /* metres ahead of car at the seam */
#define SEAM_PF  0.0315f  /* lateral scale at seam, fraction of width / m */
#define FLAT_BOT (-14.0f) /* metres behind car at flat screen bottom */

typedef struct {
    uint16_t *pixels;     /* RGB565, row-major */
    int w, h;
    int stride;           /* pixels per row */
} framebuffer_t;

typedef enum { VIEW_FLAT = 0, VIEW_FRONT = 1 } view_role_t;

typedef struct {
    bool show_fps;
    float fps;
    float frame_ms;
    bool link_ok;         /* front unit: state link alive */
} hud_t;

/* Projection helpers (exposed for host seam-consistency tests). */
float render_seam_scale(int w);
float render_front_scale(int w, float d);
float render_flat_scale(int w, float d);
float render_front_y(int h, float horizon, float d);
float render_flat_y(int h, float d);
/* Screen x of a ground point at (fwd=d, right=r) for each view. */
float render_front_x(int w, float d, float r);
float render_flat_x(int w, float d, float r);

void render_frame(framebuffer_t *fb, view_role_t role,
                  const race_state_t *st, const course_t *course,
                  const hud_t *hud);

#endif /* TAB5_RENDER_H */
