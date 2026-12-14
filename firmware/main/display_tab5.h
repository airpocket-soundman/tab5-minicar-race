/* display_tab5.h - Tab5 display abstraction.
 *
 * Tab5 panel: 5" 1280x720 IPS, MIPI-DSI. Controller varies by
 * production date: ILI9881C (+GT911 touch), ST7123, or ST7121
 * (integrated touch). Board preparation (internal I2C GPIO31/32,
 * PI4IOE IO expanders, reset, backlight GPIO22) must happen in the
 * right order, so we delegate to Espressif's BSP component
 * `espressif/m5stack_tab5` instead of hand-rolling panel init.
 * No register values are invented here.
 *
 * UNVERIFIED on hardware: this file has not been run on a Tab5.
 * The BSP API surface used below (bsp_display_start_with_config,
 * bsp_display_lock/unlock, esp_lcd_panel_draw_bitmap semantics with
 * DPI framebuffers) must be checked against the BSP version pinned
 * in idf_component.yml at bring-up time.
 */
#ifndef DISPLAY_TAB5_H
#define DISPLAY_TAB5_H

#include <stdint.h>
#include <stdbool.h>
#include "render.h"

#define TAB5_PANEL_W 1280
#define TAB5_PANEL_H 720
/* Internal render size; upscaled to panel by PPA SRM (2x) on device.
 * Set RENDER_W/H to panel size to render natively (slower). */
#ifndef RENDER_W
#define RENDER_W 640
#endif
#ifndef RENDER_H
#define RENDER_H 360
#endif

/* Initialize panel + allocate double framebuffers in PSRAM.
 * Returns false if display init fails (app continues headless). */
bool display_init(void);

/* Back framebuffer to render into (RENDER_W x RENDER_H RGB565). */
framebuffer_t display_back_buffer(void);

/* Present back buffer: PPA upscale to panel framebuffer if available,
 * else CPU nearest-neighbour upscale; then flip. Blocks until the
 * previous frame has been scanned out (vsync) when the BSP allows. */
void display_present(void);

/* Touch: returns true while touched, with panel coordinates.
 * UNVERIFIED: touch controller depends on panel revision. */
bool display_touch(int *x, int *y);

#endif /* DISPLAY_TAB5_H */
