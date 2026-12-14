/* display_tab5.c - see display_tab5.h. UNVERIFIED on hardware.
 *
 * Strategy:
 *  - Render into one of two PSRAM buffers at RENDER_W x RENDER_H.
 *  - Present: PPA scale-rotate-mirror (SRM) 2x upscale + 90 degree
 *    rotation into the natively portrait (720x1280) panel buffer when
 *    CONFIG_TAB5_RACE_USE_PPA is set and the render size is exactly
 *    half the panel; otherwise CPU upscale+rotate.
 *  - Panel bring-up via espressif/m5stack_tab5 BSP raw-panel API
 *    (bsp_display_new_with_handles, no LVGL). If the BSP
 *    component is not present (CONFIG_TAB5_RACE_USE_BSP unset), the
 *    display layer is a no-op stub so the rest of the firmware still
 *    builds and runs (useful for link/sim bring-up over serial log).
 */
#include "display_tab5.h"
#include <string.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "sdkconfig.h"

static const char *TAG = "display";

static uint16_t *s_fb[2];
static int s_back = 0;
static bool s_ready = false;

#if CONFIG_TAB5_RACE_USE_BSP
#include "bsp/esp-bsp.h"
#include "esp_lcd_panel_ops.h"
static esp_lcd_panel_handle_t s_panel = NULL;
#endif

#if CONFIG_TAB5_RACE_USE_PPA
#include "driver/ppa.h"
static ppa_client_handle_t s_ppa_srm = NULL;
#endif

bool display_init(void) {
    for (int i = 0; i < 2; i++) {
        s_fb[i] = heap_caps_aligned_alloc(128, RENDER_W * RENDER_H * sizeof(uint16_t),
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_fb[i]) {
            ESP_LOGE(TAG, "framebuffer alloc failed");
            return false;
        }
        memset(s_fb[i], 0, RENDER_W * RENDER_H * sizeof(uint16_t));
    }
#if CONFIG_TAB5_RACE_USE_BSP
    /* Raw-panel path, no LVGL: bsp_display_new_with_handles() (BSP
     * 1.3.x) enables the LCD feature on the IO expander, the backlight
     * PWM and the DSI PHY LDO, then detects the panel (ILI9881C/ST7123/
     * ST7121) and creates a DPI panel. We draw raw framebuffers. */
    bsp_display_config_t cfg = {
        .dsi_bus = {
            .phy_clk_src = MIPI_DSI_PHY_CLK_SRC_DEFAULT,
            .lane_bit_rate_mbps = BSP_LCD_MIPI_DSI_LANE_BITRATE_MBPS,
        },
    };
    bsp_lcd_handles_t h;
    if (bsp_display_new_with_handles(&cfg, &h) != ESP_OK) {
        ESP_LOGE(TAG, "BSP display init failed");
        return false;
    }
    s_panel = h.panel;
    esp_lcd_panel_disp_on_off(s_panel, true);
    bsp_display_backlight_on();
    ESP_LOGI(TAG, "panel up via BSP (%dx%d native portrait), "
             "render %dx%d -> %dx%d landscape",
             BSP_LCD_H_RES, BSP_LCD_V_RES,
             RENDER_W, RENDER_H, TAB5_PANEL_W, TAB5_PANEL_H);
#else
    ESP_LOGW(TAG, "BSP disabled: display stub (headless). "
                  "Enable CONFIG_TAB5_RACE_USE_BSP for real output.");
#endif
#if CONFIG_TAB5_RACE_USE_PPA
    ppa_client_config_t ppa_cfg = { .oper_type = PPA_OPERATION_SRM };
    if (ppa_register_client(&ppa_cfg, &s_ppa_srm) != ESP_OK) {
        ESP_LOGW(TAG, "PPA SRM client failed; CPU upscale fallback");
        s_ppa_srm = NULL;
    }
#endif
    s_ready = true;
    return true;
}

framebuffer_t display_back_buffer(void) {
    framebuffer_t fb = { s_fb[s_back], RENDER_W, RENDER_H, RENDER_W };
    return fb;
}

/* The Tab5 panel is natively portrait (BSP_LCD_H_RES x BSP_LCD_V_RES =
 * 720 x 1280); the game is landscape (TAB5_PANEL_W x TAB5_PANEL_H =
 * 1280 x 720). Presenting rotates by 90 degrees. Which way depends on
 * how the unit is laid down; flip TAB5_ROTATE_CCW if the image comes
 * out upside down. CCW=1 confirmed correct on hardware. */
#ifndef TAB5_ROTATE_CCW
#define TAB5_ROTATE_CCW 1
#endif
#define TAB5_NATIVE_W TAB5_PANEL_H   /* 720 */
#define TAB5_NATIVE_H TAB5_PANEL_W   /* 1280 */
#if TAB5_ROTATE_CCW
#define TAB5_PPA_ROTATION PPA_SRM_ROTATION_ANGLE_90
#else
#define TAB5_PPA_ROTATION PPA_SRM_ROTATION_ANGLE_270
#endif

/* CPU fallback: scale RENDER_W x RENDER_H to the panel (nearest
 * neighbour, any integer-or-not ratio) and rotate into the native
 * portrait buffer, matching the PPA rotation direction (CCW = landscape
 * pixel (x, y) lands at native (y, W-1-x)). */
static void cpu_upscale_rotate(const uint16_t *src, uint16_t *dst) {
    for (int ny = 0; ny < TAB5_NATIVE_H; ny++) {
        uint16_t *drow = dst + (size_t)ny * TAB5_NATIVE_W;
#if TAB5_ROTATE_CCW
        int lx = TAB5_PANEL_W - 1 - ny;
#else
        int lx = ny;
#endif
        int sx = lx * RENDER_W / TAB5_PANEL_W;
        for (int nx = 0; nx < TAB5_NATIVE_W; nx++) {
#if TAB5_ROTATE_CCW
            int ly = nx;
#else
            int ly = TAB5_PANEL_H - 1 - nx;
#endif
            int sy = ly * RENDER_H / TAB5_PANEL_H;
            drow[nx] = src[(size_t)sy * RENDER_W + sx];
        }
    }
}

void display_present(void) {
    if (!s_ready) return;
#if CONFIG_TAB5_RACE_USE_BSP
    /* Get the DPI panel framebuffer and write the upscaled image into
     * it. esp_lcd DSI DPI panels scan out PSRAM framebuffers
     * continuously; draw_bitmap with a full-frame rect swaps/copies
     * depending on driver. TODO(bring-up): confirm zero-copy flip
     * semantics (esp_lcd_panel_get_frame_buffer) for the BSP version
     * in use; the copy path below is correct but costs bandwidth. */
    static uint16_t *panel_fb = NULL;
    if (!panel_fb) {
        /* PPA (DMA2D) output must be cache-line aligned in address and
         * size; 128 B covers the P4 L2 line. 720*1280*2 is a multiple. */
        panel_fb = heap_caps_aligned_alloc(128,
                                    TAB5_PANEL_W * TAB5_PANEL_H * sizeof(uint16_t),
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!panel_fb) return;
    }
    bool done = false;
#if CONFIG_TAB5_RACE_USE_PPA
    if (s_ppa_srm && RENDER_W * 2 == TAB5_PANEL_W && RENDER_H * 2 == TAB5_PANEL_H) {
        ppa_srm_oper_config_t op = {
            .in = { .buffer = s_fb[s_back],
                    .pic_w = RENDER_W, .pic_h = RENDER_H,
                    .block_w = RENDER_W, .block_h = RENDER_H,
                    .block_offset_x = 0, .block_offset_y = 0,
                    .srm_cm = PPA_SRM_COLOR_MODE_RGB565 },
            .out = { .buffer = panel_fb,
                     .buffer_size = TAB5_PANEL_W * TAB5_PANEL_H * sizeof(uint16_t),
                     .pic_w = TAB5_NATIVE_W, .pic_h = TAB5_NATIVE_H,
                     .block_offset_x = 0, .block_offset_y = 0,
                     .srm_cm = PPA_SRM_COLOR_MODE_RGB565 },
            .rotation_angle = TAB5_PPA_ROTATION,
            .scale_x = 2.0f, .scale_y = 2.0f,
            .mirror_x = false, .mirror_y = false,
            .rgb_swap = false, .byte_swap = false,
            .mode = PPA_TRANS_MODE_BLOCKING,
        };
        done = ppa_do_scale_rotate_mirror(s_ppa_srm, &op) == ESP_OK;
    }
#endif
    if (!done) {
        cpu_upscale_rotate(s_fb[s_back], panel_fb);
    }
    if (s_panel) {
        esp_lcd_panel_draw_bitmap(s_panel, 0, 0, TAB5_NATIVE_W, TAB5_NATIVE_H,
                                  panel_fb);
    }
#endif /* CONFIG_TAB5_RACE_USE_BSP */
    s_back ^= 1;
}

bool display_touch(int *x, int *y) {
#if CONFIG_TAB5_RACE_USE_BSP
    /* TODO(bring-up): BSP touch handle (GT911 or ST7123 TDDI depending
     * on revision) via bsp_touch_new() + esp_lcd_touch_read_data().
     * Until verified, touch input is reported as absent and the game
     * is driven by USB gamepad / autopilot. */
    (void)x; (void)y;
    return false;
#else
    (void)x; (void)y;
    return false;
#endif
}
