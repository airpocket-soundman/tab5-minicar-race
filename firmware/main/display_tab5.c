/* display_tab5.c - see display_tab5.h. UNVERIFIED on hardware.
 *
 * Strategy:
 *  - Render into one of two PSRAM buffers at RENDER_W x RENDER_H.
 *  - Present: PPA scale-rotate-mirror (SRM) 2x upscale into the DPI
 *    panel framebuffer when CONFIG_TAB5_RACE_USE_PPA is set and the
 *    render size is exactly half the panel; otherwise CPU upscale.
 *  - Panel bring-up via espressif/m5stack_tab5 BSP. If the BSP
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
        s_fb[i] = heap_caps_malloc(RENDER_W * RENDER_H * sizeof(uint16_t),
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_fb[i]) {
            ESP_LOGE(TAG, "framebuffer alloc failed");
            return false;
        }
        memset(s_fb[i], 0, RENDER_W * RENDER_H * sizeof(uint16_t));
    }
#if CONFIG_TAB5_RACE_USE_BSP
    /* TODO(bring-up): verify BSP API against pinned component version.
     * Expected sequence (from BSP docs / factory firmware):
     *   bsp_i2c_init() -> IO expander setup -> bsp_display_start...()
     * The BSP's bsp_display_start_with_config() is documented to
     * handle panel detection (ILI9881C/ST7123/ST7121), DSI setup and
     * backlight. We request no LVGL: we draw raw framebuffers. */
    bsp_display_cfg_t cfg = {
        .lvgl_port_cfg = ESP_LVGL_PORT_INIT_CONFIG(),
        .buffer_size = TAB5_PANEL_W * TAB5_PANEL_H,
        .double_buffer = true,
        .flags = { .buff_dma = true, .buff_spiram = true, .sw_rotate = false },
    };
    /* NOTE: if the BSP insists on starting LVGL, either let it (unused)
     * or switch to the lower-level bsp_display_new() path. Decide at
     * bring-up; do not guess register-level init here. */
    lv_disp_t *disp = bsp_display_start_with_config(&cfg);
    if (!disp) {
        ESP_LOGE(TAG, "BSP display start failed");
        return false;
    }
    s_panel = bsp_display_get_panel_handle();
    bsp_display_backlight_on();
    ESP_LOGI(TAG, "panel up via BSP, render %dx%d -> %dx%d",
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

static void cpu_upscale_2x(const uint16_t *src, uint16_t *dst) {
    for (int y = 0; y < RENDER_H; y++) {
        uint16_t *row0 = dst + (size_t)(2 * y) * TAB5_PANEL_W;
        uint16_t *row1 = row0 + TAB5_PANEL_W;
        const uint16_t *srow = src + (size_t)y * RENDER_W;
        for (int x = 0; x < RENDER_W; x++) {
            uint16_t px = srow[x];
            row0[2 * x] = px; row0[2 * x + 1] = px;
            row1[2 * x] = px; row1[2 * x + 1] = px;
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
        panel_fb = heap_caps_malloc(TAB5_PANEL_W * TAB5_PANEL_H * sizeof(uint16_t),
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
                     .pic_w = TAB5_PANEL_W, .pic_h = TAB5_PANEL_H,
                     .block_offset_x = 0, .block_offset_y = 0,
                     .srm_cm = PPA_SRM_COLOR_MODE_RGB565 },
            .rotation_angle = PPA_SRM_ROTATION_ANGLE_0,
            .scale_x = 2.0f, .scale_y = 2.0f,
            .mirror_x = false, .mirror_y = false,
            .rgb_swap = false, .byte_swap = false,
            .mode = PPA_TRANS_MODE_BLOCKING,
        };
        done = ppa_do_scale_rotate_mirror(s_ppa_srm, &op) == ESP_OK;
    }
#endif
    if (!done) {
        if (RENDER_W * 2 == TAB5_PANEL_W && RENDER_H * 2 == TAB5_PANEL_H)
            cpu_upscale_2x(s_fb[s_back], panel_fb);
        else
            memcpy(panel_fb, s_fb[s_back],
                   RENDER_W * RENDER_H * sizeof(uint16_t));
    }
    if (s_panel) {
        bsp_display_lock(0);
        esp_lcd_panel_draw_bitmap(s_panel, 0, 0, TAB5_PANEL_W, TAB5_PANEL_H,
                                  panel_fb);
        bsp_display_unlock();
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
