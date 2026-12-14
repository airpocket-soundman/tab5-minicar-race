/* usb_gamepad.c - see usb_gamepad.h. UNVERIFIED on hardware.
 *
 * TODO(bring-up):
 *  - Confirm which Tab5 USB port is wired to the P4 OTG controller
 *    (USB-C vs the internal GH1.25 USB1 header) and whether VBUS
 *    5V host power is switched by an IO expander pin that must be
 *    enabled before enumeration.
 *  - Verify usb_host_hid component API version pinned in
 *    idf_component.yml (callback signatures changed across versions).
 *  - Xbox controllers in USB mode speak GIP, not plain HID, on some
 *    models; generic HID pads and DualShock/DualSense (HID) are the
 *    expected working set. Document per-pad results in README.
 */
#include "usb_gamepad.h"
#include <string.h>
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "usb_pad";
static gamepad_state_t s_state;
static bool s_connected = false;

#if CONFIG_TAB5_RACE_USE_USB_HID
#include "usb/usb_host.h"
#include "usb/hid_host.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static hid_layout_t s_layout;
static bool s_layout_ready = false;

static void hid_interface_cb(hid_host_device_handle_t handle,
                             const hid_host_interface_event_t event,
                             void *arg) {
    (void)arg;
    if (event == HID_HOST_INTERFACE_EVENT_INPUT_REPORT) {
        uint8_t buf[64];
        size_t len = 0;
        if (hid_host_device_get_raw_input_report_data(handle, buf,
                                                      sizeof(buf), &len) == ESP_OK &&
            s_layout_ready) {
            gamepad_state_t gs;
            if (hid_decode_report(&s_layout, buf, (int)len, &gs)) {
                s_state = gs;
                s_connected = true;
            }
        }
    } else if (event == HID_HOST_INTERFACE_EVENT_DISCONNECTED) {
        s_connected = false;
        s_layout_ready = false;
        hid_host_device_close(handle);
        ESP_LOGI(TAG, "gamepad disconnected");
    }
}

static void hid_device_cb(hid_host_device_handle_t handle,
                          const hid_host_driver_event_t event, void *arg) {
    (void)arg;
    if (event != HID_HOST_DRIVER_EVENT_CONNECTED) return;
    hid_host_dev_params_t params;
    if (hid_host_device_get_params(handle, &params) != ESP_OK) return;
    ESP_LOGI(TAG, "HID device: proto=%d subclass=%d", params.proto,
             params.sub_class);
    /* Accept gamepad/joystick (proto 0) and generic HID; boot mouse/
     * keyboard (proto 1/2) are ignored for driving. */
    if (params.proto == HID_PROTOCOL_KEYBOARD ||
        params.proto == HID_PROTOCOL_MOUSE) return;

    hid_host_device_config_t cfg = {
        .callback = hid_interface_cb,
        .callback_arg = NULL,
    };
    if (hid_host_device_open(handle, &cfg) != ESP_OK) return;
    /* usb_host_hid 1.x: the report descriptor is fetched during open and
     * returned as a pointer owned by the driver (valid until close). */
    size_t desc_len = 0;
    const uint8_t *desc = hid_host_get_report_descriptor(handle, &desc_len);
    if (desc && desc_len > 0) {
        int n = hid_parse_descriptor(desc, (int)desc_len, &s_layout);
        ESP_LOGI(TAG, "report descriptor: %d fields, report_id=%d",
                 n, s_layout.report_id);
        s_layout_ready = n > 0;
    } else {
        ESP_LOGW(TAG, "no report descriptor; falling back to axis order");
    }
    hid_host_device_start(handle);
}

static void usb_host_task(void *arg) {
    (void)arg;
    while (1) {
        uint32_t flags;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) break;
    }
    vTaskDelete(NULL);
}

bool usb_gamepad_init(void) {
    usb_host_config_t host_cfg = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    if (usb_host_install(&host_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install failed");
        return false;
    }
    xTaskCreatePinnedToCore(usb_host_task, "usb_host", 4096, NULL, 5, NULL, 0);
    hid_host_driver_config_t hid_cfg = {
        .create_background_task = true,
        .task_priority = 5,
        .stack_size = 4096,
        .core_id = 0,
        .callback = hid_device_cb,
        .callback_arg = NULL,
    };
    if (hid_host_install(&hid_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "hid_host_install failed");
        return false;
    }
    ESP_LOGI(TAG, "USB HID host up; plug gamepad into flat unit");
    return true;
}
#else
bool usb_gamepad_init(void) {
    ESP_LOGW(TAG, "USB HID disabled (CONFIG_TAB5_RACE_USE_USB_HID=n): "
                  "touch/autopilot only");
    return false;
}
#endif

bool usb_gamepad_poll(gamepad_state_t *out) {
    if (!s_connected) return false;
    *out = s_state;
    return true;
}
