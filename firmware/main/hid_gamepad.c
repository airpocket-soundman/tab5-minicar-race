/* hid_gamepad.c - HID report descriptor parser + decoder.
 * Implements the subset of HID 1.11 short items needed for gamepads:
 * Usage Page, Usage, Usage Min/Max, Logical Min/Max, Report Size,
 * Report Count, Report ID, Input, Collection/End Collection, Push/Pop.
 */
#include "hid_gamepad.h"
#include <string.h>

#define PAGE_GENERIC_DESKTOP 0x01
#define PAGE_BUTTON 0x09
#define USAGE_X 0x30
#define USAGE_Y 0x31
#define USAGE_Z 0x32
#define USAGE_RX 0x33
#define USAGE_RY 0x34
#define USAGE_RZ 0x35
#define USAGE_HAT 0x39

typedef struct {
    uint16_t usage_page;
    int32_t logical_min, logical_max;
    uint8_t report_size;
    uint8_t report_count;
    uint8_t report_id;
} hid_global_t;

static int32_t sign_extend(uint32_t v, int bytes) {
    if (bytes == 1) return (int8_t)v;
    if (bytes == 2) return (int16_t)v;
    return (int32_t)v;
}

int hid_parse_descriptor(const uint8_t *desc, int len, hid_layout_t *out) {
    memset(out, 0, sizeof(*out));
    hid_global_t g = {0, 0, 0, 0, 0, 0};
    hid_global_t stack[4];
    int sp = 0;
    uint16_t usages[32];
    int n_usages = 0;
    uint16_t usage_min = 0, usage_max = 0;
    bool have_usage_range = false;
    uint16_t bit_offsets[256];
    memset(bit_offsets, 0, sizeof(bit_offsets));

    int i = 0;
    while (i < len) {
        uint8_t prefix = desc[i++];
        if (prefix == 0xFE) { /* long item: skip */
            if (i + 1 >= len) return -1;
            int sz = desc[i];
            i += 2 + sz;
            continue;
        }
        int size_code = prefix & 0x03;
        int size = size_code == 3 ? 4 : size_code;
        int type = (prefix >> 2) & 0x03;
        int tag = (prefix >> 4) & 0x0F;
        if (i + size > len) return -1;
        uint32_t val = 0;
        for (int b = 0; b < size; b++) val |= (uint32_t)desc[i + b] << (8 * b);
        i += size;

        if (type == 1) { /* Global */
            switch (tag) {
            case 0: g.usage_page = (uint16_t)val; break;
            case 1: g.logical_min = sign_extend(val, size); break;
            case 2: g.logical_max = sign_extend(val, size); break;
            case 7: g.report_size = (uint8_t)val; break;
            case 8: g.report_id = (uint8_t)val; break;
            case 9: g.report_count = (uint8_t)val; break;
            case 10: if (sp < 4) stack[sp++] = g; break;   /* Push */
            case 11: if (sp > 0) g = stack[--sp]; break;   /* Pop */
            default: break;
            }
        } else if (type == 2) { /* Local */
            switch (tag) {
            case 0: if (n_usages < 32) usages[n_usages++] = (uint16_t)val; break;
            case 1: usage_min = (uint16_t)val; have_usage_range = true; break;
            case 2: usage_max = (uint16_t)val; break;
            default: break;
            }
        } else if (type == 0) { /* Main */
            if (tag == 8) { /* Input */
                bool is_const = (val & 0x01) != 0;
                bool is_variable = (val & 0x02) != 0;
                for (int k = 0; k < g.report_count; k++) {
                    uint16_t usage;
                    if (have_usage_range) {
                        usage = usage_min + k;
                        if (usage > usage_max) usage = usage_max;
                    } else if (k < n_usages) {
                        usage = usages[k];
                    } else if (n_usages > 0) {
                        usage = usages[n_usages - 1];
                    } else {
                        usage = 0;
                    }
                    if (!is_const && is_variable &&
                        out->n_fields < HID_MAX_FIELDS) {
                        hid_field_t *f = &out->fields[out->n_fields++];
                        f->usage_page = g.usage_page;
                        f->usage = usage;
                        f->report_id = g.report_id;
                        f->bit_offset = bit_offsets[g.report_id];
                        f->bit_size = g.report_size;
                        f->logical_min = g.logical_min;
                        f->logical_max = g.logical_max;
                        f->is_button = g.usage_page == PAGE_BUTTON;
                        f->is_axis = g.usage_page == PAGE_GENERIC_DESKTOP &&
                                     usage >= USAGE_X && usage <= USAGE_HAT;
                    }
                    bit_offsets[g.report_id] += g.report_size;
                }
                if (g.report_id != 0) out->report_id = g.report_id;
            }
            /* Collection / End Collection / Output / Feature: no-op,
             * but local state resets after every main item. */
            n_usages = 0;
            have_usage_range = false;
        }
    }
    return out->n_fields;
}

static uint32_t extract_bits(const uint8_t *data, int len,
                             uint16_t bit_offset, uint8_t bit_size) {
    uint32_t v = 0;
    for (int b = 0; b < bit_size; b++) {
        int bit = bit_offset + b;
        int byte = bit / 8;
        if (byte >= len) break;
        if (data[byte] & (1u << (bit % 8))) v |= 1u << b;
    }
    return v;
}

static float normalize_axis(const hid_field_t *f, uint32_t raw) {
    int32_t v = (int32_t)raw;
    if (f->logical_min < 0 && f->bit_size < 32 &&
        (raw & (1u << (f->bit_size - 1))))
        v = (int32_t)(raw - (1u << f->bit_size));
    /* Many pads declare Logical Maximum 0xFFFF in a 2-byte item, which
     * sign-extends to -1; the intent is unsigned 65535. */
    int64_t lmax = f->logical_max;
    if (lmax < f->logical_min)
        lmax = (int64_t)((1u << (f->bit_size < 32 ? f->bit_size : 31)) - 1);
    float span = (float)(lmax - f->logical_min);
    if (span == 0) return 0;
    float n = ((float)v - (float)f->logical_min) / span; /* 0..1 */
    return n < 0 ? 0 : (n > 1 ? 1 : n);
}

bool hid_decode_report(const hid_layout_t *layout, const uint8_t *report,
                       int len, gamepad_state_t *out) {
    memset(out, 0, sizeof(*out));
    const uint8_t *data = report;
    int data_len = len;
    if (layout->report_id != 0) {
        if (len < 1 || report[0] != layout->report_id) return false;
        data = report + 1;
        data_len = len - 1;
    }
    out->connected = true;

    /* Collect axes by usage; remember order for fallback mapping. */
    float axis_by_usage[0x40];
    bool have_axis[0x40] = {0};
    float axis_order[8];
    int n_axes = 0;
    for (int i = 0; i < layout->n_fields; i++) {
        const hid_field_t *f = &layout->fields[i];
        if (f->report_id != layout->report_id) continue;
        uint32_t raw = extract_bits(data, data_len, f->bit_offset, f->bit_size);
        if (f->is_button) {
            if (f->usage >= 1 && f->usage <= HID_MAX_BUTTONS)
                out->buttons[f->usage - 1] = raw != 0;
        } else if (f->is_axis && f->usage < 0x40) {
            float n = normalize_axis(f, raw);
            axis_by_usage[f->usage] = n;
            have_axis[f->usage] = true;
            if (n_axes < 8) axis_order[n_axes++] = n;
        }
    }

    /* Steering: X axis, deadzone 0.08. */
    float sx = have_axis[USAGE_X] ? axis_by_usage[USAGE_X]
               : (n_axes > 0 ? axis_order[0] : 0.5f);
    float steer = sx * 2.0f - 1.0f;
    if (steer > -0.08f && steer < 0.08f) steer = 0;
    else steer = steer > 0 ? (steer - 0.08f) / 0.92f : (steer + 0.08f) / 0.92f;
    out->steer = steer < -1 ? -1 : (steer > 1 ? 1 : steer);

    out->right_x = have_axis[USAGE_RX] ? axis_by_usage[USAGE_RX] * 2 - 1 : 0;
    out->right_y = have_axis[USAGE_RY] ? axis_by_usage[USAGE_RY] * 2 - 1 : 0;

    /* Triggers: Xbox-style pads expose Z (LT) and Rz (RT) as axes
     * resting at 0; some pads rest at 0.5 (signed). Treat values
     * below 0.02 as released; if both rest near 0.5, rescale. */
    float lt = -1, rt = -1;
    if (have_axis[USAGE_Z]) lt = axis_by_usage[USAGE_Z];
    if (have_axis[USAGE_RZ]) rt = axis_by_usage[USAGE_RZ];
    if (lt >= 0 && rt >= 0 && lt > 0.4f && lt < 0.6f && rt > 0.4f && rt < 0.6f) {
        /* cannot tell rest-0.5 from half-pressed here; keep raw and let
         * the deadzone below handle small values */
    }
    if (rt >= 0) out->throttle = rt < 0.02f ? 0 : rt;
    if (lt >= 0) out->brake = lt < 0.02f ? 0 : lt;

    /* Fallbacks: right stick Y, then buttons A (1) / B (2). */
    if (out->throttle == 0 && out->right_y < -0.15f)
        out->throttle = -out->right_y;
    if (out->brake == 0 && out->right_y > 0.15f)
        out->brake = out->right_y;
    if (out->throttle == 0 && out->buttons[0]) out->throttle = 1.0f;
    if (out->brake == 0 && out->buttons[1]) out->brake = 1.0f;
    return true;
}
