/* hid_gamepad.h - generic USB HID gamepad report parsing.
 *
 * Platform independent: parses a HID report descriptor into a field
 * table (usage page/usage, bit offset/size, logical range), then
 * decodes input reports into a normalized gamepad state. No single
 * pad is hardcoded; a fallback axis-order mapping covers pads whose
 * descriptors use vendor usages.
 *
 * Default mapping (documented in README):
 *   steering  = left stick X (Generic Desktop X, usage 0x30)
 *   throttle  = right trigger axis if present (Z/Rz/Rx/Ry beyond
 *               sticks), else right stick Y up / button A
 *   brake     = left trigger axis if present, else right stick Y
 *               down / button B
 *   start     = button 8/9/10 (Start/Menu) or button 1 long list
 *   reset     = button 7/8 (Back/Select)
 *   autopilot = button 4 (Y/Triangle)
 *   fps toggle= button 3 (X/Square)
 * Exact button indices vary by pad; see README mapping table.
 */
#ifndef HID_GAMEPAD_H
#define HID_GAMEPAD_H

#include <stdint.h>
#include <stdbool.h>

#define HID_MAX_FIELDS 64
#define HID_MAX_BUTTONS 24

typedef struct {
    uint16_t usage_page;
    uint16_t usage;
    uint8_t report_id;
    uint16_t bit_offset;   /* within report payload (after report ID) */
    uint8_t bit_size;
    int32_t logical_min, logical_max;
    bool is_button;
    bool is_axis;
} hid_field_t;

typedef struct {
    hid_field_t fields[HID_MAX_FIELDS];
    int n_fields;
    uint8_t report_id;     /* input report ID used (0 = none) */
    uint16_t vid, pid;
} hid_layout_t;

typedef struct {
    float steer;           /* -1..1, left stick X */
    float throttle;        /* 0..1 */
    float brake;           /* 0..1 */
    float right_x, right_y;
    bool buttons[HID_MAX_BUTTONS];
    bool connected;
} gamepad_state_t;

/* Parse report descriptor. Returns number of fields, or -1 on error. */
int hid_parse_descriptor(const uint8_t *desc, int len, hid_layout_t *out);

/* Decode one input report (including report ID byte if layout has one).
 * Returns false if report ID does not match. */
bool hid_decode_report(const hid_layout_t *layout, const uint8_t *report,
                       int len, gamepad_state_t *out);

#endif /* HID_GAMEPAD_H */
