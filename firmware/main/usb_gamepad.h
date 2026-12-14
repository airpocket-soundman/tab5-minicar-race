/* usb_gamepad.h - USB host HID gamepad on the FLAT unit.
 * Tab5 USB: ESP32-P4 has USB OTG (HS) + USB Serial/JTAG. The gamepad
 * connects to the flat unit (the one running the simulation); the
 * front unit never sees the controller.
 *
 * UNVERIFIED on hardware. Uses ESP-IDF usb_host + the HID class
 * driver component (espressif/usb_host_hid) when
 * CONFIG_TAB5_RACE_USE_USB_HID is set; otherwise a stub that reports
 * "no controller" so the game falls back to touch/autopilot.
 * Report parsing itself is in hid_gamepad.c (host-tested).
 */
#ifndef USB_GAMEPAD_H
#define USB_GAMEPAD_H

#include <stdbool.h>
#include "hid_gamepad.h"

bool usb_gamepad_init(void);
/* Latest decoded state; returns false if no pad connected. */
bool usb_gamepad_poll(gamepad_state_t *out);

#endif /* USB_GAMEPAD_H */
