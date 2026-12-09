#ifndef USB_GAMEPAD_H
#define USB_GAMEPAD_H

#include <stdbool.h>
#include <stdint.h>

#include "usb_gamepad_decode.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Initialize ESP-IDF USB Host and spawn the gamepad HID/XInput polling tasks.
 * Supports PS5 DualSense, DualSense Edge, DualShock 4, generic USB HID gamepads,
 * and wired XInput controllers.
 */
bool usb_gamepad_init(void);

/**
 * Return the bitwise OR of USB_PAD_* button flags across all connected gamepads.
 */
uint32_t usb_gamepad_get_buttons(void);

#ifdef __cplusplus
}
#endif

#endif
