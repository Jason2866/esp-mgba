// SPDX-FileCopyrightText: 2026 John Park for Adafruit Industries
//
// SPDX-License-Identifier: MIT

#ifndef USB_GAMEPAD_DECODE_H
#define USB_GAMEPAD_DECODE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    USB_PAD_UP     = 1u << 0,
    USB_PAD_DOWN   = 1u << 1,
    USB_PAD_LEFT   = 1u << 2,
    USB_PAD_RIGHT  = 1u << 3,
    USB_PAD_SOUTH  = 1u << 4,  // bottom face button (Cross on DualSense)
    USB_PAD_EAST   = 1u << 5,  // right face button (Circle on DualSense)
    USB_PAD_WEST   = 1u << 6,  // left face button (Square on DualSense)
    USB_PAD_NORTH  = 1u << 7,  // top face button (Triangle on DualSense)
    USB_PAD_L1     = 1u << 8,
    USB_PAD_R1     = 1u << 9,
    USB_PAD_L2     = 1u << 10,
    USB_PAD_R2     = 1u << 11,
    USB_PAD_SELECT = 1u << 12, // Select, Create, Share, Back
    USB_PAD_START  = 1u << 13, // Start, Options
    USB_PAD_HOME   = 1u << 14, // Home, PS, Guide
    USB_PAD_L3     = 1u << 15,
    USB_PAD_R3     = 1u << 16,
    USB_PAD_TOUCH  = 1u << 17, // DualShock 4 / DualSense touchpad click
};
#define USB_PAD_BUTTON_COUNT 18

#define USB_PAD_MAX_HID_BUTTONS 32

typedef enum {
    USB_PAD_UNSUPPORTED = 0,
    USB_PAD_GENERIC,        // descriptor-parsed, with a button table
    USB_PAD_DUALSHOCK4,     // fixed layout
    USB_PAD_DUALSENSE,      // PS5 DualSense fixed layout
    USB_PAD_XINPUT,         // Xbox 360 wired
} usb_pad_kind_t;

typedef struct {
    uint16_t bit;           // offset in the report, in bits, report ID included
    uint8_t  size;          // bits
    int32_t  min, max;      // logical range
} usb_pad_field_t;

typedef struct {
    usb_pad_kind_t kind;
    const char    *name;
    uint8_t  report_id;

    uint8_t  n_buttons;
    uint16_t button_bit[USB_PAD_MAX_HID_BUTTONS];
    bool     has_hat, has_x, has_y;
    usb_pad_field_t hat, x, y;

    uint32_t button_map[USB_PAD_MAX_HID_BUTTONS];
} usb_pad_layout_t;

usb_pad_kind_t usb_pad_layout_init(usb_pad_layout_t *layout, uint16_t vid, uint16_t pid,
                                   const uint8_t *desc, uint16_t desc_len);

void usb_pad_layout_xinput(usb_pad_layout_t *layout);

bool usb_pad_decode(const usb_pad_layout_t *layout, const uint8_t *report, uint16_t len,
                    uint32_t *buttons);

// Report of a DualSense over Bluetooth, report ID included.
bool usb_pad_decode_bt(const uint8_t *report, uint16_t len, uint32_t *buttons);

const char *usb_pad_button_name(unsigned bit_index);

#ifdef __cplusplus
}
#endif

#endif
