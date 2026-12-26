#ifndef BT_GAMEPAD_H
#define BT_GAMEPAD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// DualSense over Bluetooth Classic (HID host). One controller at a time.

typedef enum {
    BT_GAMEPAD_OFF,
    BT_GAMEPAD_BUSY,       // switching on or off
    BT_GAMEPAD_ON,         // a paired controller can connect (PS button)
    BT_GAMEPAD_SEARCHING,  // looking for a controller in pairing mode (Create + PS)
    BT_GAMEPAD_CONNECTED,
    BT_GAMEPAD_FAILED,     // could not be switched on
} bt_gamepad_state_t;

bt_gamepad_state_t bt_gamepad_state(void);

// Switches Bluetooth on or off in the background. Off costs no CPU time and gives
// its heap back. Ignored while a switch is under way.
void bt_gamepad_set_enabled(bool enable);

// Searches for about 30 s and connects to the first gamepad found.
void bt_gamepad_pair(void);

// USB_PAD_* flags, 0 without a controller.
uint32_t bt_gamepad_get_buttons(void);

#ifdef __cplusplus
}
#endif

#endif
