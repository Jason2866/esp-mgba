# esp-mgba

This is an mGBA emulator project adapted for the ESP32-S31. The default configuration targets the `esp32_s31_korvo1` board environment and runs GBA games using an RGB LCD, touchscreen, SD card, and audio codec.

The project trims mGBA down to the GBA core and includes ESP32-S31-specific adaptations: a JIT that translates the game's ARM code to RISC-V, a native sound mixer, drawing on the second CPU core, PSRAM, PPA-accelerated display scaling, audio resampling, SD card ROM access, and virtual touch buttons.

## Screenshots

| Harvest Moon | Pokémon Emerald |
| --- | --- |
| ![Harvest Moon](image/image0.jpg) | ![Pokémon Emerald](image/image1.jpg) |

| Ace Attorney | Zelda: The Minish Cap |
| --- | --- |
| ![Ace Attorney](image/iamge2.jpg) | ![Zelda: The Minish Cap](image/iamge3.jpg) |

## Features

- GBA ROM playback.
- JIT: games always run translated from ARM/Thumb to RISC-V code, with the same timing as in an interpreter.
- Native RISC-V loops for the MP2K ("Sappy") sound mixer that many games use, mono and stereo.
- The picture is drawn on the second CPU core.
- Automatically scans `/roms/gba` on the SD card for `.gba` files and `.zip` archives containing one `.gba` ROM.
- `.zip` ROMs are automatically extracted; the contained `.gba` ROM is loaded directly.
- Battery saves and save states are stored alongside each ROM in `/roms/gba`.
- Optional GBA BIOS file: `/bios/gba_bios.bin`.
- USB Host gamepad support (PS5 DualSense / DualSense Edge, DualShock 4, generic USB HID gamepads, and wired XInput controllers).
- PS5 DualSense over Bluetooth.
- Runtime options: 1x/2x/full-screen display scaling, linear/nearest-neighbor filter, audio toggle, volume control, 60 FPS or maximum speed, frame skip, FPS display.
- Settings are saved to `/sdcard/esp-mgba.cfg`.

## Hardware and Environment

Default configuration:

- Chip target: ESP32-S31
- Board configuration: `esp32_s31_korvo1`
- Flash: 16 MB
- PSRAM: Octal PSRAM 250 MHz
- Peripherals: RGB LCD, I2C touchscreen, SDMMC SD card, ES8389 audio codec
- ESP-IDF: `>= 6.1.0`

## Flashing a Release

Every [release](https://github.com/Jason2866/esp-mgba/releases) has a `firmware.factory.bin` with bootloader, partition table, and firmware in one file. Write it at offset `0x0`, either with the [ESP32Tool webflasher](https://jason2866.github.io/esp32tool/) or with esptool:

```sh
esptool --chip esp32s31 write-flash 0x0 firmware.factory.bin
```

This also erases the pairing of a Bluetooth controller: pair it again afterwards.

Then prepare the SD card as described in [SD Card Files](#sd-card-files).

## Building and Flashing

This project builds with [pioarduino](https://github.com/pioarduino/platform-espressif32). No manual ESP-IDF installation is required.

The mGBA sources (the ESP32 port) are vendored in `main/thirdparty/mgba`, so no submodule setup is needed.

Build and flash with PIO:

```sh
pio run                        # build only
pio run -t upload              # build and flash
pio run -t upload -t monitor   # build, flash, and open serial monitor
```

The board code in `components/gen_bmgr_codes/` is part of the repository. `scripts/pre_build_bmgr.py` generates it from the board YAML files in `components/esp32_s31_korvo1/`.

If you modify any of the following board files, delete `components/gen_bmgr_codes/` and rebuild:

```text
components/esp32_s31_korvo1/board_info.yaml
components/esp32_s31_korvo1/board_peripherals.yaml
components/esp32_s31_korvo1/board_devices.yaml
components/esp32_s31_korvo1/sdkconfig.defaults.board
components/esp32_s31_korvo1/setup_device.c
```

Regenerate:

```sh
rm -rf components/gen_bmgr_codes
pio run
pio run
```

Do not manually edit `managed_components/espressif__esp_board_manager/boards/esp32_s31_korvo1`. The `managed_components` directory is managed by the component manager and may be overwritten. Always maintain board configurations in `components/esp32_s31_korvo1`.

### Tests

`SelfTest/gba_jit_sim` checks the JIT and the native mixer on the computer, without a board. Run it after every change to the CPU core, the JIT, or the mixer; see its [README](SelfTest/gba_jit_sim/README.md).

### Making a Release

Set the new version as `PROJECT_VER` in `CMakeLists.txt`, commit it, and push a tag with the same version, for example `v1.1.0`. The GitHub workflow [build.yml](.github/workflows/build.yml) then builds the firmware and publishes the release. Started by hand in the Actions tab, it only builds and keeps the firmware as an artifact.

## SD Card Files

Place GBA ROMs in the `/roms/gba` directory on the SD card. Use `.gba` files or `.zip` archives containing exactly one `.gba` ROM:

```text
/sdcard/roms/gba/game.gba
/sdcard/roms/gba/game.zip
```

Optional BIOS:

```text
/sdcard/bios/gba_bios.bin
```

Generated automatically at runtime:

```text
/sdcard/roms/gba/<ROM filename>.sav      Battery save
/sdcard/roms/gba/<ROM filename>.ss0      Save state slot S1
/sdcard/roms/gba/<ROM filename>.ss1      Save state slot S2
/sdcard/roms/gba/<ROM filename>.ss2      Save state slot S3
/sdcard/roms/gba/<ROM filename>.ss3      Save state slot S4
/sdcard/roms/gba/<ROM filename>.ss4      Save state slot S5
/sdcard/esp-mgba.cfg            Emulator settings
```

## Usage

After powering on, the ROM selection screen appears. Tap a ROM name to load the game. If there are more than 8 ROMs, scroll buttons appear on the right side.

Once in a game, virtual GBA buttons are displayed on screen. Tap the corresponding buttons to play. Multi-touch is supported — for example, the D-pad combined with A/B.

## Game Buttons

| On-screen button | Function |
| --- | --- |
| `UP` / `DOWN` / `LEFT` / `RIGHT` | GBA D-pad |
| `A` | GBA A button |
| `B` | GBA B button |
| `L` | GBA left shoulder button |
| `R` | GBA right shoulder button |
| `SELECT` | GBA Select button |
| `START` | GBA Start button |
| `MENU` | Pause the game and open the game menu |

## USB Controller Support (PS5 DualSense & Gamepads)

USB gamepads connected via USB OTG are supported alongside the on-screen touch controls:

- **Supported controllers**: Sony PS5 DualSense (`054C:0CE6`), DualSense Edge (`054C:0DF2`), DualShock 4 (`054C:05C4`, `054C:09CC`), generic USB HID gamepads, and wired XInput controllers.

### DualSense over Bluetooth

Bluetooth is off by default and is controlled in the title bar of the ROM list:

1. Tap `BT OFF`; the button changes to `BT ON`.
2. Tap `PAIR` (it shows `SEARCHING` for about 30 seconds).
3. Unplug the controller and hold **Create + PS** until its light bar flashes quickly. The button changes to `CONNECTED`.

A paired controller reconnects with a press of **PS**, also after a restart. Tap `BT ON` to switch Bluetooth off again: it then uses no CPU time and frees about 43 KB of internal RAM. A connected controller takes about 10 % of core 0: the firmware limits it to one report every 7.5 ms. Only one Bluetooth controller works at a time; USB gamepads work alongside it.

### Button mapping

| PS5 DualSense / Controller | GBA Function |
| --- | --- |
| `D-Pad` / `Left Stick` | GBA D-pad (`UP` / `DOWN` / `LEFT` / `RIGHT`) |
| `Circle` / `Triangle` (East / North) | GBA `A` |
| `Cross` / `Square` (South / West) | GBA `B` |
| `L1` / `L2` | GBA `L` |
| `R1` / `R2` | GBA `R` |
| `Create` (Share / Select) | GBA `SELECT` |
| `Options` (Start) | GBA `START` |
| `PS` button (Home) | Pause and open `MENU`, close it again |

## Game Menu

Tap `MENU` on the game screen, or press `PS` (Home) on the gamepad, to pause emulation and open the menu.

With a gamepad, USB or Bluetooth, the D-pad or the left stick moves the yellow cursor, and `Cross`, `Circle` or `Options` (South, East, Start) selects. `PS` closes the menu. If the menu was opened by touch, the first press only shows the cursor.

| Menu button | Function |
| --- | --- |
| `RESUME` | Return to the game |
| `ROMS` | Return to the ROM selection screen |
| `SAVE` | Save to the current save state slot and return to the game |
| `LOAD` | Load from the current save state slot and return to the game |
| `DELETE` | Delete the current save state slot |
| `SLOT-` / `SLOT+` | Switch between save state slots S1 through S5 |
| `AUDIO` | Toggle audio on/off |
| `VOL-` / `VOL+` | Decrease or increase volume by 10% |
| `60 FPS` / `MAX` | Speed: `60 FPS` = like the original console, `MAX` = as fast as the pictures can be drawn and shown |
| `FSKIP` | Cycle frame skip level, range 0 to 5 |
| `FPS` | Toggle FPS display on/off |
| `SCALE` | Cycle display scale: `1x`, `2x`, and `FULL`. `1x` shows the original 240×160 image without upscaling, `FULL` fills the screen without on-screen buttons, so it needs a gamepad |
| `LIN` / `NN` | Switch 2x upscaling filter: `LIN` = PPA linear filtering, `NN` = nearest-neighbor pixel scaling |
| `BIOS` | Toggle BIOS skip/run mode |
| `ASYNC` | Toggle audio sync option |
| `VSYNC` | Toggle video sync option |

The save state area shows the status of each slot, for example:

```text
S1 EMPTY
S2 USED
```

`EMPTY` means the slot has no save state yet. `USED` means a save state file exists.

`FSKIP` sets the manual frame skip floor: `0` shows every picture, `1` (the default) every second one. At `60 FPS`, this build also automatically raises the effective frame skip temporarily when the actual FPS drops, then gradually lowers it back to the manual value as performance recovers.

## Configuration File

Settings are stored in `/sdcard/esp-mgba.cfg`. Common options:

```ini
audio_enabled=0
fast_forward=0
audio_volume=80
frameskip=1
skip_bios=1
audio_sync=0
video_sync=0
show_fps=0
bluetooth=0
scale_linear=1
game_scale=2
```

`game_scale=1` is native 1x display with no upscaling; `game_scale=2` is 2x upscaling; `game_scale=3` is full screen. `fast_forward=1` is `MAX` speed. With `scale_linear=1`, 2x upscaling uses the linear filter; with `scale_linear=0`, it uses nearest-neighbor.

## Notes

- The ROM selection screen only scans `/roms/gba` on the SD card for `.gba` and `.zip` files.
- Each `.zip` archive should contain exactly one `.gba` ROM.
- Larger ROMs are loaded fully into PSRAM when possible; a paged ROM cache is used when memory is insufficient.
- Without `/bios/gba_bios.bin`, the emulator still runs most games, but some games or the BIOS intro behavior may differ.
