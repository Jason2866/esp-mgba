# Project Structure Investigation Report
## esp-mgba — PlatformIO Setup

---

## Summary Answers

| Question | Answer |
|---|---|
| **Chip target** | `esp32s31` (ESP32-S31, RISC-V architecture) |
| **ESP-IDF version** | `>= 6.1.0` (declared in `main/idf_component.yml`) |
| **Flash size** | 16 MB, DIO mode, 80 MHz |
| **PSRAM** | Octal PSRAM, 250 MHz (`CONFIG_SPIRAM_MODE_OCT`, `CONFIG_SPIRAM_SPEED_250M`) |
| **Custom partition table** | Yes — `partitions.csv` |
| **Board** | `esp32_s31_korvo1` (Espressif ESP32-S31 Korvo-1 audio board) |
| **Managed components** | Yes — via `main/idf_component.yml` |
| **Local components** | `components/esp32_s31_korvo1/` (board config), `components/gen_bmgr_codes/` (generated) |
| **mGBA submodule** | `main/thirdparty/mgba` — SmartArduino fork, `esp32-port` branch |

---

## 1. Chip Target

**`esp32s31`** — confirmed in multiple places:

- `sdkconfig`: `CONFIG_IDF_TARGET="esp32s31"`, `CONFIG_IDF_TARGET_ARCH="riscv"`, `CONFIG_IDF_TARGET_ESP32S31=y`
- `components/esp32_s31_korvo1/board_info.yaml`: `chip: esp32s31`
- `README.md`: "Chip target: ESP32-S31"
- Build command in README: `idf.py set-target esp32s31`

The ESP32-S31 is a RISC-V based chip with RGB LCD interface, PPA (Pixel Processing Accelerator), and octal PSRAM support. It is a relatively new Espressif chip (IDF ≥ 6.1.0 required).

---

## 2. ESP-IDF Version

**`>= 6.1.0`** — declared in `main/idf_component.yml`:

```yaml
dependencies:
  idf:
    version: '>=6.1.0'
```

The README confirms: "ESP-IDF: `>= 6.1.0`". This is a hard requirement due to ESP32-S31-specific APIs (`esp_lcd_panel_rgb`, `driver/ppa`, `esp_mm`, `esp_driver_ppa`, `esp_cache`).

---

## 3. Components under `components/`

Only one hand-authored component exists. The `components/gen_bmgr_codes/` directory (referenced in README) is **generated** by `idf.py bmgr` and is not in the repository (covered by `.gitignore`).

### `components/esp32_s31_korvo1/`

Board support package for the ESP32-S31 Korvo-1. Files:

| File | Purpose |
|---|---|
| `board_info.yaml` | Board identity: name `esp32_s31_korvo1`, chip `esp32s31`, version 1.0.0 |
| `board_peripherals.yaml` | GPIO/I2C/I2S pin assignments: I2C on GPIO0/1, I2S audio on GPIO2–6, speaker PA on GPIO7, SD power on GPIO39 |
| `board_devices.yaml` | Device configuration: ES8389 audio codec (DAC+ADC), microSD on SDMMC 4-bit (GPIO20–25), 800×480 RGB LCD (GPIO8–19/33–36/40/43–45), GT1151 touch controller on I2C |
| `board_devices.yaml` | Also configures SD card mount at `/sdcard` with FAT, format-if-mount-failed=false |
| `sdkconfig.defaults.board` | Board-level sdkconfig: `CONFIG_CODEC_ES8389_SUPPORT=y`, camera sensor OV3660 settings (unused by this project) |
| `setup_device.c` | Weak symbol `lcd_touch_factory_entry_t` that creates a GT1151 touch driver via `esp_lcd_touch_new_i2c_gt1151` |

The `idf.py bmgr -b esp32_s31_korvo1` command reads these YAML files and generates C source into `components/gen_bmgr_codes/`. The generated code is **not committed** (`.gitignore` entry `.cache`/`build`/`build-*`). **This is a critical blocker for PlatformIO**: the board manager code must be regenerated or committed.

---

## 4. Managed Components (`managed_components/`)

The `managed_components/` directory is **not committed** (listed in `.gitignore`). It is populated at build time by the IDF Component Manager reading `main/idf_component.yml`.

### `main/idf_component.yml` dependencies:

```yaml
dependencies:
  idf:
    version: '>=6.1.0'
  espressif/esp_board_manager: ^0.5.11
  espressif/esp_codec_dev: ~1.5
  espressif/led_strip: '*'
```

### Indirect dependencies (declared as `REQUIRES` in `main/CMakeLists.txt`):

```
esp_board_manager  esp_timer  heap  esp_lcd  esp_mm  esp_driver_ppa
esp_ringbuf  esp_rom  espressif__esp_lcd_touch  espressif__esp_codec_dev
```

The `espressif__esp_lcd_touch` and `espressif__esp_board_manager` packages pull in touch drivers (GT1151) as transitive dependencies.

**Note on `miniz.h`**: `main/main.c` includes `miniz.h` and uses `tinfl_decompress` for ZIP extraction. This header is **not** in `main/` or the mgba submodule. It is provided by the IDF `esp_rom` component (`REQUIRES esp_rom`). The comment at line 1800 of `main.c` says: *"ESP-ROM ships a stripped miniz with archive APIs disabled, so we do the container parsing ourselves and only use the raw tinfl deflate decoder."*

---

## 5. Top-level `CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp-mgba)
```

Minimal IDF boilerplate. No custom include paths, extra components, or component directories set at the top level. The project name is `esp-mgba`.

---

## 6. `sdkconfig.defaults` — Key Settings

### `sdkconfig.defaults` (project-level)

| Setting | Value |
|---|---|
| Flash size | 16 MB (`CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y`, `CONFIG_ESPTOOLPY_FLASHSIZE="16MB"`) |
| Flash mode | DIO, 80 MHz (from `sdkconfig`: `CONFIG_ESPTOOLPY_FLASHMODE="dio"`, `CONFIG_ESPTOOLPY_FLASHFREQ="80m"`) |
| Partition table | Custom, `partitions.csv` |
| PSRAM | Octal mode, 250 MHz (`CONFIG_SPIRAM_MODE_OCT=y`, `CONFIG_SPIRAM_SPEED_250M=y`) |
| PSRAM boot init | Yes (`CONFIG_SPIRAM_BOOT_INIT=y`) |
| PSRAM malloc | Use PSRAM for malloc (`CONFIG_SPIRAM_USE_MALLOC=y`) |
| PSRAM internal reserve | 81920 bytes (`CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL=81920`) |
| PSRAM XIP | XIP from PSRAM enabled (`CONFIG_SPIRAM_XIP_FROM_PSRAM=y`, `CONFIG_SPIRAM_FETCH_INSTRUCTIONS=y`, `CONFIG_SPIRAM_RODATA=y`) |
| CPU frequency | 320 MHz (`CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_320=y`) |
| Compiler optimization | Performance (`CONFIG_COMPILER_OPTIMIZATION_PERF=y`) |
| Assertions | Disabled (`CONFIG_COMPILER_OPTIMIZATION_ASSERTIONS_DISABLE=y`) |
| Log level | WARN and below (`CONFIG_LOG_DEFAULT_LEVEL_WARN=y`, level=2) |
| FreeRTOS in IRAM | Yes (`CONFIG_FREERTOS_IN_IRAM=y`) |
| WiFi | Disabled (`# CONFIG_ESP_WIFI_ENABLED is not set`) |
| Board | `esp32_s31_korvo1` with LCD, touch, audio codec, LED strip, power ctrl, FAT/SDMMC |
| DMA2D | In IRAM, ISR IRAM-safe |

### `components/esp32_s31_korvo1/sdkconfig.defaults.board`

| Setting | Value |
|---|---|
| ES8389 audio codec | `CONFIG_CODEC_ES8389_SUPPORT=y` |
| Camera sensor OV3660 | `CONFIG_CAMERA_OV3660=y` (unused in this project, from board template) |

---

## 7. Custom Partition Table (`partitions.csv`)

```csv
# Name,   Type, SubType, Offset,  Size,   Flags
nvs,      data, nvs,     0x9000,  0x6000,
phy_init, data, phy,     0xf000,  0x1000,
factory,  app,  factory, 0x10000, 3M,
```

A minimal single-app layout:
- **NVS**: 24 KB at 0x9000
- **PHY init**: 4 KB at 0xF000
- **factory app**: 3 MB at 0x10000 (starting at the standard IDF offset)
- No OTA partitions, no SPIFFS/LittleFS

The 3 MB app partition is large to accommodate the mGBA library and all emulator code. The remaining ~13 MB of flash is unused by the partition table (no FAT/SPIFFS partition for ROM storage — ROMs are on SD card).

---

## 8. Source Files in `main/`

| File | Purpose |
|---|---|
| `main.c` | Main application: 3040 lines. LCD framebuffer management, GBA ROM selection UI, mGBA core integration, PPA-accelerated 2× scaling, audio resampling (ES8389, I2S), touch input, ZIP decompression (using ROM tinfl), SD card ROM loading, save states, settings persistence |
| `rom_cache.c` | Demand-paged ROM cache: LRU page cache in PSRAM for large ROMs that don't fit fully in PSRAM. Pages ROMs from SD card in 64 KB slots. Provides `rom_cache_page_for_addr`, `rom_cache_load32/16/8` |
| `rom_cache.h` | Public interface for the ROM cache: `rom_cache_t` struct, `rom_cache_init/deinit`, `rom_cache_page_for_addr`, stats API |
| `idf_component.yml` | IDF Component Manager manifest with dependencies |
| `CMakeLists.txt` | Component registration, mGBA build configuration, compile flags, source file lists |
| `thirdparty/mgba/` | mGBA emulator submodule (SmartArduino fork, `esp32-port` branch) |

The `main/CMakeLists.txt` registers only `main.c` as `SRCS` (the mGBA submodule is a separate CMake target `mgba-esp`). `rom_cache.c` is added to mgba-esp via `target_sources`.

---

## 9. Special Compiler Flags and IDF Component Manager Settings

### Compiler flags (`main/CMakeLists.txt`)

Applied to both `${COMPONENT_LIB}` (main) and `mgba-esp`:
```
-O3
-fomit-frame-pointer
-fno-unwind-tables
-fno-asynchronous-unwind-tables
-fno-math-errno
```

Applied to the hot mGBA source files specifically (ARM interpreter, GBA memory, video renderer):
```
arm.c  isa-arm.c  isa-thumb.c  core.c  dma.c  gba.c  io.c  memory.c  timer.c  video.c
software-bg.c  software-mode0.c  software-obj.c  video-software.c
```

This overrides whatever `CONFIG_COMPILER_OPTIMIZATION_PERF` sets for these files, forcing `-O3` even if IDF defaults differ.

### Compile definitions

For `${COMPONENT_LIB}`:
```
COLOR_16_BIT  COLOR_5_6_5  ENABLE_VFS  ENABLE_DIRECTORIES
DISABLE_THREADING  ENABLE_VFS_FILE  MGBA_STANDALONE
```

For `mgba-esp`:
```
_GNU_SOURCE  NDEBUG  PATH_MAX=256  crc32=mgba_crc32
# MGBA_ESP_FAST_AUDIO_OFF   (commented out — audio fast path is ENABLED)
COLOR_16_BIT  COLOR_5_6_5  DISABLE_THREADING
ENABLE_VFS_FILE  MGBA_STANDALONE  MGBA_ROM_CACHE
```

### mGBA CMake options (in `main/CMakeLists.txt`)

```cmake
LIBMGBA_ONLY ON       # only libmgba, no frontends
BUILD_STATIC ON
BUILD_SHARED OFF
BUILD_LIBRETRO OFF
DISABLE_FRONTENDS ON
DISABLE_DEPS ON       # no external deps (zlib, png, etc.)
ENABLE_DEBUGGERS OFF
ENABLE_SCRIPTING OFF
ENABLE_VFS ON
ENABLE_EXTRA OFF
MINIMAL_CORE 2
M_CORE_GBA ON         # GBA core only
M_CORE_GB OFF         # no Game Boy
USE_PNG/ZLIB/LZMA/LIBZIP/SQLITE3/ELF/LUA/JSON_C/FFMPEG/DISCORD_RPC/FREETYPE OFF
```

### IDF Component Manager

The `idf_component.yml` in `main/` drives the component manager. No top-level `idf_component.yml` exists. No `IDF_COMPONENT_MANAGER` environment variable overrides were found.

---

## 10. Compiler Optimization

| Layer | Setting |
|---|---|
| IDF global | `CONFIG_COMPILER_OPTIMIZATION_PERF=y` → `-O2 -DNDEBUG` for most IDF code |
| Bootloader | `CONFIG_BOOTLOADER_COMPILER_OPTIMIZATION_SIZE=y` → `-Os` |
| Assertions | Disabled globally (`CONFIG_COMPILER_OPTIMIZATION_ASSERTIONS_DISABLE=y`) |
| mGBA hot paths | `-O3 -fomit-frame-pointer -fno-unwind-tables -fno-asynchronous-unwind-tables -fno-math-errno` |
| CPU | 320 MHz |

The project uses IRAM for FreeRTOS (`CONFIG_FREERTOS_IN_IRAM=y`), DMA2D ISR (`CONFIG_DMA2D_ISR_IRAM_SAFE=y`), and XIP from PSRAM (`CONFIG_SPIRAM_XIP_FROM_PSRAM=y`) to minimize flash execution overhead.

---

## Conclusions and Recommendations for PlatformIO Setup

### Critical challenges

1. **`idf.py bmgr` pre-build step** — The board manager code generator (`idf.py bmgr -b esp32_s31_korvo1`) must run before compilation. It reads YAML files in `components/esp32_s31_korvo1/` and writes C source to `components/gen_bmgr_codes/`. PlatformIO does not natively support custom `idf.py` subcommands. The recommended approach is to either:
   - Commit the generated `components/gen_bmgr_codes/` contents to the repository so PlatformIO can use them directly, **or**
   - Add a PlatformIO pre-build script (`extra_scripts`) that calls `idf.py bmgr` via a `subprocess` call.

2. **ESP32-S31 chip support** — PlatformIO's Espressif IDF framework must support `esp32s31`. This chip is new (IDF ≥ 6.1.0 required). PlatformIO's `platform-espressif32` with framework `espidf` must be at a version that bundles ESP-IDF ≥ 6.1.0 and includes the ESP32-S31 target. As of late 2025/2026, this may require a pre-release or custom platform version.

3. **mGBA submodule** — The `main/thirdparty/mgba` git submodule (SmartArduino fork, `esp32-port` branch) must be initialized (`git submodule update --init --recursive`) before building.

4. **Managed components** — PlatformIO with IDF framework supports the IDF Component Manager; it reads `idf_component.yml` and downloads dependencies to `managed_components/` automatically. This should work without changes.

### Recommended `platformio.ini` structure

```ini
[env:esp32s31]
platform = espressif32
framework = espidf
board = esp32s31  ; or custom board definition if not in PlatformIO's registry
board_build.partitions = partitions.csv
board_build.flash_size = 16MB
board_build.flash_mode = dio
board_build.f_flash = 80000000L
board_upload.flash_size = 16MB
```

### sdkconfig.defaults

PlatformIO respects `sdkconfig.defaults` in the project root when using the ESP-IDF framework — no changes needed to the existing file.

### PSRAM settings

The octal PSRAM at 250 MHz requires the `sdkconfig.defaults` settings already present. These will be picked up automatically.

### Custom board definition concern

The ESP32-S31 is not in PlatformIO's standard board registry (as of this writing). A custom `boards/esp32s31.json` board definition will likely be required, specifying:
- `cpu`: `esp32s31`
- `f_cpu`: `320000000L`
- `flash_size`: `16MB`
- Architecture: `riscv`

### Pre-build script for `bmgr`

A PlatformIO `extra_scripts` pre-build script (Python) should:
1. Check if `components/gen_bmgr_codes/` exists and is non-empty.
2. If not, call `idf.py bmgr -b esp32_s31_korvo1` via `subprocess`.

Alternatively, commit `components/gen_bmgr_codes/` to the repository (simplest solution for a PlatformIO workflow).
