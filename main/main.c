#include <dirent.h>
#include <fcntl.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <time.h>

#include "driver/gpio.h"
#include "driver/ppa.h"
#include "esp_cache.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_lcd_touch.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "dev_audio_codec.h"
#include "dev_display_lcd.h"
#include "dev_lcd_touch.h"
#include "esp_board_manager.h"
#include "esp_board_manager_defs.h"
#include "esp_codec_dev.h"

#include <mgba-util/audio-buffer.h>
#include <mgba-util/image.h>
#include <mgba-util/vfs.h>
#include <mgba/core/config.h>
#include <mgba/core/core.h>
#include <mgba/core/interface.h>
#include <mgba/gba/core.h>
#include <mgba/internal/gba/input.h>

#include "rom_cache.h"
#include "profiler.h"
#include "bt_gamepad.h"
#include "usb_gamepad.h"

#include "miniz.h"

#define GBA_WIDTH          240
#define GBA_HEIGHT         160
#define DEFAULT_GBA_SCALE  2
#define MIN_GBA_SCALE      1
#define MAX_GBA_SCALE      3
#define GBA_FRAME_US       16743  // 280896 cycles / 16777216 Hz
#define DEFAULT_FRAMESKIP  1
#define MAX_FRAMESKIP      5
#define DISPLAY_FRAME_DIV  1
#define AUTO_FRAMESKIP     1
#define AUTO_FSKIP_DOWN_FPS 57.0f
#define AUTO_FSKIP_UP_FPS   59.5f
#define SD_CARD_ROOT       "/sdcard"
#define ROM_DIR            SD_CARD_ROOT "/roms/gba"
#define BIOS_PATH          SD_CARD_ROOT "/bios/gba_bios.bin"
#define SETTINGS_PATH      SD_CARD_ROOT "/esp-mgba.cfg"
#define ROM_PATH_MAX       256
#define ROM_VISIBLE_MAX    8
#define ZIP_IO_CHUNK       4096
#define ZIP_DICT_SIZE      TINFL_LZ_DICT_SIZE
#define STATE_SLOT_COUNT   5
#define STATE_PATH_MAX     320
#define EMU_TASK_STACK     (16 * 1024)
#define EMU_TASK_PRIORITY  6
#define EMU_TASK_CORE      0
#define RENDER_TASK_STACK  (4 * 1024)
#define RENDER_TASK_PRIORITY 4
#define RENDER_TASK_CORE   1
#define TOUCH_TASK_STACK   (4 * 1024)
#define TOUCH_TASK_PRIORITY 5
#define TOUCH_TASK_CORE    1
#define AUDIO_TASK_STACK   (6 * 1024)
#define AUDIO_TASK_PRIORITY 6
#define AUDIO_TASK_CORE    1
#define AUDIO_CORE_SAMPLE_RATE 32768
#define AUDIO_CODEC_SAMPLE_RATE 48000
#define AUDIO_BUFFER_SAMPLES 2048
#define AUDIO_CHUNK_SAMPLES 256
#define AUDIO_RING_CHUNKS   96
#define AUDIO_MAX_POST_CHUNKS 8
#define ROM_SCAN_TASK_STACK (4 * 1024)
#define ROM_SCAN_TASK_PRIORITY 3
#define ROM_SCAN_TASK_CORE  0
#define ROM_SCAN_REDRAW_INTERVAL_US 250000
#define ROM_CACHE_PATH      SD_CARD_ROOT "/roms/.gba_rom_index"
#define ROM_CACHE_TEMP_PATH SD_CARD_ROOT "/roms/.gba_rom_index.tmp"
#define ROM_CACHE_MAGIC     0x524F4D47u
#define ROM_CACHE_VERSION   6u
#define AUDIO_CODEC_WRITE_SAMPLES 512
#define MEM_MONITOR_CORE   1
#define TOUCH_MAX_POINTS   5
#define TOUCH_POLL_MS      15
#define TOUCH_RELEASE_POLL_MS 20
#define TOUCH_UI_GUARD_MS 200
#define MEM_MONITOR_STACK  (3 * 1024)
#define MEM_MONITOR_PRIORITY 1
#define MEM_MONITOR_INTERVAL_MS 5000
#define AUDIO_PA_GPIO      GPIO_NUM_7
#define SD_POWER_GPIO      GPIO_NUM_39
#define FRAMEBUFFER_ALIGN  64
#define FONT_SCALE         3
#define FONT_W             5
#define FONT_H             7
#define USE_PPA_GAME_SCALE 1
#define GAME_MENU_X        188
#define GAME_MENU_Y        36
#define GAME_MENU_W        424
#define GAME_MENU_H        432
// Bluetooth buttons in the title bar of the ROM menu
#define BT_BUTTON_Y        32
#define BT_BUTTON_H        36
#define BT_TOGGLE_X        284
#define BT_TOGGLE_W        110
#define BT_PAIR_X          404
#define BT_PAIR_W          150

#define RGB565(r, g, b)    (uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | (((b) & 0xF8) >> 3))
#define KEY_MASK(key)      (1U << (key))

static const char *TAG = "esp-mgba";

typedef struct {
    struct mAVStream stream;
} esp_audio_stream_t;

typedef struct {
    const char *label;
    uint32_t key;
    int16_t x;
    int16_t y;
    int16_t w;
    int16_t h;
    uint16_t color;
} pad_button_t;

typedef struct {
    int16_t x;
    int16_t y;
    int16_t w;
    int16_t h;
} rect_t;

typedef enum {
    UI_MODE_ROM_SELECT,
    UI_MODE_GAME,
    UI_MODE_GAME_MENU,
} ui_mode_t;

typedef enum {
    EMU_CMD_NONE,
    EMU_CMD_RESUME,
    EMU_CMD_SAVE_STATE,
    EMU_CMD_LOAD_STATE,
    EMU_CMD_DELETE_STATE,
    EMU_CMD_TOGGLE_FAST,
    EMU_CMD_TOGGLE_AUDIO,
    EMU_CMD_VOLUME_DOWN,
    EMU_CMD_VOLUME_UP,
    EMU_CMD_CYCLE_FRAMESKIP,
    EMU_CMD_TOGGLE_SKIP_BIOS,
    EMU_CMD_TOGGLE_AUDIO_SYNC,
    EMU_CMD_TOGGLE_VIDEO_SYNC,
    EMU_CMD_TOGGLE_SHOW_FPS,
    EMU_CMD_TOGGLE_SCALE_LINEAR,
    EMU_CMD_CYCLE_SCALE,
    EMU_CMD_ROM_MENU,
    EMU_CMD_SLOT_PREV,
    EMU_CMD_SLOT_NEXT,
} emu_cmd_t;

typedef struct {
    const char *label;
    emu_cmd_t cmd;
    int16_t x;
    int16_t y;
    int16_t w;
    int16_t h;
    uint16_t color;
} menu_button_t;

static const pad_button_t s_buttons[] = {
    { "UP",     KEY_MASK(GBA_KEY_UP),      56,  176, 48, 48, RGB565(40, 54, 62) },
    { "LEFT",   KEY_MASK(GBA_KEY_LEFT),     8,  224, 48, 48, RGB565(40, 54, 62) },
    { "RIGHT",  KEY_MASK(GBA_KEY_RIGHT),  104,  224, 48, 48, RGB565(40, 54, 62) },
    { "DOWN",   KEY_MASK(GBA_KEY_DOWN),    56,  272, 48, 48, RGB565(40, 54, 62) },
    { "B",      KEY_MASK(GBA_KEY_B),      646,  242, 66, 58, RGB565(28, 104, 120) },
    { "A",      KEY_MASK(GBA_KEY_A),      724,  180, 66, 58, RGB565(28, 104, 120) },
    { "L",      KEY_MASK(GBA_KEY_L),       18,   24, 92, 42, RGB565(58, 66, 70) },
    { "R",      KEY_MASK(GBA_KEY_R),      690,   24, 92, 42, RGB565(58, 66, 70) },
    { "SELECT", KEY_MASK(GBA_KEY_SELECT), 264,  426, 108, 38, RGB565(64, 64, 64) },
    { "START",  KEY_MASK(GBA_KEY_START),  428,  426, 108, 38, RGB565(64, 64, 64) },
    { "MENU",   0,                        346,   24, 108, 38, RGB565(72, 72, 82) },
};

// Sorted by rows, and by columns within a row: the gamepad cursor relies on it.
static const menu_button_t s_menu_buttons[] = {
    { "RESUME",  EMU_CMD_RESUME,             208,  68, 118, 36, RGB565(44, 72, 74) },
    { "ROMS",    EMU_CMD_ROM_MENU,           472,  68, 118, 36, RGB565(68, 68, 76) },
    { "SAVE",    EMU_CMD_SAVE_STATE,         208, 132, 118, 36, RGB565(28, 104, 120) },
    { "LOAD",    EMU_CMD_LOAD_STATE,         340, 132, 118, 36, RGB565(58, 76, 116) },
    { "DELETE",  EMU_CMD_DELETE_STATE,       472, 132, 118, 36, RGB565(112, 48, 48) },
    { "SLOT-",   EMU_CMD_SLOT_PREV,          340, 202, 118, 36, RGB565(54, 64, 72) },
    { "SLOT+",   EMU_CMD_SLOT_NEXT,          472, 202, 118, 36, RGB565(54, 64, 72) },
    { "AUDIO",   EMU_CMD_TOGGLE_AUDIO,       208, 284, 118, 36, RGB565(52, 92, 116) },
    { "VOL-",    EMU_CMD_VOLUME_DOWN,        340, 284, 118, 36, RGB565(70, 70, 84) },
    { "VOL+",    EMU_CMD_VOLUME_UP,          472, 284, 118, 36, RGB565(70, 70, 84) },
    { "FAST",    EMU_CMD_TOGGLE_FAST,        208, 330, 118, 36, RGB565(118, 88, 34) },
    { "FSKIP",   EMU_CMD_CYCLE_FRAMESKIP,    340, 330, 118, 36, RGB565(82, 74, 120) },
    { "FPS",     EMU_CMD_TOGGLE_SHOW_FPS,    472, 330, 118, 36, RGB565(82, 92, 74) },
    { "SCALE",   EMU_CMD_CYCLE_SCALE,        208, 376, 118, 36, RGB565(84, 78, 108) },
    { "FILTER",  EMU_CMD_TOGGLE_SCALE_LINEAR,340, 376, 118, 36, RGB565(84, 78, 108) },
    { "SKIP",    EMU_CMD_TOGGLE_SKIP_BIOS,   472, 376, 118, 36, RGB565(82, 86, 68) },
    { "ASYNC",   EMU_CMD_TOGGLE_AUDIO_SYNC,  208, 422, 118, 36, RGB565(76, 86, 112) },
    { "VSYNC",   EMU_CMD_TOGGLE_VIDEO_SYNC,  472, 422, 118, 36, RGB565(76, 96, 94) },
};
#define MENU_BUTTON_COUNT (sizeof(s_menu_buttons) / sizeof(s_menu_buttons[0]))

static _Atomic uint32_t s_keys;
static _Atomic ui_mode_t s_ui_mode;
static _Atomic bool s_rom_menu_ready;
static _Atomic bool s_rom_scan_done;
static _Atomic bool s_rom_list_initialized;
static _Atomic bool s_rom_scan_success;
static _Atomic bool s_rom_scan_retry;
static _Atomic bool s_fast_forward;
static _Atomic bool s_audio_enabled;
static _Atomic bool s_audio_paused;
static _Atomic uint8_t s_audio_volume;
static _Atomic uint8_t s_frameskip;
static _Atomic bool s_skip_bios;
static _Atomic bool s_audio_sync;
static _Atomic bool s_video_sync;
static _Atomic bool s_show_fps;
static _Atomic bool s_bluetooth;
static _Atomic bool s_save_settings;  // asks the emulator task, which owns the SD card
static _Atomic bool s_scale_linear = true;
static _Atomic uint8_t s_game_scale;
static _Atomic size_t s_rom_list_offset;
// Gamepad cursor in the ROM list (absolute index); shown after the first pad input.
static _Atomic size_t s_rom_cursor;
static _Atomic bool s_rom_cursor_visible;
// Gamepad cursor in the game menu (index in s_menu_buttons).
static _Atomic size_t s_menu_cursor;
static _Atomic bool s_menu_cursor_visible;
static _Atomic uint8_t s_state_slot;
static SemaphoreHandle_t s_ui_lock;
static QueueHandle_t s_rom_queue;
static QueueHandle_t s_emu_cmd_queue;
static mColor *s_framebuffers[2];
static mColor *s_active_framebuffer;
static mColor *s_render_framebuffer;
// mGBA draws on core 1 and the display takes its newest finished frame.
static struct mCore *s_thread_frames_core;

bool GBACoreUsesThreadRenderer(struct mCore *core);
extern uint64_t g_gba_thread_busy_us, g_gba_thread_wait_us;  // thread-renderer.c
const void *GBACoreLatestFrame(struct mCore *core);
void GBACoreDrawNextFrame(struct mCore *core, bool draw);
void GBACoreWaitForDrawing(struct mCore *core);
static void request_render_frame(void);
static SemaphoreHandle_t s_frame_lock;
static TaskHandle_t s_render_task_handle;
static uint16_t *s_lcd_fb;
static uint16_t s_lcd_width;
static uint16_t s_lcd_height;
static esp_lcd_touch_handle_t s_touch_handle;
static TaskHandle_t s_touch_task_handle;
static bool s_touch_irq_mode;
static esp_codec_dev_handle_t s_audio_codec;
static RingbufHandle_t s_audio_ringbuf;
static esp_audio_stream_t s_audio_stream;
static _Atomic uint32_t s_audio_source_rate;
static _Atomic uint32_t s_audio_post_count;
static _Atomic uint32_t s_audio_write_count;
static _Atomic uint32_t s_audio_drop_count;
static bool s_audio_codec_opened;
static _Atomic bool s_audio_codec_wanted;
static bool s_audio_pa_enabled;
static uint8_t s_audio_codec_volume_applied;
// Integer box-averaging resampler (after Adafruit Retro Metro's gba_resample.h),
// stereo. Each output sample is the average of the input over its time span.
// Time is counted in 1 / (in_rate * out_rate) s with both rates divided by their
// GCD (32768 -> 48000 Hz becomes 256 : 375), so the sums fit in 32 bits and
// every output sample costs one hardware division per channel instead of the
// software double-precision math of mGBA's cosine resampler.
typedef struct {
    uint32_t in_rate;   // time span of one output sample
    uint32_t out_rate;  // time span of one input sample
    uint32_t fill;      // how much of the current output span is in
    int32_t sum_l;
    int32_t sum_r;
} audio_box_resampler_t;

static audio_box_resampler_t s_audio_resampler;
static size_t s_audio_pending_frames;
static int16_t s_audio_write_buf[AUDIO_CODEC_WRITE_SAMPLES * 2];
static const int16_t s_audio_silence_chunk[AUDIO_CHUNK_SAMPLES * 2];
static ppa_client_handle_t s_ppa_srm;
static SemaphoreHandle_t s_ppa_done_sem;
static void *s_rom_data;
static size_t s_rom_size;
static char s_loaded_rom_path[ROM_PATH_MAX];
// The ROM played last (settings key last_rom), preselected in the ROM menu.
static char s_last_rom_path[ROM_PATH_MAX];
typedef struct {
    char path[ROM_PATH_MAX];
    size_t size;
    int64_t modified;
} rom_entry_t;

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t count;
    int64_t directory_modified;
    uint64_t directory_size;
    uint64_t names_xor;
    uint64_t names_sum;
} rom_cache_header_t;

typedef struct {
    uint32_t count;
    uint64_t names_xor;
    uint64_t names_sum;
} rom_name_fingerprint_t;

typedef struct {
    char path[ROM_PATH_MAX];
    uint64_t size;
    int64_t modified;
} rom_cache_entry_t;

static rom_entry_t *s_roms;
static size_t s_rom_capacity;
static _Atomic size_t s_rom_count;
static bool s_game_running;
static rect_t s_game_rect;
static char s_state_path[STATE_PATH_MAX];

static void fill_rect(int x, int y, int w, int h, uint16_t color);
static void redraw_game_screen(void);
static void draw_game_menu(void);
static void make_state_slot_path(uint8_t slot, char *out, size_t out_size);
static bool ppa_trans_done_cb(ppa_client_handle_t ppa_client, ppa_event_data_t *event_data, void *user_data);
static void audio_rate_changed(struct mAVStream *stream, unsigned rate);
static void audio_post_buffer(struct mAVStream *stream, struct mAudioBuffer *buffer);

static void ui_lock(void)
{
    if (s_ui_lock) {
        xSemaphoreTake(s_ui_lock, portMAX_DELAY);
    }
}

static void ui_unlock(void)
{
    if (s_ui_lock) {
        xSemaphoreGive(s_ui_lock);
    }
}

typedef struct {
    char ch;
    uint8_t rows[FONT_H];
} glyph_t;

static const glyph_t s_font[] = {
    { ' ', { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } },
    { '.', { 0x00, 0x00, 0x00, 0x00, 0x00, 0x0c, 0x0c } },
    { '+', { 0x00, 0x04, 0x04, 0x1f, 0x04, 0x04, 0x00 } },
    { '-', { 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00 } },
    { '_', { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1f } },
    { '/', { 0x01, 0x02, 0x04, 0x04, 0x08, 0x10, 0x00 } },
    { ':', { 0x00, 0x0c, 0x0c, 0x00, 0x0c, 0x0c, 0x00 } },
    { '0', { 0x0e, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0e } },
    { '1', { 0x04, 0x0c, 0x04, 0x04, 0x04, 0x04, 0x0e } },
    { '2', { 0x0e, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1f } },
    { '3', { 0x1e, 0x01, 0x01, 0x0e, 0x01, 0x01, 0x1e } },
    { '4', { 0x02, 0x06, 0x0a, 0x12, 0x1f, 0x02, 0x02 } },
    { '5', { 0x1f, 0x10, 0x10, 0x1e, 0x01, 0x01, 0x1e } },
    { '6', { 0x06, 0x08, 0x10, 0x1e, 0x11, 0x11, 0x0e } },
    { '7', { 0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 } },
    { '8', { 0x0e, 0x11, 0x11, 0x0e, 0x11, 0x11, 0x0e } },
    { '9', { 0x0e, 0x11, 0x11, 0x0f, 0x01, 0x02, 0x0c } },
    { 'A', { 0x0e, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11 } },
    { 'B', { 0x1e, 0x11, 0x11, 0x1e, 0x11, 0x11, 0x1e } },
    { 'C', { 0x0f, 0x10, 0x10, 0x10, 0x10, 0x10, 0x0f } },
    { 'D', { 0x1e, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1e } },
    { 'E', { 0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x1f } },
    { 'F', { 0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x10 } },
    { 'G', { 0x0f, 0x10, 0x10, 0x13, 0x11, 0x11, 0x0f } },
    { 'H', { 0x11, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11 } },
    { 'I', { 0x0e, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0e } },
    { 'J', { 0x01, 0x01, 0x01, 0x01, 0x11, 0x11, 0x0e } },
    { 'K', { 0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11 } },
    { 'L', { 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1f } },
    { 'M', { 0x11, 0x1b, 0x15, 0x15, 0x11, 0x11, 0x11 } },
    { 'N', { 0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11 } },
    { 'O', { 0x0e, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e } },
    { 'P', { 0x1e, 0x11, 0x11, 0x1e, 0x10, 0x10, 0x10 } },
    { 'Q', { 0x0e, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0d } },
    { 'R', { 0x1e, 0x11, 0x11, 0x1e, 0x14, 0x12, 0x11 } },
    { 'S', { 0x0f, 0x10, 0x10, 0x0e, 0x01, 0x01, 0x1e } },
    { 'T', { 0x1f, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04 } },
    { 'U', { 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e } },
    { 'V', { 0x11, 0x11, 0x11, 0x11, 0x11, 0x0a, 0x04 } },
    { 'W', { 0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0a } },
    { 'X', { 0x11, 0x11, 0x0a, 0x04, 0x0a, 0x11, 0x11 } },
    { 'Y', { 0x11, 0x11, 0x0a, 0x04, 0x04, 0x04, 0x04 } },
    { 'Z', { 0x1f, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1f } },
};

static const uint8_t *glyph_rows(char ch)
{
    static const uint8_t missing[FONT_H] = { 0x1f, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1f };

    if (ch >= 'a' && ch <= 'z') {
        ch = (char)(ch - 'a' + 'A');
    }

    for (size_t i = 0; i < sizeof(s_font) / sizeof(s_font[0]); ++i) {
        if (s_font[i].ch == ch) {
            return s_font[i].rows;
        }
    }
    return missing;
}

static bool IRAM_ATTR ppa_trans_done_cb(ppa_client_handle_t ppa_client, ppa_event_data_t *event_data, void *user_data)
{
    (void)ppa_client;
    (void)event_data;
    (void)user_data;
    BaseType_t higher = pdFALSE;
    if (s_ppa_done_sem) {
        xSemaphoreGiveFromISR(s_ppa_done_sem, &higher);
    }
    return higher == pdTRUE;
}

static void flush_lcd_rect(int x, int y, int w, int h)
{
    if (!s_lcd_fb || !s_lcd_width || !s_lcd_height || w <= 0 || h <= 0) {
        return;
    }

    if (x < 0) {
        w += x;
        x = 0;
    }
    if (y < 0) {
        h += y;
        y = 0;
    }
    if (x + w > s_lcd_width) {
        w = s_lcd_width - x;
    }
    if (y + h > s_lcd_height) {
        h = s_lcd_height - y;
    }
    if (w <= 0 || h <= 0) {
        return;
    }

    const size_t line_bytes = (size_t)s_lcd_width * sizeof(uint16_t);
    uintptr_t start = (uintptr_t)s_lcd_fb + (size_t)y * line_bytes + (size_t)x * sizeof(uint16_t);
    uintptr_t end = (uintptr_t)s_lcd_fb + (size_t)(y + h - 1) * line_bytes + (size_t)(x + w) * sizeof(uint16_t);
    uintptr_t aligned_start = start & ~(uintptr_t)(FRAMEBUFFER_ALIGN - 1);
    uintptr_t aligned_end = (end + FRAMEBUFFER_ALIGN - 1) & ~(uintptr_t)(FRAMEBUFFER_ALIGN - 1);

    esp_err_t ret = esp_cache_msync((void *)aligned_start, aligned_end - aligned_start,
                                    ESP_CACHE_MSYNC_FLAG_DIR_C2M);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "LCD cache flush failed: %s", esp_err_to_name(ret));
    }
}

static void flush_lcd_fb(void)
{
    flush_lcd_rect(0, 0, s_lcd_width, s_lcd_height);
}

static void draw_char(int x, int y, char ch, uint16_t color, int scale)
{
    const uint8_t *rows = glyph_rows(ch);
    for (int row = 0; row < FONT_H; ++row) {
        for (int col = 0; col < FONT_W; ++col) {
            if (rows[row] & (1U << (FONT_W - 1 - col))) {
                fill_rect(x + col * scale, y + row * scale, scale, scale, color);
            }
        }
    }
}

static void draw_text(int x, int y, const char *text, uint16_t color, int scale, int max_px)
{
    int cursor = x;
    int step = (FONT_W + 1) * scale;
    while (*text && cursor + FONT_W * scale <= x + max_px) {
        unsigned char ch = (unsigned char)*text++;
        if (ch >= 0x80) {
            // UTF-8 (file names): one placeholder per character, not per byte.
            while (((unsigned char)*text & 0xC0) == 0x80) {
                ++text;
            }
            ch = '?';
        }
        draw_char(cursor, y, (char)ch, color, scale);
        cursor += step;
    }
}

static void *aligned_calloc_caps(size_t alignment, size_t count, size_t size, uint32_t caps)
{
    void *ptr = heap_caps_aligned_calloc(alignment, count, size, caps);
    if (ptr) {
        return ptr;
    }

    ptr = heap_caps_aligned_alloc(alignment, count * size, caps);
    if (ptr) {
        memset(ptr, 0, count * size);
    }
    return ptr;
}

static const char *path_basename(const char *path)
{
    const char *slash = strrchr(path, '/');
    return slash ? slash + 1 : path;
}

static bool has_gba_ext(const char *name)
{
    size_t len = strlen(name);
    if (len < 4) {
        return false;
    }

    const char *ext = &name[len - 4];
    return (ext[0] == '.') &&
           (ext[1] == 'g' || ext[1] == 'G') &&
           (ext[2] == 'b' || ext[2] == 'B') &&
           (ext[3] == 'a' || ext[3] == 'A');
}

static bool has_zip_ext(const char *name)
{
    size_t len = strlen(name);
    if (len < 4) {
        return false;
    }

    const char *ext = &name[len - 4];
    return (ext[0] == '.') &&
           (ext[1] == 'z' || ext[1] == 'Z') &&
           (ext[2] == 'i' || ext[2] == 'I') &&
           (ext[3] == 'p' || ext[3] == 'P');
}

static bool file_metadata(const char *path, size_t *size, int64_t *modified)
{
    struct stat info;
    if (stat(path, &info) != 0 || info.st_size < 0 || (uintmax_t)info.st_size > SIZE_MAX) {
        return false;
    }

    *size = (size_t)info.st_size;
    *modified = (int64_t)info.st_mtime;
    return true;
}

static bool rom_directory_marker(int64_t *modified, uint64_t *size)
{
    struct stat info;
    if (stat(ROM_DIR, &info) != 0 || info.st_size < 0) {
        return false;
    }

    *modified = (int64_t)info.st_mtime;
    *size = (uint64_t)info.st_size;
    return true;
}

static void format_rom_size(size_t bytes, char *out, size_t out_size)
{
    if (bytes >= 1024 * 1024) {
        unsigned tenths = (unsigned)((bytes * 10 + 512 * 1024) / (1024 * 1024));
        snprintf(out, out_size, "%u.%uM", tenths / 10, tenths % 10);
    } else if (bytes >= 1024) {
        snprintf(out, out_size, "%uK", (unsigned)((bytes + 512) / 1024));
    } else {
        snprintf(out, out_size, "%uB", (unsigned)bytes);
    }
}

static bool point_in_rect(uint16_t x, uint16_t y, int16_t rx, int16_t ry, int16_t rw, int16_t rh)
{
    return x >= rx && x < rx + rw && y >= ry && y < ry + rh;
}

static void fill_rect(int x, int y, int w, int h, uint16_t color)
{
    if (!s_lcd_fb || w <= 0 || h <= 0) {
        return;
    }
    if (x < 0) {
        w += x;
        x = 0;
    }
    if (y < 0) {
        h += y;
        y = 0;
    }
    if (x + w > s_lcd_width) {
        w = s_lcd_width - x;
    }
    if (y + h > s_lcd_height) {
        h = s_lcd_height - y;
    }
    if (w <= 0 || h <= 0) {
        return;
    }

    for (int row = 0; row < h; ++row) {
        uint16_t *dst = s_lcd_fb + (y + row) * s_lcd_width + x;
        for (int col = 0; col < w; ++col) {
            dst[col] = color;
        }
    }
}

static void draw_border(int x, int y, int w, int h, uint16_t color)
{
    fill_rect(x, y, w, 2, color);
    fill_rect(x, y + h - 2, w, 2, color);
    fill_rect(x, y, 2, h, color);
    fill_rect(x + w - 2, y, 2, h, color);
}

static void draw_soft_button(int x, int y, int w, int h, uint16_t fill, uint16_t border)
{
    fill_rect(x, y, w, h, fill);
    draw_border(x, y, w, h, border);
    fill_rect(x + 8, y + 6, w - 16, 2, RGB565(92, 152, 160));
}

static void draw_triangle_up(int cx, int cy, int half, uint16_t color)
{
    for (int row = 0; row <= half; ++row) {
        int width = row * 2 + 1;
        fill_rect(cx - row, cy - half + row, width, 2, color);
    }
}

static void draw_triangle_down(int cx, int cy, int half, uint16_t color)
{
    for (int row = 0; row <= half; ++row) {
        int width = (half - row) * 2 + 1;
        fill_rect(cx - half + row, cy + row, width, 2, color);
    }
}

static void draw_page_button(int x, int y, int w, int h, bool up, bool enabled)
{
    uint16_t fill = enabled ? RGB565(46, 62, 70) : RGB565(30, 36, 40);
    uint16_t border = enabled ? RGB565(184, 204, 208) : RGB565(78, 88, 92);
    uint16_t icon = enabled ? RGB565(242, 248, 238) : RGB565(112, 122, 126);

    fill_rect(x, y, w, h, fill);
    draw_border(x, y, w, h, border);
    if (up) {
        draw_triangle_up(x + w / 2, y + h / 2 + 4, 14, icon);
    } else {
        draw_triangle_down(x + w / 2, y + h / 2 - 14, 14, icon);
    }
}

static void draw_dpad_arrow(const pad_button_t *btn, uint16_t color)
{
    int cx = btn->x + btn->w / 2;
    int cy = btn->y + btn->h / 2;
    int half = btn->w / 4;

    if (btn->key == KEY_MASK(GBA_KEY_UP)) {
        for (int i = 0; i < half; ++i) {
            fill_rect(cx - i, cy - half + i, i * 2 + 1, 2, color);
        }
        fill_rect(cx - 4, cy, 8, 14, color);
    } else if (btn->key == KEY_MASK(GBA_KEY_DOWN)) {
        fill_rect(cx - 4, cy - 14, 8, 14, color);
        for (int i = 0; i < half; ++i) {
            fill_rect(cx - half + i, cy + i, (half - i) * 2 + 1, 2, color);
        }
    } else if (btn->key == KEY_MASK(GBA_KEY_LEFT)) {
        for (int i = 0; i < half; ++i) {
            fill_rect(cx - half + i, cy - i, 2, i * 2 + 1, color);
        }
        fill_rect(cx, cy - 4, 14, 8, color);
    } else if (btn->key == KEY_MASK(GBA_KEY_RIGHT)) {
        fill_rect(cx - 14, cy - 4, 14, 8, color);
        for (int i = 0; i < half; ++i) {
            fill_rect(cx + i, cy - half + i, 2, (half - i) * 2 + 1, color);
        }
    }
}

static void clear_screen(uint16_t color)
{
    fill_rect(0, 0, s_lcd_width, s_lcd_height, color);
}

static void draw_button(const pad_button_t *btn)
{
    bool pressed = (atomic_load(&s_keys) & btn->key) != 0;
    uint16_t color = pressed ? RGB565(230, 210, 92) : btn->color;
    uint16_t border = pressed ? RGB565(255, 248, 184) : RGB565(210, 220, 220);
    bool is_dpad = btn->key & (KEY_MASK(GBA_KEY_UP) | KEY_MASK(GBA_KEY_DOWN) |
                               KEY_MASK(GBA_KEY_LEFT) | KEY_MASK(GBA_KEY_RIGHT));

    if (is_dpad) {
        draw_soft_button(btn->x, btn->y, btn->w, btn->h, color, border);
        draw_dpad_arrow(btn, RGB565(246, 250, 240));
    } else if (btn->key & (KEY_MASK(GBA_KEY_A) | KEY_MASK(GBA_KEY_B))) {
        draw_soft_button(btn->x, btn->y, btn->w, btn->h, color, border);
        int scale = 4;
        int text_w = FONT_W * scale;
        int text_h = FONT_H * scale;
        draw_text(btn->x + (btn->w - text_w) / 2, btn->y + (btn->h - text_h) / 2,
                  btn->label, RGB565(250, 252, 238), scale, btn->w - 4);
    } else {
        draw_soft_button(btn->x, btn->y, btn->w, btn->h, color, border);
        int scale = strlen(btn->label) > 2 ? 2 : 3;
        int text_w = (int)strlen(btn->label) * FONT_W * scale +
                     ((int)strlen(btn->label) - 1) * scale;
        int text_h = FONT_H * scale;
        draw_text(btn->x + (btn->w - text_w) / 2, btn->y + (btn->h - text_h) / 2,
                  btn->label, RGB565(245, 248, 240), scale, btn->w - 4);
    }
}

static void draw_menu_button(const menu_button_t *btn)
{
    char state_label[20];
    const char *label = btn->label;
    uint16_t fill = btn->color;
    if (btn->cmd == EMU_CMD_TOGGLE_FAST) {
        bool fast = atomic_load(&s_fast_forward);
        snprintf(state_label, sizeof(state_label), "%s", fast ? "MAX" : "60 FPS");
        label = state_label;
        fill = fast ? RGB565(48, 126, 62) : RGB565(118, 88, 34);
    } else if (btn->cmd == EMU_CMD_TOGGLE_AUDIO) {
        bool audio = atomic_load(&s_audio_enabled);
        snprintf(state_label, sizeof(state_label), "AUDIO %s", audio ? "ON" : "OFF");
        label = state_label;
        fill = audio ? RGB565(48, 110, 132) : RGB565(52, 66, 76);
    } else if (btn->cmd == EMU_CMD_VOLUME_DOWN || btn->cmd == EMU_CMD_VOLUME_UP) {
        snprintf(state_label, sizeof(state_label), "%s %u", btn->label, (unsigned)atomic_load(&s_audio_volume));
        label = state_label;
    } else if (btn->cmd == EMU_CMD_CYCLE_FRAMESKIP) {
        snprintf(state_label, sizeof(state_label), "FSKIP %u", (unsigned)atomic_load(&s_frameskip));
        label = state_label;
    } else if (btn->cmd == EMU_CMD_TOGGLE_SKIP_BIOS) {
        bool skip = atomic_load(&s_skip_bios);
        snprintf(state_label, sizeof(state_label), "BIOS %s", skip ? "SKIP" : "RUN");
        label = state_label;
        fill = skip ? RGB565(82, 104, 70) : RGB565(116, 78, 58);
    } else if (btn->cmd == EMU_CMD_TOGGLE_AUDIO_SYNC) {
        bool sync = atomic_load(&s_audio_sync);
        snprintf(state_label, sizeof(state_label), "ASYNC %s", sync ? "ON" : "OFF");
        label = state_label;
        fill = sync ? RGB565(52, 104, 132) : RGB565(76, 86, 112);
    } else if (btn->cmd == EMU_CMD_TOGGLE_VIDEO_SYNC) {
        bool sync = atomic_load(&s_video_sync);
        snprintf(state_label, sizeof(state_label), "VSYNC %s", sync ? "ON" : "OFF");
        label = state_label;
        fill = sync ? RGB565(50, 118, 96) : RGB565(76, 96, 94);
    } else if (btn->cmd == EMU_CMD_TOGGLE_SHOW_FPS) {
        bool show = atomic_load(&s_show_fps);
        snprintf(state_label, sizeof(state_label), "FPS %s", show ? "ON" : "OFF");
        label = state_label;
        fill = show ? RGB565(70, 118, 62) : RGB565(82, 92, 74);
    } else if (btn->cmd == EMU_CMD_CYCLE_SCALE) {
        uint8_t scale = atomic_load(&s_game_scale);
        if (scale >= MAX_GBA_SCALE) {
            snprintf(state_label, sizeof(state_label), "FULL");
        } else {
            snprintf(state_label, sizeof(state_label), "SCALE %ux", (unsigned)scale);
        }
        label = state_label;
        fill = scale == 1 ? RGB565(92, 86, 118) : RGB565(46, 112, 126);
    } else if (btn->cmd == EMU_CMD_TOGGLE_SCALE_LINEAR) {
        bool linear = atomic_load(&s_scale_linear);
        snprintf(state_label, sizeof(state_label), "%s", linear ? "LIN" : "NN");
        label = state_label;
        fill = linear ? RGB565(46, 112, 126) : RGB565(84, 78, 108);
    }

    draw_soft_button(btn->x, btn->y, btn->w, btn->h, fill, RGB565(210, 220, 220));
    if (atomic_load(&s_menu_cursor_visible) && btn == &s_menu_buttons[atomic_load(&s_menu_cursor)]) {
        // Inside the button, so drawing the button again removes it.
        draw_border(btn->x, btn->y, btn->w, btn->h, RGB565(255, 222, 96));
        draw_border(btn->x + 2, btn->y + 2, btn->w - 4, btn->h - 4, RGB565(255, 222, 96));
    }
    int scale = strlen(label) > 5 || btn->w < 130 ? 2 : 3;
    int text_w = (int)strlen(label) * FONT_W * scale +
                 ((int)strlen(label) - 1) * scale;
    int text_h = FONT_H * scale;
    draw_text(btn->x + (btn->w - text_w) / 2, btn->y + (btn->h - text_h) / 2,
              label, RGB565(245, 248, 240), scale, btn->w - 4);
}

static void flush_button_rect(const pad_button_t *btn)
{
    flush_lcd_rect(btn->x, btn->y, btn->w, btn->h);
}

static void draw_buttons(void)
{
    ui_lock();
    int min_x = s_lcd_width;
    int min_y = s_lcd_height;
    int max_x = 0;
    int max_y = 0;

    for (size_t i = 0; i < sizeof(s_buttons) / sizeof(s_buttons[0]); ++i) {
        const pad_button_t *btn = &s_buttons[i];
        draw_button(btn);
        if (btn->x < min_x) {
            min_x = btn->x;
        }
        if (btn->y < min_y) {
            min_y = btn->y;
        }
        if (btn->x + btn->w > max_x) {
            max_x = btn->x + btn->w;
        }
        if (btn->y + btn->h > max_y) {
            max_y = btn->y + btn->h;
        }
    }
    flush_lcd_rect(min_x, min_y, max_x - min_x, max_y - min_y);
    ui_unlock();
}

static void draw_changed_buttons(uint32_t old_keys, uint32_t new_keys)
{
    uint32_t changed = old_keys ^ new_keys;
    if (!changed) {
        return;
    }

    ui_lock();
    for (size_t i = 0; i < sizeof(s_buttons) / sizeof(s_buttons[0]); ++i) {
        const pad_button_t *btn = &s_buttons[i];
        if (changed & btn->key) {
            draw_button(btn);
            flush_button_rect(btn);
        }
    }
    ui_unlock();
}

static void draw_label_button(int x, int w, const char *label, uint16_t fill)
{
    draw_soft_button(x, BT_BUTTON_Y, w, BT_BUTTON_H, fill, RGB565(210, 220, 220));
    int text_w = (int)strlen(label) * (FONT_W + 1) * 2 - 2;
    draw_text(x + (w - text_w) / 2, BT_BUTTON_Y + (BT_BUTTON_H - FONT_H * 2) / 2, label,
              RGB565(245, 248, 240), 2, w - 4);
}

static void draw_bluetooth_buttons(void)
{
    const uint16_t gray = RGB565(52, 66, 76), blue = RGB565(48, 110, 132);
    switch (bt_gamepad_state()) {
    case BT_GAMEPAD_OFF:
        draw_label_button(BT_TOGGLE_X, BT_TOGGLE_W, "BT OFF", gray);
        return;
    case BT_GAMEPAD_BUSY:
        draw_label_button(BT_TOGGLE_X, BT_TOGGLE_W, "BT ...", gray);
        return;
    case BT_GAMEPAD_FAILED:
        draw_label_button(BT_TOGGLE_X, BT_TOGGLE_W, "BT ERR", RGB565(112, 48, 48));
        return;
    case BT_GAMEPAD_ON:
        draw_label_button(BT_PAIR_X, BT_PAIR_W, "PAIR", gray);
        break;
    case BT_GAMEPAD_SEARCHING:
        draw_label_button(BT_PAIR_X, BT_PAIR_W, "SEARCHING", RGB565(118, 88, 34));
        break;
    case BT_GAMEPAD_CONNECTED:
        draw_label_button(BT_PAIR_X, BT_PAIR_W, "CONNECTED", RGB565(48, 126, 62));
        break;
    }
    draw_label_button(BT_TOGGLE_X, BT_TOGGLE_W, "BT ON", blue);
}

static void draw_rom_menu(bool scanning)
{
    ui_lock();
    if (atomic_load(&s_ui_mode) != UI_MODE_ROM_SELECT || !atomic_load(&s_rom_menu_ready)) {
        ui_unlock();
        return;
    }
    size_t count = atomic_load(&s_rom_count);
    clear_screen(RGB565(12, 18, 24));
    fill_rect(40, 26, s_lcd_width - 80, 48, RGB565(32, 44, 54));
    draw_border(40, 26, s_lcd_width - 80, 48, RGB565(180, 198, 204));
    draw_text(58, 40, "SELECT ROM", RGB565(235, 240, 230), FONT_SCALE, s_lcd_width - 116);
    draw_bluetooth_buttons();

    size_t offset = atomic_load(&s_rom_list_offset);
    if (offset >= count) {
        offset = 0;
        atomic_store(&s_rom_list_offset, 0);
    }
    size_t remaining = count > offset ? count - offset : 0;
    size_t visible = remaining < ROM_VISIBLE_MAX ? remaining : ROM_VISIBLE_MAX;
    bool cursor_visible = atomic_load(&s_rom_cursor_visible);
    size_t cursor = atomic_load(&s_rom_cursor);
    for (size_t i = 0; i < visible; ++i) {
        int y = 96 + (int)i * 44;
        size_t rom_index = offset + i;
        bool selected = cursor_visible && rom_index == cursor;
        char size_text[12];
        format_rom_size(s_roms[rom_index].size, size_text, sizeof(size_text));
        fill_rect(80, y, s_lcd_width - 160, 34, selected ? RGB565(64, 118, 148) : RGB565(28, 68 + i * 10, 82));
        draw_border(80, y, s_lcd_width - 160, 34, selected ? RGB565(255, 222, 96) : RGB565(190, 210, 210));
        if (selected) {
            draw_border(78, y - 2, s_lcd_width - 156, 38, RGB565(255, 222, 96));
        }
        draw_text(98, y + 8, path_basename(s_roms[rom_index].path), RGB565(242, 248, 236), 2, s_lcd_width - 286);
        fill_rect(s_lcd_width - 174, y + 4, 84, 26, RGB565(22, 42, 50));
        draw_text(s_lcd_width - 164, y + 10, size_text, RGB565(238, 230, 168), 2, 72);
    }

    if (count > ROM_VISIBLE_MAX) {
        draw_page_button(686, 96, 58, 58, true, true);
        draw_page_button(686, 390, 58, 58, false, true);
        char page[24];
        snprintf(page, sizeof(page), "%u/%u",
                 (unsigned)(offset / ROM_VISIBLE_MAX + 1),
                 (unsigned)((count + ROM_VISIBLE_MAX - 1) / ROM_VISIBLE_MAX));
        draw_text(586, 42, page, RGB565(230, 236, 220), 2, 120);
    }

    if (count == 0) {
        fill_rect(120, 180, s_lcd_width - 240, 60, RGB565(96, 32, 32));
        if (!scanning && atomic_load(&s_rom_scan_done) && !atomic_load(&s_rom_scan_success)) {
            draw_text(148, 194, "SCAN FAILED", RGB565(255, 235, 220), FONT_SCALE, s_lcd_width - 296);
            draw_text(148, 216, "TAP OR PRESS A TO RETRY", RGB565(255, 235, 220), 2, s_lcd_width - 296);
        } else {
            draw_text(148, 202, scanning ? "SCANNING ROMS..." : "ROM NOT FOUND",
                      RGB565(255, 235, 220), FONT_SCALE, s_lcd_width - 296);
        }
    } else if (scanning) {
        draw_text(s_lcd_width - 80, 42, "SCAN", RGB565(230, 236, 220), 2, 60);
    }
    flush_lcd_fb();
    ui_unlock();
}

static void draw_rom_menu_if_visible(bool scanning)
{
    draw_rom_menu(scanning);
}

static void draw_status_screen(const char *title, const char *line1, const char *line2)
{
    ui_lock();
    clear_screen(RGB565(12, 18, 24));
    fill_rect(40, 26, s_lcd_width - 80, 48, RGB565(32, 44, 54));
    draw_border(40, 26, s_lcd_width - 80, 48, RGB565(180, 198, 204));
    draw_text(58, 40, title, RGB565(235, 240, 230), FONT_SCALE, s_lcd_width - 116);
    if (line1 && line1[0]) {
        draw_text(82, 170, line1, RGB565(242, 248, 236), 2, s_lcd_width - 164);
    }
    if (line2 && line2[0]) {
        draw_text(82, 216, line2, RGB565(238, 230, 168), 2, s_lcd_width - 164);
    }
    flush_lcd_fb();
    ui_unlock();
}

static void draw_zip_progress(const char *name, uint32_t done, uint32_t total)
{
    char line1[128];
    char line2[64];
    unsigned pct = total ? (unsigned)(((uint64_t)done * 100) / total) : 0;
    char done_text[12];
    char total_text[12];

    format_rom_size(done, done_text, sizeof(done_text));
    format_rom_size(total, total_text, sizeof(total_text));
    snprintf(line1, sizeof(line1), "%s", path_basename(name));
    snprintf(line2, sizeof(line2), "%u%%  %s/%s", pct, done_text, total_text);
    draw_status_screen("UNZIP ROM", line1, line2);
}

static bool state_slot_exists(uint8_t slot)
{
    char path[STATE_PATH_MAX];
    make_state_slot_path(slot, path, sizeof(path));
    FILE *file = fopen(path, "rb");
    if (!file) {
        return false;
    }
    fclose(file);
    return true;
}

static void draw_state_slot_panel(void)
{
    uint8_t slot = atomic_load(&s_state_slot);
    char text[48];
    snprintf(text, sizeof(text), "S%u %s", (unsigned)(slot + 1),
             state_slot_exists(slot) ? "USED" : "EMPTY");

    draw_text(208, 182, "STATE", RGB565(176, 196, 198), 2, 120);
    fill_rect(208, 202, 118, 36, RGB565(18, 28, 34));
    draw_border(208, 202, 118, 36, RGB565(176, 196, 198));
    draw_text(218, 212, text, RGB565(238, 230, 168), 2, 100);
}

static void draw_game_menu(void)
{
    ui_lock();
    if (atomic_load(&s_ui_mode) != UI_MODE_GAME_MENU) {
        ui_unlock();
        return;
    }
    fill_rect(GAME_MENU_X, GAME_MENU_Y, GAME_MENU_W, GAME_MENU_H, RGB565(14, 20, 26));
    draw_border(GAME_MENU_X, GAME_MENU_Y, GAME_MENU_W, GAME_MENU_H, RGB565(190, 206, 210));
    const char *title = "GAME MENU";
    int title_w = (int)strlen(title) * FONT_W * FONT_SCALE +
                  ((int)strlen(title) - 1) * FONT_SCALE;
    draw_text(GAME_MENU_X + (GAME_MENU_W - title_w) / 2, GAME_MENU_Y + 10,
              title, RGB565(238, 244, 232), FONT_SCALE, 252);

    for (size_t i = 0; i < MENU_BUTTON_COUNT; ++i) {
        draw_menu_button(&s_menu_buttons[i]);
    }

    draw_state_slot_panel();
    draw_text(208, 258, "OPTIONS", RGB565(176, 196, 198), 2, 140);
    flush_lcd_rect(GAME_MENU_X, GAME_MENU_Y, GAME_MENU_W, GAME_MENU_H);
    ui_unlock();
}

// Shows the gamepad cursor on a button; draws only the two buttons that change.
static void set_game_menu_cursor(size_t cursor)
{
    ui_lock();
    size_t old = atomic_load(&s_menu_cursor);
    atomic_store(&s_menu_cursor, cursor);
    atomic_store(&s_menu_cursor_visible, true);
    if (atomic_load(&s_ui_mode) == UI_MODE_GAME_MENU) {
        const menu_button_t *buttons[] = { &s_menu_buttons[old], &s_menu_buttons[cursor] };
        for (size_t i = old == cursor ? 1 : 0; i < 2; ++i) {
            draw_menu_button(buttons[i]);
            flush_lcd_rect(buttons[i]->x, buttons[i]->y, buttons[i]->w, buttons[i]->h);
        }
    }
    ui_unlock();
}

static void draw_gba_frame(void)
{
    if (!s_lcd_fb || !s_render_framebuffer) {
        return;
    }
    if (atomic_load(&s_ui_mode) == UI_MODE_GAME_MENU) {
        return;
    }

    ui_lock();
    int scale = atomic_load(&s_game_scale);
    if (scale < MIN_GBA_SCALE || scale > MAX_GBA_SCALE) {
        scale = DEFAULT_GBA_SCALE;
    }
    const int out_w = (scale == MAX_GBA_SCALE) ? s_lcd_width : GBA_WIDTH * scale;
    const int out_h = (scale == MAX_GBA_SCALE) ? s_lcd_height : GBA_HEIGHT * scale;
    const int dst_x = (s_lcd_width - out_w) / 2;
    const int dst_y = (s_lcd_height - out_h) / 2;
    s_game_rect = (rect_t) { dst_x, dst_y, out_w, out_h };

    if (scale == 1) {
        for (int y = 0; y < GBA_HEIGHT; ++y) {
            const uint16_t *src = (const uint16_t *)&s_render_framebuffer[y * GBA_WIDTH];
            uint16_t *dst = s_lcd_fb + (dst_y + y) * s_lcd_width + dst_x;
            memcpy(dst, src, GBA_WIDTH * sizeof(uint16_t));
        }
        flush_lcd_rect(s_game_rect.x, s_game_rect.y, s_game_rect.w, s_game_rect.h);
        ui_unlock();
        return;
    }

    if (USE_PPA_GAME_SCALE && atomic_load(&s_scale_linear) && s_ppa_srm &&
            (out_w % GBA_WIDTH) == 0 && (out_h % GBA_HEIGHT) == 0) {
        // PPA driver does its own input C2M and output M2C cache sync, so the
        // explicit flushes here would just walk thousands of cache lines for
        // no benefit. CPU does not read the LCD framebuffer game area, so no
        // post-PPA flush is needed either.
        ppa_srm_oper_config_t ppa_cfg = {
            .in = {
                .buffer = s_render_framebuffer,
                .pic_w = GBA_WIDTH,
                .pic_h = GBA_HEIGHT,
                .block_w = GBA_WIDTH,
                .block_h = GBA_HEIGHT,
                .block_offset_x = 0,
                .block_offset_y = 0,
                .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
            },
            .out = {
                .buffer = s_lcd_fb,
                .buffer_size = (uint32_t)((size_t)s_lcd_width * s_lcd_height * sizeof(uint16_t)),
                .pic_w = s_lcd_width,
                .pic_h = s_lcd_height,
                .block_offset_x = dst_x,
                .block_offset_y = dst_y,
                .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
            },
            .rotation_angle = PPA_SRM_ROTATION_ANGLE_0,
            .scale_x = (float)out_w / (float)GBA_WIDTH,
            .scale_y = (float)out_h / (float)GBA_HEIGHT,
            .mode = s_ppa_done_sem ? PPA_TRANS_MODE_NON_BLOCKING : PPA_TRANS_MODE_BLOCKING,
        };
        esp_err_t ppa_ret = ppa_do_scale_rotate_mirror(s_ppa_srm, &ppa_cfg);
        if (ppa_ret == ESP_OK) {
            if (ppa_cfg.mode == PPA_TRANS_MODE_NON_BLOCKING) {
                if (xSemaphoreTake(s_ppa_done_sem, pdMS_TO_TICKS(200)) == pdTRUE) {
                    ui_unlock();
                    return;
                }
                ESP_LOGW(TAG, "PPA SRM timeout, disabling PPA and using CPU scaler");
                s_ppa_srm = NULL;
            } else {
                ui_unlock();
                return;
            }
        }
    }

    if (out_w == 800 && out_h == 480) {
        for (int y = 0; y < GBA_HEIGHT; ++y) {
            const uint16_t *src = (const uint16_t *)&s_render_framebuffer[y * GBA_WIDTH];
            uint32_t *dst0 = (uint32_t *)(s_lcd_fb + (y * 3 + 0) * 800);
            uint32_t *dst1 = (uint32_t *)(s_lcd_fb + (y * 3 + 1) * 800);
            uint32_t *dst2 = (uint32_t *)(s_lcd_fb + (y * 3 + 2) * 800);

            for (int gx = 0; gx < GBA_WIDTH / 3; ++gx) {
                uint32_t p0 = src[gx * 3 + 0];
                uint32_t p1 = src[gx * 3 + 1];
                uint32_t p2 = src[gx * 3 + 2];
                uint32_t w0 = p0 | (p0 << 16);
                uint32_t w1 = p0 | (p1 << 16);
                uint32_t w2 = p1 | (p1 << 16);
                uint32_t w3 = p1 | (p2 << 16);
                uint32_t w4 = p2 | (p2 << 16);
                int dx = gx * 5;
                dst0[dx + 0] = w0; dst0[dx + 1] = w1; dst0[dx + 2] = w2; dst0[dx + 3] = w3; dst0[dx + 4] = w4;
                dst1[dx + 0] = w0; dst1[dx + 1] = w1; dst1[dx + 2] = w2; dst1[dx + 3] = w3; dst1[dx + 4] = w4;
                dst2[dx + 0] = w0; dst2[dx + 1] = w1; dst2[dx + 2] = w2; dst2[dx + 3] = w3; dst2[dx + 4] = w4;
            }
        }
    } else if (scale == 2 && (dst_x & 1) == 0) {
        for (int y = 0; y < GBA_HEIGHT; ++y) {
            const uint16_t *src = (const uint16_t *)&s_render_framebuffer[y * GBA_WIDTH];
            uint32_t *dst0 = (uint32_t *)(s_lcd_fb + (dst_y + y * 2) * s_lcd_width + dst_x);
            uint32_t *dst1 = (uint32_t *)(s_lcd_fb + (dst_y + y * 2 + 1) * s_lcd_width + dst_x);

            for (int x = 0; x < GBA_WIDTH; ++x) {
                uint32_t pair = (uint32_t)src[x] | ((uint32_t)src[x] << 16);
                dst0[x] = pair;
                dst1[x] = pair;
            }
        }
    } else {
        for (int y = 0; y < out_h; ++y) {
            int sy = (y * GBA_HEIGHT) / out_h;
            const uint16_t *src = (const uint16_t *)&s_render_framebuffer[sy * GBA_WIDTH];
            uint16_t *dst = s_lcd_fb + (dst_y + y) * s_lcd_width + dst_x;
            for (int x = 0; x < out_w; ++x) {
                dst[x] = src[(x * GBA_WIDTH) / out_w];
            }
        }
    }
    flush_lcd_rect(s_game_rect.x, s_game_rect.y, s_game_rect.w, s_game_rect.h);
    ui_unlock();
}

static void redraw_game_screen(void)
{
    ui_lock();
    clear_screen(RGB565(8, 12, 16));
    flush_lcd_fb();
    ui_unlock();
    if (s_render_task_handle) {
        xTaskNotifyGive(s_render_task_handle);
    } else {
        draw_gba_frame();
    }
    if (atomic_load(&s_game_scale) < MAX_GBA_SCALE) {
        draw_buttons();
    }
}

// MAX speed: waits until the newest picture is drawn and the display is done with
// the one before, and hands it over.
static void show_finished_frame(void)
{
    GBACoreWaitForDrawing(s_thread_frames_core);
    if (xSemaphoreTake(s_frame_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
        xSemaphoreGive(s_frame_lock);
        request_render_frame();
    }
}

static void request_render_frame(void)
{
    if (!s_render_task_handle || !s_active_framebuffer || !s_framebuffers[0] || !s_framebuffers[1]) {
        return;
    }
    if (s_thread_frames_core) {
        // Only while the render task is idle: the frame handed out stays
        // untouched until the next GBACoreLatestFrame() call.
        if (xSemaphoreTake(s_frame_lock, 0) == pdTRUE) {
            const void *latest = GBACoreLatestFrame(s_thread_frames_core);
            if (latest) {
                s_render_framebuffer = (mColor *)latest;
            }
            xSemaphoreGive(s_frame_lock);
            if (latest) {
                xTaskNotifyGive(s_render_task_handle);
            }
        }
        return;
    }
    if (xSemaphoreTake(s_frame_lock, 0) == pdTRUE) {
        s_render_framebuffer = s_active_framebuffer;
        s_active_framebuffer = (s_active_framebuffer == s_framebuffers[0]) ? s_framebuffers[1] : s_framebuffers[0];
        xSemaphoreGive(s_frame_lock);
        xTaskNotifyGive(s_render_task_handle);
    }
}

static void init_ppa_srm(void)
{
    if (s_ppa_srm) {
        return;
    }
    ppa_client_config_t ppa_cfg = {
        .oper_type = PPA_OPERATION_SRM,
        .max_pending_trans_num = 1,
    };
    esp_err_t ppa_ret = ppa_register_client(&ppa_cfg, &s_ppa_srm);
    if (ppa_ret != ESP_OK) {
        ESP_LOGW(TAG, "PPA SRM unavailable, CPU scaler will be used: %s", esp_err_to_name(ppa_ret));
        s_ppa_srm = NULL;
    } else {
        ppa_event_callbacks_t cbs = { .on_trans_done = ppa_trans_done_cb };
        esp_err_t cb_ret = ppa_client_register_event_callbacks(s_ppa_srm, &cbs);
        if (cb_ret != ESP_OK) {
            ESP_LOGW(TAG, "PPA callback register failed: %s", esp_err_to_name(cb_ret));
        }
    }
}

static void render_task(void *arg)
{
    (void)arg;

    init_ppa_srm();

    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (xSemaphoreTake(s_frame_lock, portMAX_DELAY) == pdTRUE) {
            draw_gba_frame();
            xSemaphoreGive(s_frame_lock);
        }
    }
}

static void draw_fps(float fps)
{
    if (!atomic_load(&s_show_fps) || atomic_load(&s_ui_mode) == UI_MODE_GAME_MENU) {
        return;
    }

    ui_lock();
    char text[16];
    snprintf(text, sizeof(text), "FPS:%2.1f", (double)fps);
    fill_rect(650, 72, 132, 30, RGB565(8, 12, 16));
    draw_text(656, 78, text, RGB565(240, 248, 210), 2, 120);
    flush_lcd_rect(650, 72, 132, 30);
    ui_unlock();
}

static void update_status(const char *text)
{
    ESP_LOGI(TAG, "%s", text);
    draw_status_screen("STATUS", text, "");
}

static void update_status_detail(const char *title, const char *line1, const char *line2)
{
    ESP_LOGI(TAG, "%s: %s %s", title, line1 ? line1 : "", line2 ? line2 : "");
    draw_status_screen(title, line1, line2);
}

static void make_state_path(const char *rom_path, char *out, size_t out_size)
{
    const char *name = path_basename(rom_path);
    int written = snprintf(out, out_size, ROM_DIR "/%s.ss", name);
    if (written < 0 || (size_t)written >= out_size) {
        strlcpy(out, ROM_DIR "/state.ss", out_size);
    }
}

static void make_save_path(const char *rom_path, char *out, size_t out_size)
{
    const char *name = path_basename(rom_path);
    int written = snprintf(out, out_size, ROM_DIR "/%s.sav", name);
    if (written < 0 || (size_t)written >= out_size) {
        strlcpy(out, ROM_DIR "/save.sav", out_size);
    }
}

// RTC source: provides a monotonic wall-clock to mGBA. Games like Pokemon
// Emerald (cart RTC) read this to advance berry growth, tides, etc. We use
// the system clock if it's been set (NTP / save state), otherwise a fixed
// epoch (2025-01-01) plus board uptime so time still advances monotonically.
static time_t rtc_unix_time(struct mRTCSource *rtc)
{
    (void)rtc;
    time_t t = time(NULL);
    if (t < 1577836800) { // pre-2020 => system clock not set
        t = (time_t)1735689600 + (time_t)(esp_timer_get_time() / 1000000);
    }
    return t;
}

static void rtc_sample(struct mRTCSource *rtc)
{
    (void)rtc;
}

static struct mRTCSource s_rtc_source = {
    .sample = rtc_sample,
    .unixTime = rtc_unix_time,
    .serialize = NULL,
    .deserialize = NULL,
};

static void make_state_slot_path(uint8_t slot, char *out, size_t out_size)
{
    int written = snprintf(out, out_size, "%s%u", s_state_path, (unsigned)slot);
    if (written < 0 || (size_t)written >= out_size) {
        strlcpy(out, ROM_DIR "/state.ss0", out_size);
    }
}

static bool save_state_file(struct mCore *core, const char *path)
{
    size_t state_size = core->stateSize(core);
    void *state = heap_caps_malloc(state_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!state) {
        state = malloc(state_size);
    }
    if (!state) {
        ESP_LOGE(TAG, "Failed to allocate state buffer: %u", (unsigned)state_size);
        return false;
    }

    bool ok = core->saveState(core, state);
    if (ok) {
        FILE *file = fopen(path, "wb");
        if (!file) {
            ESP_LOGE(TAG, "Failed to open state for write: %s", path);
            ok = false;
        } else {
            ok = fwrite(state, 1, state_size, file) == state_size;
            fclose(file);
        }
    }

    free(state);
    ESP_LOGI(TAG, "%s state: %s", ok ? "Saved" : "Failed to save", path);
    return ok;
}

static bool load_state_file(struct mCore *core, const char *path)
{
    FILE *file = fopen(path, "rb");
    if (!file) {
        ESP_LOGE(TAG, "Failed to open state for read: %s", path);
        return false;
    }

    size_t state_size = core->stateSize(core);
    void *state = heap_caps_malloc(state_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!state) {
        state = malloc(state_size);
    }
    if (!state) {
        fclose(file);
        ESP_LOGE(TAG, "Failed to allocate state buffer: %u", (unsigned)state_size);
        return false;
    }

    bool ok = fread(state, 1, state_size, file) == state_size;
    fclose(file);
    if (ok) {
        ok = core->loadState(core, state);
    }

    free(state);
    ESP_LOGI(TAG, "%s state: %s", ok ? "Loaded" : "Failed to load", path);
    return ok;
}

static bool delete_state_file(const char *path)
{
    bool ok = remove(path) == 0;
    ESP_LOGI(TAG, "%s state: %s", ok ? "Deleted" : "Failed to delete", path);
    return ok;
}

static void clear_audio_queue(void)
{
    if (!s_audio_ringbuf) {
        return;
    }

    size_t bytes = 0;
    void *item = NULL;
    while ((item = xRingbufferReceive(s_audio_ringbuf, &bytes, 0)) != NULL) {
        vRingbufferReturnItem(s_audio_ringbuf, item);
    }
}

static void wake_audio_task(void)
{
    if (s_audio_ringbuf && xRingbufferGetCurFreeSize(s_audio_ringbuf) >= sizeof(s_audio_silence_chunk)) {
        xRingbufferSend(s_audio_ringbuf, s_audio_silence_chunk, sizeof(s_audio_silence_chunk), 0);
    }
}

static int mgba_volume_from_percent(uint8_t volume)
{
    return (int)volume * 0x100 / 100;
}

static esp_err_t audio_codec_set_enabled(bool enabled)
{
    if (!s_audio_codec) {
        return ESP_ERR_INVALID_STATE;
    }

    atomic_store(&s_audio_codec_wanted, enabled);
    if (!enabled) {
        clear_audio_queue();
    }
    wake_audio_task();
    return ESP_OK;
}

static void audio_codec_set_paused(bool paused)
{
    bool old = atomic_exchange(&s_audio_paused, paused);
    if (old == paused) {
        return;
    }
    if (paused) {
        clear_audio_queue();
    }
    wake_audio_task();
}

static void apply_audio_volume(struct mCore *core)
{
    uint8_t volume = atomic_load(&s_audio_volume);
    if (core) {
        core->opts.volume = (atomic_load(&s_audio_enabled) && !atomic_load(&s_audio_paused)) ?
                mgba_volume_from_percent(volume) : 0;
        core->reloadConfigOption(core, NULL, NULL);
    }
}

static void apply_runtime_options(struct mCore *core)
{
    if (!core) {
        return;
    }

    core->opts.frameskip = atomic_load(&s_frameskip);
    core->opts.skipBios = atomic_load(&s_skip_bios);
    core->opts.audioSync = atomic_load(&s_audio_sync);
    core->opts.videoSync = atomic_load(&s_video_sync);
    core->reloadConfigOption(core, NULL, NULL);
}

static void apply_effective_frameskip(struct mCore *core, uint8_t frameskip)
{
    if (!core || core->opts.frameskip == frameskip) {
        return;
    }

    core->opts.frameskip = frameskip;
    core->reloadConfigOption(core, NULL, NULL);
}

static bool parse_bool_setting(const char *value, bool *out)
{
    if (!value || !out) {
        return false;
    }
    if (strcmp(value, "1") == 0 || strcasecmp(value, "true") == 0 || strcasecmp(value, "on") == 0) {
        *out = true;
        return true;
    }
    if (strcmp(value, "0") == 0 || strcasecmp(value, "false") == 0 || strcasecmp(value, "off") == 0) {
        *out = false;
        return true;
    }
    return false;
}

static void load_settings_from_sd(void)
{
    FILE *file = fopen(SETTINGS_PATH, "r");
    if (!file) {
        ESP_LOGI(TAG, "Settings file not found, using defaults: " SETTINGS_PATH);
        return;
    }

    char line[ROM_PATH_MAX + 32];
    while (fgets(line, sizeof(line), file)) {
        char *key = line;
        while (*key == ' ' || *key == '\t') {
            ++key;
        }
        if (*key == '#' || *key == '\n' || *key == '\0') {
            continue;
        }

        char *eq = strchr(key, '=');
        if (!eq) {
            continue;
        }
        *eq++ = '\0';
        char *value = eq;
        char *end = value + strlen(value);
        while (end > value && (end[-1] == '\n' || end[-1] == '\r' || end[-1] == ' ' || end[-1] == '\t')) {
            *--end = '\0';
        }
        end = key + strlen(key);
        while (end > key && (end[-1] == ' ' || end[-1] == '\t')) {
            *--end = '\0';
        }

        if (strcmp(key, "audio_enabled") == 0) {
            bool enabled;
            if (parse_bool_setting(value, &enabled)) {
                atomic_store(&s_audio_enabled, enabled);
            }
        } else if (strcmp(key, "fast_forward") == 0) {
            bool fast;
            if (parse_bool_setting(value, &fast)) {
                atomic_store(&s_fast_forward, fast);
            }
        } else if (strcmp(key, "audio_volume") == 0) {
            unsigned volume = (unsigned)strtoul(value, NULL, 10);
            if (volume <= 100) {
                atomic_store(&s_audio_volume, (uint8_t)volume);
            }
        } else if (strcmp(key, "frameskip") == 0) {
            unsigned frameskip = (unsigned)strtoul(value, NULL, 10);
            if (frameskip <= MAX_FRAMESKIP) {
                atomic_store(&s_frameskip, (uint8_t)frameskip);
            }
        } else if (strcmp(key, "skip_bios") == 0) {
            bool skip;
            if (parse_bool_setting(value, &skip)) {
                atomic_store(&s_skip_bios, skip);
            }
        } else if (strcmp(key, "audio_sync") == 0) {
            bool sync;
            if (parse_bool_setting(value, &sync)) {
                atomic_store(&s_audio_sync, sync);
            }
        } else if (strcmp(key, "video_sync") == 0) {
            bool sync;
            if (parse_bool_setting(value, &sync)) {
                atomic_store(&s_video_sync, sync);
            }
        } else if (strcmp(key, "show_fps") == 0) {
            bool show;
            if (parse_bool_setting(value, &show)) {
                atomic_store(&s_show_fps, show);
            }
        } else if (strcmp(key, "bluetooth") == 0) {
            bool bluetooth;
            if (parse_bool_setting(value, &bluetooth)) {
                atomic_store(&s_bluetooth, bluetooth);
            }
        } else if (strcmp(key, "scale_linear") == 0) {
            bool linear;
            if (parse_bool_setting(value, &linear)) {
                atomic_store(&s_scale_linear, linear);
            }
        } else if (strcmp(key, "game_scale") == 0) {
            unsigned scale = (unsigned)strtoul(value, NULL, 10);
            if (scale >= MIN_GBA_SCALE && scale <= MAX_GBA_SCALE) {
                atomic_store(&s_game_scale, (uint8_t)scale);
            }
        } else if (strcmp(key, "last_rom") == 0) {
            strlcpy(s_last_rom_path, value, sizeof(s_last_rom_path));
        }
    }

    fclose(file);
    ESP_LOGI(TAG, "Settings loaded from " SETTINGS_PATH);
}

static void save_settings_to_sd(void)
{
    FILE *file = fopen(SETTINGS_PATH, "w");
    if (!file) {
        ESP_LOGW(TAG, "Failed to save settings: " SETTINGS_PATH);
        return;
    }

    fprintf(file, "audio_enabled=%u\n", atomic_load(&s_audio_enabled) ? 1U : 0U);
    fprintf(file, "fast_forward=%u\n", atomic_load(&s_fast_forward) ? 1U : 0U);
    fprintf(file, "audio_volume=%u\n", (unsigned)atomic_load(&s_audio_volume));
    fprintf(file, "frameskip=%u\n", (unsigned)atomic_load(&s_frameskip));
    fprintf(file, "skip_bios=%u\n", atomic_load(&s_skip_bios) ? 1U : 0U);
    fprintf(file, "audio_sync=%u\n", atomic_load(&s_audio_sync) ? 1U : 0U);
    fprintf(file, "video_sync=%u\n", atomic_load(&s_video_sync) ? 1U : 0U);
    fprintf(file, "show_fps=%u\n", atomic_load(&s_show_fps) ? 1U : 0U);
    fprintf(file, "bluetooth=%u\n", atomic_load(&s_bluetooth) ? 1U : 0U);
    fprintf(file, "scale_linear=%u\n", atomic_load(&s_scale_linear) ? 1U : 0U);
    fprintf(file, "game_scale=%u\n", (unsigned)atomic_load(&s_game_scale));
    if (s_last_rom_path[0]) {
        fprintf(file, "last_rom=%s\n", s_last_rom_path);
    }
    fclose(file);
}

static void audio_rate_changed(struct mAVStream *stream, unsigned rate)
{
    (void)stream;

    if (!rate) {
        rate = AUDIO_CORE_SAMPLE_RATE;
    }

    uint32_t old_rate = atomic_exchange(&s_audio_source_rate, rate);
    if (old_rate != rate) {
        ESP_LOGI(TAG, "Audio source rate changed: %u -> %u Hz", (unsigned)old_rate, rate);
        clear_audio_queue();
    }
}

static void audio_post_buffer(struct mAVStream *stream, struct mAudioBuffer *buffer)
{
    (void)stream;

    if (!atomic_load(&s_audio_enabled) || !s_audio_ringbuf || !buffer) {
        return;
    }

    int16_t samples[AUDIO_CHUNK_SAMPLES * 2];
    const size_t chunk_bytes = AUDIO_CHUNK_SAMPLES * 2 * sizeof(int16_t);
    for (size_t chunk = 0;
         chunk < AUDIO_MAX_POST_CHUNKS && mAudioBufferAvailable(buffer) >= AUDIO_CHUNK_SAMPLES;
         ++chunk) {
        size_t read = mAudioBufferRead(buffer, samples, AUDIO_CHUNK_SAMPLES);
        if (read == 0) {
            break;
        }

        size_t bytes = read * 2 * sizeof(int16_t);
        if (xRingbufferGetCurFreeSize(s_audio_ringbuf) < chunk_bytes ||
                xRingbufferSend(s_audio_ringbuf, samples, bytes, 0) != pdTRUE) {
            atomic_fetch_add(&s_audio_drop_count, 1);
            continue;
        }
        atomic_fetch_add(&s_audio_post_count, 1);
    }
}

static uint32_t gcd_u32(uint32_t a, uint32_t b)
{
    while (b) {
        uint32_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

static void audio_resampler_reset(uint32_t source_rate)
{
    if (!source_rate) {
        source_rate = AUDIO_CORE_SAMPLE_RATE;
    }
    uint32_t in_rate = source_rate;
    uint32_t out_rate = AUDIO_CODEC_SAMPLE_RATE;
    uint32_t g = gcd_u32(in_rate, out_rate);
    in_rate /= g;
    out_rate /= g;
    // |sum| <= 32768 * in_rate must fit in int32_t; only odd rates need this
    // (it costs a tiny pitch error), the GBA's 32768 << n rates never do.
    while (in_rate > 0xFFFF || out_rate > 0xFFFF) {
        in_rate = (in_rate + 1) >> 1;
        out_rate = (out_rate + 1) >> 1;
    }
    s_audio_resampler = (audio_box_resampler_t) {
        .in_rate = in_rate ? in_rate : 1,
        .out_rate = out_rate ? out_rate : 1,
    };
    s_audio_pending_frames = 0;
}

static inline void audio_flush_write_buf(void)
{
    int ret = esp_codec_dev_write(s_audio_codec, s_audio_write_buf, sizeof(s_audio_write_buf));
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGW(TAG, "Audio write failed: %d", ret);
    } else {
        atomic_fetch_add(&s_audio_write_count, 1);
    }
    s_audio_pending_frames = 0;
}

static void audio_resample_and_write(const int16_t *input, size_t frames)
{
    audio_box_resampler_t *rs = &s_audio_resampler;
    const uint32_t in_rate = rs->in_rate;
    const int32_t div = (int32_t)in_rate;
    uint32_t fill = rs->fill;
    int32_t sum_l = rs->sum_l;
    int32_t sum_r = rs->sum_r;
    size_t pending = s_audio_pending_frames;

    for (size_t i = 0; i < frames; ++i) {
        const int32_t l = input[i * 2];
        const int32_t r = input[i * 2 + 1];
        uint32_t left = rs->out_rate;
        while (left >= in_rate - fill) {
            const int32_t part = (int32_t)(in_rate - fill);
            s_audio_write_buf[pending * 2] = (int16_t)((sum_l + l * part) / div);
            s_audio_write_buf[pending * 2 + 1] = (int16_t)((sum_r + r * part) / div);
            left -= (uint32_t)part;
            fill = 0;
            sum_l = 0;
            sum_r = 0;
            if (++pending == AUDIO_CODEC_WRITE_SAMPLES) {
                s_audio_pending_frames = pending;
                audio_flush_write_buf();
                pending = 0;
            }
        }
        sum_l += l * (int32_t)left;
        sum_r += r * (int32_t)left;
        fill += left;
    }

    rs->fill = fill;
    rs->sum_l = sum_l;
    rs->sum_r = sum_r;
    s_audio_pending_frames = pending;
}

static bool audio_output_requested(void)
{
    return atomic_load(&s_audio_codec_wanted) &&
           atomic_load(&s_audio_enabled) &&
           !atomic_load(&s_audio_paused);
}

static bool audio_task_open_codec(void)
{
    if (!s_audio_codec) {
        return false;
    }
    if (s_audio_codec_opened) {
        uint8_t volume = atomic_load(&s_audio_volume);
        if (volume != s_audio_codec_volume_applied) {
            esp_codec_dev_set_out_vol(s_audio_codec, volume);
            s_audio_codec_volume_applied = volume;
        }
        if (!s_audio_pa_enabled) {
            gpio_set_level(AUDIO_PA_GPIO, 1);
            s_audio_pa_enabled = true;
        }
        return true;
    }

    esp_codec_dev_sample_info_t sample_info = {
        .bits_per_sample = 16,
        .channel = 2,
        .channel_mask = 0,
        .sample_rate = AUDIO_CODEC_SAMPLE_RATE,
        .mclk_multiple = 256,
    };
    int ret = esp_codec_dev_open(s_audio_codec, &sample_info);
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "open audio_dac failed: %d", ret);
        return false;
    }
    s_audio_codec_opened = true;
    s_audio_codec_volume_applied = atomic_load(&s_audio_volume);
    esp_codec_dev_set_out_vol(s_audio_codec, s_audio_codec_volume_applied);
    esp_codec_dev_set_out_mute(s_audio_codec, false);
    gpio_set_level(AUDIO_PA_GPIO, 1);
    s_audio_pa_enabled = true;
    return true;
}

static void audio_task_close_codec(void)
{
    if (s_audio_codec && s_audio_codec_opened) {
        memset(s_audio_write_buf, 0, sizeof(s_audio_write_buf));
        for (int i = 0; i < 2; ++i) {
            esp_codec_dev_write(s_audio_codec, s_audio_write_buf, sizeof(s_audio_write_buf));
        }
        esp_codec_dev_set_out_mute(s_audio_codec, true);
    }
    if (s_audio_pa_enabled) {
        gpio_set_level(AUDIO_PA_GPIO, 0);
        s_audio_pa_enabled = false;
    }
}

static void audio_task(void *arg)
{
    (void)arg;
    uint32_t current_rate = atomic_load(&s_audio_source_rate);
    audio_resampler_reset(current_rate);

    while (true) {
        size_t bytes = 0;
        void *item = xRingbufferReceive(s_audio_ringbuf, &bytes, portMAX_DELAY);
        if (!item) {
            continue;
        }

        uint32_t source_rate = atomic_load(&s_audio_source_rate);
        if (!source_rate) {
            source_rate = AUDIO_CORE_SAMPLE_RATE;
        }
        if (source_rate != current_rate) {
            current_rate = source_rate;
            audio_resampler_reset(current_rate);
        }

        if (!audio_output_requested()) {
            audio_task_close_codec();
            audio_resampler_reset(current_rate);
            vRingbufferReturnItem(s_audio_ringbuf, item);
            continue;
        }

        if (audio_task_open_codec()) {
            const int16_t *input = (const int16_t *)item;
            audio_resample_and_write(input, bytes / (2 * sizeof(int16_t)));
        } else {
            audio_resampler_reset(current_rate);
        }
        vRingbufferReturnItem(s_audio_ringbuf, item);
    }
}

static bool reserve_rom_list(size_t capacity)
{
    if (capacity > SIZE_MAX / sizeof(*s_roms)) {
        return false;
    }

    rom_entry_t *roms = heap_caps_realloc(s_roms, capacity * sizeof(*s_roms),
                                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!roms) {
        return false;
    }

    s_roms = roms;
    s_rom_capacity = capacity;
    return true;
}

static bool append_rom(const char *path, size_t size, int64_t modified, size_t *count_out)
{
    ui_lock();
    size_t count = atomic_load(&s_rom_count);
    if (count == s_rom_capacity) {
        size_t new_capacity = s_rom_capacity ? s_rom_capacity * 2 : 32;
        if (new_capacity < s_rom_capacity || !reserve_rom_list(new_capacity)) {
            ui_unlock();
            return false;
        }
    }

    strlcpy(s_roms[count].path, path, sizeof(s_roms[count].path));
    s_roms[count].size = size;
    s_roms[count].modified = modified;
    atomic_store(&s_rom_count, count + 1);
    *count_out = count + 1;
    ui_unlock();
    return true;
}

static int compare_rom_entries(const void *a, const void *b)
{
    const rom_entry_t *ra = (const rom_entry_t *)a;
    const rom_entry_t *rb = (const rom_entry_t *)b;
    int order = strcasecmp(path_basename(ra->path), path_basename(rb->path));
    return order ? order : strcmp(ra->path, rb->path);
}

// Alphabetical, case ignored; FAT returns directory entries in creation order.
static void sort_rom_list(void)
{
    ui_lock();
    size_t count = atomic_load(&s_rom_count);
    if (count > 1) {
        qsort(s_roms, count, sizeof(*s_roms), compare_rom_entries);
    }
    ui_unlock();
}

// Puts the gamepad cursor on the ROM played last and shows its page.
static void rom_menu_preselect_last(void)
{
    if (!s_last_rom_path[0]) {
        return;
    }
    size_t found = SIZE_MAX;
    ui_lock();
    size_t count = atomic_load(&s_rom_count);
    for (size_t i = 0; i < count; ++i) {
        if (strcmp(s_roms[i].path, s_last_rom_path) == 0) {
            found = i;
            break;
        }
    }
    ui_unlock();
    if (found != SIZE_MAX) {
        atomic_store(&s_rom_cursor, found);
        atomic_store(&s_rom_list_offset, (found / ROM_VISIBLE_MAX) * ROM_VISIBLE_MAX);
        atomic_store(&s_rom_cursor_visible, true);
    }
}

static void reset_rom_list(void)
{
    ui_lock();
    atomic_store(&s_rom_count, 0);
    ui_unlock();
}

static void draw_rom_scan_progress(size_t count, int64_t *last_redraw_us)
{
    int64_t now_us = esp_timer_get_time();
    if (count == 1 || ((count - 1) % ROM_VISIBLE_MAX) == 0 ||
            now_us - *last_redraw_us >= ROM_SCAN_REDRAW_INTERVAL_US) {
        atomic_store(&s_rom_menu_ready, true);
        draw_rom_menu_if_visible(true);
        *last_redraw_us = now_us;
    }
}

static uint64_t hash_rom_entry(const char *name, size_t size, int64_t modified)
{
    uint64_t hash = 1469598103934665603ULL;
    while (*name) {
        hash ^= (uint8_t)*name++;
        hash *= 1099511628211ULL;
    }
    uint64_t values[] = { (uint64_t)size };
    for (size_t value = 0; value < sizeof(values) / sizeof(values[0]); ++value) {
        for (unsigned shift = 0; shift < 64; shift += 8) {
            hash ^= (uint8_t)(values[value] >> shift);
            hash *= 1099511628211ULL;
        }
    }
    return hash;
}

static void add_rom_entry_fingerprint(rom_name_fingerprint_t *fingerprint, const char *name,
                                      size_t size, int64_t modified)
{
    uint64_t hash = hash_rom_entry(name, size, modified);
    ++fingerprint->count;
    fingerprint->names_xor ^= hash;
    fingerprint->names_sum += hash;
}

static bool rom_directory_fingerprint(rom_name_fingerprint_t *fingerprint)
{
    DIR *dir = opendir(ROM_DIR);
    if (!dir) {
        return false;
    }

    memset(fingerprint, 0, sizeof(*fingerprint));
    struct dirent *entry = NULL;
    while ((entry = readdir(dir))) {
        if (has_gba_ext(entry->d_name) || has_zip_ext(entry->d_name)) {
            char path[ROM_PATH_MAX];
            int written = snprintf(path, sizeof(path), ROM_DIR "/%s", entry->d_name);
            size_t size = 0;
            int64_t modified = 0;
            if (written <= 0 || (size_t)written >= sizeof(path) ||
                    !file_metadata(path, &size, &modified)) {
                continue;
            }
            if (fingerprint->count == UINT32_MAX) {
                closedir(dir);
                return false;
            }
            add_rom_entry_fingerprint(fingerprint, entry->d_name, size, modified);
        }
    }

    closedir(dir);
    return true;
}

static bool rom_list_fingerprint(rom_name_fingerprint_t *fingerprint)
{
    memset(fingerprint, 0, sizeof(*fingerprint));
    ui_lock();
    size_t count = atomic_load(&s_rom_count);
    if (count > UINT32_MAX) {
        ui_unlock();
        return false;
    }
    for (size_t i = 0; i < count; ++i) {
        add_rom_entry_fingerprint(fingerprint, path_basename(s_roms[i].path),
                                  s_roms[i].size, s_roms[i].modified);
    }
    ui_unlock();
    return true;
}

static bool load_rom_cache(bool *refresh_marker)
{
    *refresh_marker = false;
    int64_t directory_modified = 0;
    uint64_t directory_size = 0;
    if (!rom_directory_marker(&directory_modified, &directory_size)) {
        return false;
    }

    FILE *file = fopen(ROM_CACHE_PATH, "rb");
    if (!file) {
        return false;
    }

    bool valid = false;
    rom_cache_header_t header;
    if (fread(&header, sizeof(header), 1, file) != 1 ||
            header.magic != ROM_CACHE_MAGIC || header.version != ROM_CACHE_VERSION ||
            header.count > SIZE_MAX / sizeof(rom_cache_entry_t)) {
        goto done;
    }

    if (fseek(file, 0, SEEK_END) != 0) {
        goto done;
    }
    long file_size = ftell(file);
    if (file_size < 0 || fseek(file, (long)sizeof(header), SEEK_SET) != 0) {
        goto done;
    }
    uint64_t expected_size = sizeof(header) + (uint64_t)header.count * sizeof(rom_cache_entry_t);
    if ((uint64_t)file_size != expected_size) {
        goto done;
    }

    bool marker_changed = directory_modified <= 0 ||
                          header.directory_modified != directory_modified ||
                          header.directory_size != directory_size;

    reset_rom_list();
    for (uint32_t i = 0; i < header.count; ++i) {
        rom_cache_entry_t cached;
        if (fread(&cached, sizeof(cached), 1, file) != 1 ||
                !memchr(cached.path, '\0', sizeof(cached.path)) || cached.size > SIZE_MAX) {
            goto invalid;
        }

        size_t directory_length = strlen(ROM_DIR);
        if (strncmp(cached.path, ROM_DIR, directory_length) != 0 ||
                cached.path[directory_length] != '/' ||
                (!has_gba_ext(path_basename(cached.path)) && !has_zip_ext(path_basename(cached.path)))) {
            goto invalid;
        }

        size_t size = (size_t)cached.size;
        int64_t modified = cached.modified;

        size_t count = 0;
        if (!append_rom(cached.path, size, modified, &count)) {
            goto invalid;
        }
    }

    // FAT directory timestamps are not sufficient to detect entry changes reliably.
    // Compare current ROM names and sizes with the restored index before accepting it.
    rom_name_fingerprint_t directory_entries;
    rom_name_fingerprint_t cached_entries;
    if (!rom_directory_fingerprint(&directory_entries) ||
            !rom_list_fingerprint(&cached_entries) ||
            directory_entries.count != header.count || cached_entries.count != header.count ||
            directory_entries.names_xor != header.names_xor ||
            directory_entries.names_sum != header.names_sum ||
            cached_entries.names_xor != header.names_xor ||
            cached_entries.names_sum != header.names_sum) {
        goto invalid;
    }

    int64_t marker_after = 0;
    uint64_t size_after = 0;
    valid = rom_directory_marker(&marker_after, &size_after) && marker_after == directory_modified &&
            size_after == directory_size;
    if (valid) {
        *refresh_marker = marker_changed;
        ESP_LOGW(TAG, "Loaded %u ROM file(s) from the index", (unsigned)atomic_load(&s_rom_count));
        goto done;
    }

invalid:
    reset_rom_list();
done:
    fclose(file);
    if (!valid) {
        draw_rom_menu_if_visible(true);
    }
    return valid;
}

static void save_rom_cache(int64_t directory_modified, uint64_t directory_size)
{
    size_t count = atomic_load(&s_rom_count);
    if (count > UINT32_MAX) {
        return;
    }

    FILE *file = fopen(ROM_CACHE_TEMP_PATH, "wb");
    if (!file) {
        ESP_LOGW(TAG, "Could not create ROM cache file");
        return;
    }

    rom_cache_header_t header = {
        .magic = ROM_CACHE_MAGIC,
        .version = ROM_CACHE_VERSION,
        .count = (uint32_t)count,
        .directory_modified = directory_modified,
        .directory_size = directory_size,
    };
    rom_name_fingerprint_t names = {0};
    if (!rom_list_fingerprint(&names)) {
        fclose(file);
        remove(ROM_CACHE_TEMP_PATH);
        return;
    }
    header.names_xor = names.names_xor;
    header.names_sum = names.names_sum;
    bool ok = fwrite(&header, sizeof(header), 1, file) == 1;
    for (size_t i = 0; ok && i < count; ++i) {
        rom_cache_entry_t cached = {0};
        ui_lock();
        strlcpy(cached.path, s_roms[i].path, sizeof(cached.path));
        cached.size = s_roms[i].size;
        cached.modified = s_roms[i].modified;
        ui_unlock();
        ok = fwrite(&cached, sizeof(cached), 1, file) == 1;
    }

    if (fclose(file) != 0) {
        ok = false;
    }
    if (ok) {
        remove(ROM_CACHE_PATH);
        if (rename(ROM_CACHE_TEMP_PATH, ROM_CACHE_PATH) == 0) {
            ESP_LOGI(TAG, "Saved ROM cache with %u entry(ies)", (unsigned)count);
            return;
        }
    }

    remove(ROM_CACHE_TEMP_PATH);
}

static bool update_rom_cache_for_extracted_zip(const char *zip_path, const char *rom_path)
{
    size_t size = 0;
    int64_t modified = 0;
    if (!file_metadata(rom_path, &size, &modified)) {
        return false;
    }

    ui_lock();
    size_t count = atomic_load(&s_rom_count);
    size_t zip_index = SIZE_MAX;
    size_t rom_index = SIZE_MAX;
    for (size_t i = 0; i < count; ++i) {
        if (strcmp(s_roms[i].path, zip_path) == 0) {
            zip_index = i;
        } else if (strcmp(s_roms[i].path, rom_path) == 0) {
            rom_index = i;
        }
    }
    if (zip_index == SIZE_MAX) {
        ui_unlock();
        return false;
    }

    if (rom_index != SIZE_MAX) {
        for (size_t i = zip_index; i + 1 < count; ++i) {
            s_roms[i] = s_roms[i + 1];
        }
        --count;
        atomic_store(&s_rom_count, count);
        rom_index = SIZE_MAX;
        for (size_t i = 0; i < count; ++i) {
            if (strcmp(s_roms[i].path, rom_path) == 0) {
                rom_index = i;
                break;
            }
        }
        if (rom_index == SIZE_MAX) {
            ui_unlock();
            return false;
        }
    } else {
        strlcpy(s_roms[zip_index].path, rom_path, sizeof(s_roms[zip_index].path));
        rom_index = zip_index;
    }
    s_roms[rom_index].size = size;
    s_roms[rom_index].modified = modified;
    ui_unlock();
    // The ROM inside can be named differently from its ZIP.
    sort_rom_list();

    int64_t directory_modified = 0;
    uint64_t directory_size = 0;
    rom_name_fingerprint_t directory_names;
    rom_name_fingerprint_t list_names;
    if (!rom_directory_marker(&directory_modified, &directory_size) ||
            !rom_directory_fingerprint(&directory_names) ||
            !rom_list_fingerprint(&list_names) ||
            directory_names.count != list_names.count ||
            directory_names.names_xor != list_names.names_xor ||
            directory_names.names_sum != list_names.names_sum) {
        ESP_LOGW(TAG, "ROM cache update skipped after ZIP extraction; directory changed unexpectedly");
        return false;
    }

    save_rom_cache(directory_modified, directory_size);
    return true;
}

static bool scan_roms(void)
{
    int64_t directory_modified = 0;
    uint64_t directory_size = 0;
    bool have_directory_marker = rom_directory_marker(&directory_modified, &directory_size);
    DIR *dir = opendir(ROM_DIR);
    if (!dir) {
        ESP_LOGE(TAG, "Failed to open ROM directory: " ROM_DIR);
        return false;
    }

    int64_t last_redraw_us = 0;
    struct dirent *entry = NULL;
    bool complete = true;
    unsigned entries = 0;
    unsigned other = 0;
    unsigned skipped = 0;
    while ((entry = readdir(dir))) {
        ++entries;
        if (!has_gba_ext(entry->d_name) && !has_zip_ext(entry->d_name)) {
            ++other;
            continue;
        }

        char path[ROM_PATH_MAX];
        int written = snprintf(path, sizeof(path), ROM_DIR "/%s", entry->d_name);
        if (written <= 0 || (size_t)written >= sizeof(path)) {
            ESP_LOGW(TAG, "Skipping ROM, path too long: %s", entry->d_name);
            ++skipped;
        } else {
            size_t size = 0;
            int64_t modified = 0;
            if (!file_metadata(path, &size, &modified)) {
                ESP_LOGW(TAG, "Skipping ROM, cannot stat: %s", path);
                ++skipped;
                continue;
            }
            size_t count = 0;
            if (!append_rom(path, size, modified, &count)) {
                ESP_LOGE(TAG, "Insufficient PSRAM for ROM list beyond %u entries",
                         (unsigned)atomic_load(&s_rom_count));
                complete = false;
                break;
            }

            ESP_LOGI(TAG, "ROM[%u]: %s (%u bytes)", (unsigned)(count - 1), path, (unsigned)size);
            draw_rom_scan_progress(count, &last_redraw_us);
        }
    }

    closedir(dir);
    if (complete) {
        sort_rom_list();
    }
    ESP_LOGW(TAG, "ROM scan: %u ROM(s) listed, %u directory entries, %u not ROMs, %u skipped",
             (unsigned)atomic_load(&s_rom_count), entries, other, skipped);

    int64_t marker_after = 0;
    uint64_t size_after = 0;
    if (complete && have_directory_marker && rom_directory_marker(&marker_after, &size_after) &&
            marker_after == directory_modified && size_after == directory_size) {
        save_rom_cache(directory_modified, directory_size);
    }

    if (!complete) {
        // Treat allocation failures as a failed scan; do not keep partial results.
        reset_rom_list();
        return false;
    }

    return true;
}

static void run_rom_scan(void)
{
    bool refresh_marker = false;
    bool cache_loaded = load_rom_cache(&refresh_marker);
    if (cache_loaded) {
        // Indexes written before the list was sorted are in directory order.
        sort_rom_list();
    }
    if (cache_loaded && refresh_marker) {
        int64_t directory_modified = 0;
        uint64_t directory_size = 0;
        if (rom_directory_marker(&directory_modified, &directory_size)) {
            save_rom_cache(directory_modified, directory_size);
        }
    }
    if (!cache_loaded) {
        ESP_LOGI(TAG, "ROM index cache missing or invalid; performing full scan");
    }

    // Track scan completion separately from scan success: an empty directory is a valid result,
    // but opendir/PSRAM allocation failures should be treated as a failed scan with a retry.
    bool scan_ok = cache_loaded ? true : scan_roms();
    if (scan_ok) {
        rom_menu_preselect_last();
    }

    atomic_store(&s_rom_menu_ready, true);
    draw_rom_menu_if_visible(false);
    atomic_store(&s_rom_scan_success, scan_ok);
    atomic_store(&s_rom_list_initialized, scan_ok);
    atomic_store(&s_rom_scan_done, true);
    atomic_store(&s_rom_menu_ready, true);
}

static void rom_scan_task(void *arg)
{
    (void)arg;
    run_rom_scan();
    vTaskDelete(NULL);
}

static bool copy_rom_path(size_t index, char *out, size_t out_size)
{
    ui_lock();
    bool valid = index < atomic_load(&s_rom_count);
    if (valid) {
        strlcpy(out, s_roms[index].path, out_size);
    }
    ui_unlock();
    return valid;
}

static void log_heap_state(const char *label, size_t need)
{
    ESP_LOGI(TAG,
             "%s: need=%u, psram_free=%u, psram_largest=%u, default_largest=%u, internal_free=%u, internal_largest=%u",
             label,
             (unsigned)need,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
}

static void log_memory_usage(void)
{
    size_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t psram_total = heap_caps_get_total_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t psram_largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t psram_min_free = heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    size_t sram_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t sram_total = heap_caps_get_total_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t sram_largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t sram_min_free = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);

    ESP_LOGI(TAG,
             "MEM psram used=%u/%u free=%u largest=%u min_free=%u | sram used=%u/%u free=%u largest=%u min_free=%u",
             (unsigned)(psram_total - psram_free),
             (unsigned)psram_total,
             (unsigned)psram_free,
             (unsigned)psram_largest,
             (unsigned)psram_min_free,
             (unsigned)(sram_total - sram_free),
             (unsigned)sram_total,
             (unsigned)sram_free,
             (unsigned)sram_largest,
             (unsigned)sram_min_free);
    ESP_LOGI(TAG,
             "Audio enabled=%u codec=%u src=%uHz pending=%u queued=%u written=%u dropped=%u",
             atomic_load(&s_audio_enabled) ? 1U : 0U,
             (s_audio_codec && s_audio_codec_opened) ? 1U : 0U,
             (unsigned)atomic_load(&s_audio_source_rate),
             (unsigned)s_audio_pending_frames,
             (unsigned)atomic_exchange(&s_audio_post_count, 0),
             (unsigned)atomic_exchange(&s_audio_write_count, 0),
             (unsigned)atomic_exchange(&s_audio_drop_count, 0));
}

static void mem_monitor_task(void *arg)
{
    (void)arg;

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(MEM_MONITOR_INTERVAL_MS));
        log_heap_state("Periodic heap", 0);
        log_memory_usage();
    }
}

static esp_err_t init_board_display_touch(void)
{
    // Power-cycle the SD card rail while SDMMC pins (GPIO20..25) are still Hi-Z
    // so the card cannot be back-powered through pull-ups and resets cleanly.
    gpio_reset_pin(SD_POWER_GPIO);
    gpio_set_direction(SD_POWER_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(SD_POWER_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(150));
    gpio_set_level(SD_POWER_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(150));

    ESP_LOGI(TAG, "Initializing esp_board_manager for esp32_s31_korvo1");
    ESP_RETURN_ON_ERROR(esp_board_manager_init(), TAG, "board manager init");

    dev_display_lcd_handles_t *lcd = NULL;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_handle("display_lcd", (void **)&lcd), TAG, "get display_lcd");

    dev_display_lcd_config_t *lcd_cfg = NULL;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_config("display_lcd", (void **)&lcd_cfg), TAG, "get LCD config");
    s_lcd_width = lcd_cfg->lcd_width;
    s_lcd_height = lcd_cfg->lcd_height;

    ESP_RETURN_ON_ERROR(esp_lcd_rgb_panel_get_frame_buffer(lcd->panel_handle, 1, (void **)&s_lcd_fb),
                        TAG, "get RGB LCD framebuffer");
    ESP_RETURN_ON_FALSE(s_lcd_fb, ESP_ERR_INVALID_STATE, TAG, "RGB LCD framebuffer is NULL");

    if (esp_board_manager_check_name("lcd_touch")) {
        dev_lcd_touch_handles_t *touch = NULL;
        ESP_RETURN_ON_ERROR(esp_board_manager_get_device_handle("lcd_touch", (void **)&touch), TAG, "get lcd_touch");
        s_touch_handle = touch->touch_handle;
    }

    clear_screen(RGB565(12, 18, 24));
    flush_lcd_fb();
    return ESP_OK;
}

static esp_err_t init_board_audio(void)
{
    dev_audio_codec_handles_t *audio = NULL;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_handle("audio_dac", (void **)&audio),
                        TAG, "get audio_dac");
    ESP_RETURN_ON_FALSE(audio && audio->codec_dev, ESP_ERR_INVALID_STATE, TAG, "audio_dac codec handle is NULL");

    s_audio_codec = audio->codec_dev;
    s_audio_codec_opened = false;
    s_audio_pa_enabled = false;
    s_audio_codec_volume_applied = 0xff;
    gpio_reset_pin(AUDIO_PA_GPIO);
    gpio_set_direction(AUDIO_PA_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(AUDIO_PA_GPIO, 0);
    esp_codec_set_disable_when_closed(s_audio_codec, false);
    ESP_LOGI(TAG, "Audio codec ready: core %u Hz -> codec %u Hz, stereo, 16-bit",
             (unsigned)atomic_load(&s_audio_source_rate), (unsigned)AUDIO_CODEC_SAMPLE_RATE);
    return ESP_OK;
}

static esp_err_t mount_sdcard(void)
{
    if (!esp_board_manager_check_name(ESP_BOARD_DEVICE_NAME_FS_SDCARD)) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    void *fs_handle = NULL;
    if (esp_board_manager_get_device_handle(ESP_BOARD_DEVICE_NAME_FS_SDCARD, &fs_handle) == ESP_OK && fs_handle) {
        return ESP_OK;
    }

    esp_err_t ret = ESP_FAIL;
    for (int attempt = 0; attempt < 2; ++attempt) {
        // Release SDMMC pins to Hi-Z before power-cycling so pull-ups don't
        // back-power the card while SD_POWER_GPIO is off.
        static const gpio_num_t sd_pins[] = {
            GPIO_NUM_20, GPIO_NUM_21, GPIO_NUM_22,
            GPIO_NUM_23, GPIO_NUM_24, GPIO_NUM_25,
        };
        for (size_t i = 0; i < sizeof(sd_pins) / sizeof(sd_pins[0]); ++i) {
            gpio_reset_pin(sd_pins[i]);
        }
        gpio_set_level(SD_POWER_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(150));
        gpio_set_level(SD_POWER_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(150));

        ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_FS_SDCARD);
        if (ret == ESP_OK) {
            return ESP_OK;
        }
        ESP_LOGW(TAG, "SD card mount attempt %d failed (%s)", attempt + 1, esp_err_to_name(ret));
    }

    ESP_LOGE(TAG, "Failed to mount SD card at /sdcard: %s", esp_err_to_name(ret));
    return ret;
}

#define ROM_CACHE_BYTES_DEFAULT (12u * 1024u * 1024u)

typedef enum {
    ROM_FORMAT_GBA,
    ROM_FORMAT_ZIP,
    ROM_FORMAT_GZIP,
    ROM_FORMAT_UNKNOWN,
} rom_format_t;

static rom_format_t detect_rom_format(const char *path, uint8_t *out_head)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        return ROM_FORMAT_UNKNOWN;
    }
    uint8_t head[8] = {0};
    size_t got = fread(head, 1, sizeof(head), fp);
    fclose(fp);
    if (out_head) {
        memcpy(out_head, head, sizeof(head));
    }
    if (got < 4) {
        return ROM_FORMAT_UNKNOWN;
    }
    if (head[3] == 0xEA) {
        return ROM_FORMAT_GBA;
    }
    if (head[0] == 0x50 && head[1] == 0x4B && (head[2] == 0x03 || head[2] == 0x05 || head[2] == 0x07)) {
        return ROM_FORMAT_ZIP;
    }
    if (head[0] == 0x1F && head[1] == 0x8B && head[2] == 0x08) {
        return ROM_FORMAT_GZIP;
    }
    return ROM_FORMAT_UNKNOWN;
}

// Allocate a PSRAM buffer sized up to the next power of two >= raw_size.
// Returns the buffer (filled by the caller from `raw_size` bytes onward with
// the actual ROM data; the padding is set to 0xFF) and writes the final
// allocation size into *alloc_out. NULL on failure.
static void *alloc_rom_buffer(size_t raw_size, size_t *alloc_out)
{
    size_t alloc_size = raw_size;
    if (alloc_size & (alloc_size - 1)) {
        size_t pow2 = 1;
        while (pow2 < alloc_size) {
            pow2 <<= 1;
        }
        alloc_size = pow2;
    }
    void *data = heap_caps_malloc(alloc_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!data) {
        data = malloc(alloc_size);
    }
    if (data && alloc_size > raw_size) {
        memset((uint8_t *)data + raw_size, 0xFF, alloc_size - raw_size);
    }
    *alloc_out = alloc_size;
    return data;
}

// Minimal streaming ZIP parser: walks local file headers, finds the first
// *.gba entry, and decompresses it (deflate or store) to an SD-card .gba file.
// ESP-ROM ships a stripped miniz with archive APIs disabled, so we do the
// container parsing ourselves and only use the raw tinfl deflate decoder.
//
// We deliberately avoid full ZIP64 / encrypted ZIP support — those are not
// used for GBA ROM distributions.
#define ZIP_LFH_SIGNATURE 0x04034B50u
#define ZIP_CDR_SIGNATURE 0x02014B50u
#define ZIP_DATA_DESCRIPTOR_FLAG 0x0008u

static inline uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

static void make_unzip_path(const char *zip_path, const char *entry_name, char *out, size_t out_size)
{
    const char *slash = strrchr(zip_path, '/');
    size_t dir_len = slash ? (size_t)(slash - zip_path + 1) : 0;
    const char *name = path_basename(entry_name);
    snprintf(out, out_size, "%.*s%s", (int)dir_len, zip_path, name);
}

static bool validate_gba_file(const char *path, uint32_t expected_size)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        return false;
    }
    uint8_t head[4] = {0};
    bool ok = fread(head, 1, sizeof(head), fp) == sizeof(head) && head[3] == 0xEA;
    if (ok && expected_size > 0) {
        fseek(fp, 0, SEEK_END);
        long size = ftell(fp);
        ok = size == (long)expected_size;
    }
    fclose(fp);
    return ok;
}

static bool unzip_stored_to_file(FILE *zip, FILE *out, uint32_t usize, const char *name)
{
    uint8_t *buf = heap_caps_malloc(ZIP_IO_CHUNK, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!buf) {
        buf = malloc(ZIP_IO_CHUNK);
    }
    if (!buf) {
        ESP_LOGE(TAG, "ZIP store: failed to alloc IO buffer");
        return false;
    }

    uint32_t written = 0;
    uint32_t next_log = 0;
    while (written < usize) {
        size_t want = usize - written;
        if (want > ZIP_IO_CHUNK) {
            want = ZIP_IO_CHUNK;
        }
        if (fread(buf, 1, want, zip) != want || fwrite(buf, 1, want, out) != want) {
            ESP_LOGE(TAG, "ZIP store: IO failed at %u/%u", (unsigned)written, (unsigned)usize);
            free(buf);
            return false;
        }
        written += want;
        if (usize == 0 || written >= usize || written >= next_log) {
            ESP_LOGW(TAG, "ZIP: extracting %s %u/%u bytes", name, (unsigned)written, (unsigned)usize);
            draw_zip_progress(name, written, usize);
            next_log = written + 512 * 1024;
        }
    }
    free(buf);
    return true;
}

static bool unzip_deflate_to_file(FILE *zip, FILE *out, uint32_t csize, uint32_t usize,
                                  bool has_descriptor, const char *name)
{
    uint8_t *in_buf = heap_caps_malloc(ZIP_IO_CHUNK, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *dict = heap_caps_malloc(ZIP_DICT_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    tinfl_decompressor *inflator = heap_caps_malloc(sizeof(tinfl_decompressor),
                                                    MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    // The GBA translator may hold most of the internal RAM: PSRAM does as well
    if (!in_buf) {
        in_buf = heap_caps_malloc(ZIP_IO_CHUNK, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!dict) {
        dict = heap_caps_malloc(ZIP_DICT_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!inflator) {
        inflator = heap_caps_malloc(sizeof(tinfl_decompressor), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!in_buf || !dict || !inflator) {
        ESP_LOGE(TAG, "ZIP deflate: buffer alloc failed");
        free(in_buf);
        free(dict);
        free(inflator);
        return false;
    }

    tinfl_init(inflator);
    size_t in_size = 0;
    size_t in_pos = 0;
    uint32_t compressed_read = 0;
    uint32_t written = 0;
    uint32_t dict_pos = 0;
    uint32_t next_log = 0;
    bool done = false;
    bool ok = true;

    while (!done) {
        if (in_pos == in_size) {
            size_t want = ZIP_IO_CHUNK;
            if (!has_descriptor && csize > compressed_read && want > csize - compressed_read) {
                want = csize - compressed_read;
            }
            if (!has_descriptor && compressed_read >= csize) {
                want = 0;
            }
            in_size = want ? fread(in_buf, 1, want, zip) : 0;
            in_pos = 0;
            compressed_read += (uint32_t)in_size;
            if (want && in_size == 0) {
                ESP_LOGE(TAG, "ZIP deflate: short read");
                ok = false;
                break;
            }
        }

        size_t in_avail = in_size - in_pos;
        size_t out_avail = ZIP_DICT_SIZE - dict_pos;
        mz_uint32 flags = 0;
        if (has_descriptor || compressed_read < csize || in_pos + in_avail < in_size) {
            flags |= TINFL_FLAG_HAS_MORE_INPUT;
        }

        tinfl_status status = tinfl_decompress(inflator, in_buf + in_pos, &in_avail,
                                               dict, dict + dict_pos, &out_avail, flags);
        in_pos += in_avail;
        if (out_avail > 0) {
            if (fwrite(dict + dict_pos, 1, out_avail, out) != out_avail) {
                ESP_LOGE(TAG, "ZIP deflate: write failed at %u/%u", (unsigned)written, (unsigned)usize);
                ok = false;
                break;
            }
            dict_pos = (dict_pos + out_avail) & (ZIP_DICT_SIZE - 1);
            written += (uint32_t)out_avail;
            if (written >= usize || written >= next_log) {
                ESP_LOGW(TAG, "ZIP: extracting %s %u/%u bytes", name, (unsigned)written, (unsigned)usize);
                draw_zip_progress(name, written, usize);
                next_log = written + 512 * 1024;
            }
        }

        if (status == TINFL_STATUS_DONE) {
            done = true;
        } else if (status < TINFL_STATUS_DONE) {
            ESP_LOGE(TAG, "ZIP deflate: tinfl failed, status=%d", (int)status);
            ok = false;
            break;
        } else if (in_avail == 0 && out_avail == 0 && in_pos == in_size) {
            ESP_LOGE(TAG, "ZIP deflate: no progress");
            ok = false;
            break;
        }
    }

    if (ok && written != usize) {
        ESP_LOGE(TAG, "ZIP deflate: produced %u bytes, expected %u", (unsigned)written, (unsigned)usize);
        ok = false;
    }

    free(in_buf);
    free(dict);
    free(inflator);
    return ok;
}

static bool extract_zip_rom_to_sd(const char *path, char *out_path, size_t out_path_size)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        ESP_LOGE(TAG, "fopen %s failed", path);
        return false;
    }
    char target_name[80] = {0};
    uint16_t flags = 0;
    uint16_t method = 0;
    uint32_t csize = 0, usize = 0;
    long data_offset = -1;

    while (true) {
        uint8_t lfh[30];
        size_t got = fread(lfh, 1, sizeof(lfh), fp);
        if (got != sizeof(lfh)) {
            break;
        }
        uint32_t sig = le32(lfh);
        if (sig == ZIP_CDR_SIGNATURE) {
            break; // reached central directory; no more local files
        }
        if (sig != ZIP_LFH_SIGNATURE) {
            ESP_LOGE(TAG, "ZIP: bad LFH signature 0x%08x", (unsigned)sig);
            fclose(fp);
            return false;
        }
        uint16_t entry_flags  = le16(lfh + 6);
        uint16_t entry_method = le16(lfh + 8);
        uint32_t entry_csize  = le32(lfh + 18);
        uint32_t entry_usize  = le32(lfh + 22);
        uint16_t fname_len    = le16(lfh + 26);
        uint16_t extra_len    = le16(lfh + 28);
        char fname[160] = {0};
        size_t read_n = fname_len < sizeof(fname) - 1 ? fname_len : sizeof(fname) - 1;
        if (fread(fname, 1, read_n, fp) != read_n) {
            ESP_LOGE(TAG, "ZIP: short read on filename");
            fclose(fp);
            return false;
        }
        if (read_n < fname_len) {
            fseek(fp, fname_len - read_n, SEEK_CUR);
        }
        fseek(fp, extra_len, SEEK_CUR);

        size_t name_len = strlen(fname);
        bool is_gba = name_len >= 4 && strcasecmp(fname + name_len - 4, ".gba") == 0;
        if (is_gba) {
            strlcpy(target_name, fname, sizeof(target_name));
            flags = entry_flags;
            method = entry_method;
            csize = entry_csize;
            usize = entry_usize;
            data_offset = ftell(fp);
            break;
        }
        // Skip this entry's data.
        fseek(fp, entry_csize, SEEK_CUR);
    }

    if (data_offset < 0) {
        ESP_LOGE(TAG, "ZIP %s has no .gba entry", path);
        fclose(fp);
        return false;
    }
    if (method != 0 && method != 8) {
        ESP_LOGE(TAG, "ZIP entry %s uses unsupported compression method %u", target_name, method);
        fclose(fp);
        return false;
    }
    if (usize < 0xC0) {
        ESP_LOGE(TAG, "ZIP entry %s too small (%u bytes)", target_name, (unsigned)usize);
        fclose(fp);
        return false;
    }

    make_unzip_path(path, target_name, out_path, out_path_size);
    if (validate_gba_file(out_path, usize)) {
        ESP_LOGW(TAG, "ZIP: %s already extracted; using %s", path_basename(path), out_path);
        fclose(fp);
        remove(path);
        if (!update_rom_cache_for_extracted_zip(path, out_path)) {
            atomic_store(&s_rom_list_initialized, false);
        }
        return true;
    }

    char tmp_path[ROM_PATH_MAX + 8];
    snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", out_path);
    remove(tmp_path);

    ESP_LOGW(TAG, "ZIP: extracting %s to %s (%s, %u -> %u bytes)",
             target_name, out_path, method == 0 ? "stored" : "deflate",
             (unsigned)csize, (unsigned)usize);
    draw_zip_progress(target_name, 0, usize);

    FILE *out = fopen(tmp_path, "wb");
    if (!out) {
        ESP_LOGE(TAG, "ZIP: fopen %s failed", tmp_path);
        fclose(fp);
        return false;
    }

    fseek(fp, data_offset, SEEK_SET);
    bool has_descriptor = (flags & ZIP_DATA_DESCRIPTOR_FLAG) != 0 || csize == 0;
    bool ok = method == 0
              ? unzip_stored_to_file(fp, out, usize, target_name)
              : unzip_deflate_to_file(fp, out, csize, usize, has_descriptor, target_name);

    fclose(out);
    fclose(fp);
    if (!ok || !validate_gba_file(tmp_path, usize)) {
        ESP_LOGE(TAG, "ZIP: extracted file is not a valid GBA ROM: %s", tmp_path);
        remove(tmp_path);
        return false;
    }

    remove(out_path);
    if (rename(tmp_path, out_path) != 0) {
        ESP_LOGE(TAG, "ZIP: rename %s -> %s failed", tmp_path, out_path);
        remove(tmp_path);
        return false;
    }

    ESP_LOGW(TAG, "ZIP: extracted OK, deleting original ZIP: %s", path);
    remove(path);
    if (!update_rom_cache_for_extracted_zip(path, out_path)) {
        atomic_store(&s_rom_list_initialized, false);
    }
    draw_zip_progress(target_name, usize, usize);
    return true;
}

// Decompress a gzip stream into a power-of-two-padded PSRAM buffer.
// Uses the raw tinfl decoder; gzip header/trailer are stripped manually.
static void *load_rom_from_gzip(const char *path, size_t *alloc_out)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        ESP_LOGE(TAG, "fopen %s failed", path);
        return NULL;
    }
    // gzip header: magic(2) + method(1) + flags(1) + mtime(4) + xfl(1) + os(1) = 10 bytes
    uint8_t header[10];
    if (fread(header, 1, sizeof(header), fp) != sizeof(header)) {
        ESP_LOGE(TAG, "gzip: short header in %s", path);
        fclose(fp);
        return NULL;
    }
    uint8_t flg = header[3];
    if (flg & 0x04) { // FEXTRA
        uint8_t xlen[2];
        if (fread(xlen, 1, 2, fp) != 2) { fclose(fp); return NULL; }
        fseek(fp, xlen[0] | (xlen[1] << 8), SEEK_CUR);
    }
    if (flg & 0x08) {
        int c; while ((c = fgetc(fp)) != 0 && c != EOF) {}
    }
    if (flg & 0x10) {
        int c; while ((c = fgetc(fp)) != 0 && c != EOF) {}
    }
    if (flg & 0x02) {
        fseek(fp, 2, SEEK_CUR);
    }

    long deflate_start = ftell(fp);
    fseek(fp, -4, SEEK_END);
    uint8_t isz[4];
    fread(isz, 1, 4, fp);
    size_t raw = (size_t)(isz[0] | (isz[1] << 8) | (isz[2] << 16) | (isz[3] << 24));
    long file_end = ftell(fp);   // == (size - 4), but use ftell after seek to be safe
    long deflate_end = file_end; // last 4 bytes were isize, before them 4 bytes are crc32
    deflate_end -= 4;            // skip crc32
    size_t deflate_len = (size_t)(deflate_end - deflate_start);

    size_t alloc_size = 0;
    void *out = alloc_rom_buffer(raw, &alloc_size);
    if (!out) {
        ESP_LOGE(TAG, "Failed to alloc %u bytes for gunzipped ROM", (unsigned)alloc_size);
        fclose(fp);
        return NULL;
    }
    void *src = heap_caps_malloc(deflate_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!src) {
        src = malloc(deflate_len);
    }
    if (!src) {
        ESP_LOGE(TAG, "Failed to alloc %u bytes for gzip input", (unsigned)deflate_len);
        free(out);
        fclose(fp);
        return NULL;
    }
    fseek(fp, deflate_start, SEEK_SET);
    if (fread(src, 1, deflate_len, fp) != deflate_len) {
        ESP_LOGE(TAG, "gzip: short read");
        free(src);
        free(out);
        fclose(fp);
        return NULL;
    }
    fclose(fp);

    ESP_LOGW(TAG, "GZIP: decompressing %s (%u -> %u bytes)", path,
             (unsigned)deflate_len, (unsigned)raw);
    size_t produced = tinfl_decompress_mem_to_mem(out, raw, src, deflate_len,
                                                 TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
    free(src);
    if (produced == TINFL_DECOMPRESS_MEM_TO_MEM_FAILED || produced != raw) {
        ESP_LOGE(TAG, "tinfl gzip failed: produced=%u expected=%u",
                 (unsigned)produced, (unsigned)raw);
        free(out);
        return NULL;
    }

    if (((const uint8_t *)out)[3] != 0xEA) {
        ESP_LOGE(TAG, "Decompressed gzip stream isn't a GBA ROM (byte[3]=%02x)", ((const uint8_t *)out)[3]);
        free(out);
        return NULL;
    }
    *alloc_out = alloc_size;
    return out;
}

static struct VFile *load_rom_vfile(const char *path)
{
    uint8_t head[8] = {0};
    rom_format_t fmt = detect_rom_format(path, head);

    free(s_rom_data);
    s_rom_data = NULL;
    s_rom_size = 0;
    strlcpy(s_loaded_rom_path, path, sizeof(s_loaded_rom_path));
    rom_cache_deinit();

    if (fmt == ROM_FORMAT_ZIP) {
        // Extract straight into the static loaded-rom path so the buffer
        // survives this scope (GCC otherwise flags `path` as a dangling
        // reference once `extracted_path` goes out of scope).
        if (!extract_zip_rom_to_sd(path, s_loaded_rom_path, sizeof(s_loaded_rom_path))) {
            return NULL;
        }
        ESP_LOGW(TAG, "ZIP ROM ready on SD: %s", s_loaded_rom_path);
        path = s_loaded_rom_path;
        fmt = ROM_FORMAT_GBA;
    }
    if (fmt == ROM_FORMAT_GZIP) {
        size_t alloc_size = 0;
        void *data = load_rom_from_gzip(path, &alloc_size);
        if (!data) {
            return NULL;
        }
        s_rom_data = data;
        s_rom_size = alloc_size;
        ESP_LOGW(TAG, "GZIP ROM ready: %u bytes (padded)", (unsigned)alloc_size);
        return VFileFromMemory(data, alloc_size);
    }
    if (fmt == ROM_FORMAT_UNKNOWN) {
        ESP_LOGE(TAG, "ROM header isn't GBA/ZIP/GZIP: bytes=%02x %02x %02x %02x. Path: %s",
                 head[0], head[1], head[2], head[3], path);
        return NULL;
    }

    // Raw .gba path - keep the original full-load (with paged-cache fallback)
    // behaviour.
    FILE *file = fopen(path, "rb");
    if (!file) {
        ESP_LOGE(TAG, "Failed to open ROM: %s", path);
        return NULL;
    }
    if (fseek(file, 0, SEEK_END) != 0) {
        ESP_LOGE(TAG, "Failed to seek ROM end");
        fclose(file);
        return NULL;
    }
    long file_size = ftell(file);
    if (file_size <= 0) {
        ESP_LOGE(TAG, "Invalid ROM size: %ld", file_size);
        fclose(file);
        return NULL;
    }
    fclose(file);

    size_t file_size_bytes = (size_t)file_size;
    log_heap_state("Before ROM alloc", file_size_bytes);

    // Round up to a power of two. mGBA would otherwise allocate a second
    // (toPow2) buffer internally and memcpy into it — on PSRAM-tight boards
    // that double-alloc fails. Doing it ourselves keeps memory use to a
    // single buffer.
    size_t alloc_size = file_size_bytes;
    if (alloc_size & (alloc_size - 1)) {
        size_t pow2 = 1;
        while (pow2 < alloc_size) {
            pow2 <<= 1;
        }
        alloc_size = pow2;
    }

    // Try full in-memory load first - fastest path for ROMs that fit.
    void *data = heap_caps_malloc(alloc_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!data) {
        data = malloc(alloc_size);
    }
    if (data) {
        FILE *fp = fopen(path, "rb");
        if (!fp) {
            free(data);
            return NULL;
        }
        uint8_t *out = (uint8_t *)data;
        size_t remaining = file_size_bytes;
        while (remaining > 0) {
            size_t chunk = remaining > 4096 ? 4096 : remaining;
            size_t got = fread(out, 1, chunk, fp);
            if (got != chunk) {
                ESP_LOGE(TAG, "ROM read failed at remaining=%u", (unsigned)remaining);
                fclose(fp);
                free(data);
                return NULL;
            }
            out += got;
            remaining -= got;
        }
        fclose(fp);
        if (alloc_size > file_size_bytes) {
            memset((uint8_t *)data + file_size_bytes, 0xFF, alloc_size - file_size_bytes);
        }
        s_rom_data = data;
        s_rom_size = alloc_size;
        ESP_LOGW(TAG, "Full ROM loaded into PSRAM: %u bytes (padded from %u)",
                 (unsigned)alloc_size, (unsigned)file_size_bytes);
        return VFileFromMemory(data, alloc_size);
    }

    // Fallback: demand-paged ROM cache.
    ESP_LOGW(TAG, "Full ROM alloc failed (%u bytes); falling back to %u MiB paged cache",
             (unsigned)file_size_bytes, (unsigned)(ROM_CACHE_BYTES_DEFAULT / (1024 * 1024)));
    // Hand the full default size; rom_cache_init will cap to (rom_pages + 1)
    // slots itself. Don't pre-cap to file size — that rounds down on a page
    // boundary and we end up one slot short, which makes the LRU thrash on
    // ROMs that don't quite fit (e.g. a 10.2 MiB ROM with 156 pages would get
    // only 155 slots, forcing constant SD I/O).
    if (!rom_cache_init(path, ROM_CACHE_BYTES_DEFAULT)) {
        ESP_LOGE(TAG, "rom_cache_init failed");
        return NULL;
    }
    void *base = (void *)rom_cache_buffer_base();
    size_t padded = rom_cache_padded_size();
    s_rom_size = padded;
    // Report the padded power-of-two size to mGBA so it doesn't try to expand
    // a non-pow2 ROM by allocating another 16/32 MiB buffer (which fails on
    // tight PSRAM). ROM access is re-routed through rom_cache_load*, which
    // returns the 0xFF padding slot for offsets past the real ROM end.
    return VFileFromMemory(base, padded);
}

static void release_rom_buffer(void)
{
    if (s_rom_data) {
        free(s_rom_data);
        s_rom_data = NULL;
    }
    s_rom_size = 0;
    s_loaded_rom_path[0] = '\0';
    rom_cache_deinit();
}

static void touch_isr_cb(esp_lcd_touch_handle_t tp)
{
    (void)tp;

    BaseType_t higher_priority_task_woken = pdFALSE;
    if (s_touch_task_handle) {
        vTaskNotifyGiveFromISR(s_touch_task_handle, &higher_priority_task_woken);
        portYIELD_FROM_ISR(higher_priority_task_woken);
    }
}

static void init_touch_interrupt(void)
{
    if (!s_touch_handle || !s_touch_task_handle) {
        return;
    }

    esp_err_t ret = esp_lcd_touch_register_interrupt_callback(s_touch_handle, touch_isr_cb);
    if (ret == ESP_OK) {
        s_touch_irq_mode = true;
        xTaskNotifyGive(s_touch_task_handle);
        ESP_LOGI(TAG, "Touch interrupt mode enabled");
    } else if (ret == ESP_ERR_INVALID_ARG) {
        ESP_LOGW(TAG, "Touch INT GPIO is not configured; falling back to polling");
    } else {
        ESP_LOGW(TAG, "Touch interrupt setup failed (%s); falling back to polling", esp_err_to_name(ret));
    }
}

// All controllers, USB and Bluetooth.
static uint32_t gamepad_buttons(void)
{
    return usb_gamepad_get_buttons() | bt_gamepad_get_buttons();
}

static uint32_t map_usb_pad_to_gba_keys(uint32_t pad)
{
    uint32_t keys = 0;
    if (pad & USB_PAD_UP)     keys |= KEY_MASK(GBA_KEY_UP);
    if (pad & USB_PAD_DOWN)   keys |= KEY_MASK(GBA_KEY_DOWN);
    if (pad & USB_PAD_LEFT)   keys |= KEY_MASK(GBA_KEY_LEFT);
    if (pad & USB_PAD_RIGHT)  keys |= KEY_MASK(GBA_KEY_RIGHT);
    if (pad & USB_PAD_EAST)   keys |= KEY_MASK(GBA_KEY_A);      // DualSense Circle -> A
    if (pad & USB_PAD_SOUTH)  keys |= KEY_MASK(GBA_KEY_B);      // DualSense Cross -> B
    if (pad & USB_PAD_WEST)   keys |= KEY_MASK(GBA_KEY_B);      // DualSense Square -> B
    if (pad & USB_PAD_NORTH)  keys |= KEY_MASK(GBA_KEY_A);      // DualSense Triangle -> A
    if (pad & (USB_PAD_L1 | USB_PAD_L2)) keys |= KEY_MASK(GBA_KEY_L);
    if (pad & (USB_PAD_R1 | USB_PAD_R2)) keys |= KEY_MASK(GBA_KEY_R);
    if (pad & USB_PAD_SELECT) keys |= KEY_MASK(GBA_KEY_SELECT);
    if (pad & USB_PAD_START)  keys |= KEY_MASK(GBA_KEY_START);
    return keys;
}

#define PAD_REPEAT_DELAY_US 400000
#define PAD_REPEAT_RATE_US  80000
#define PAD_CONFIRM_BUTTONS (USB_PAD_SOUTH | USB_PAD_EAST | USB_PAD_START)

// Direction buttons that count now: pressed, or repeated while held.
static uint32_t pad_nav_step(uint32_t held, uint32_t pressed, int64_t *repeat_at_us, int64_t now_us)
{
    if (pressed) {
        *repeat_at_us = now_us + PAD_REPEAT_DELAY_US;
        return pressed;
    }
    if (held && now_us >= *repeat_at_us) {
        *repeat_at_us = now_us + PAD_REPEAT_RATE_US;
        return held;
    }
    return 0;
}

// ROM list navigation with a gamepad. Returns the ROM to start, or SIZE_MAX.
static size_t rom_menu_handle_pad(uint32_t pad, uint32_t *last_pad, int64_t *repeat_at_us, int64_t now_us)
{
    const uint32_t nav = USB_PAD_UP | USB_PAD_DOWN | USB_PAD_LEFT | USB_PAD_RIGHT | USB_PAD_L1 | USB_PAD_R1;
    const uint32_t confirm = PAD_CONFIRM_BUTTONS;
    uint32_t pressed = pad & ~*last_pad;
    *last_pad = pad;

    uint32_t step = pad_nav_step(pad & nav, pressed & nav, repeat_at_us, now_us);
    if (!step && !(pressed & confirm)) {
        return SIZE_MAX;
    }

    if (atomic_load(&s_rom_scan_done) && !atomic_load(&s_rom_scan_success)) {
        if (pressed & confirm) {
            atomic_store(&s_rom_scan_retry, true);
            draw_rom_menu(true);
        }
        return SIZE_MAX;
    }

    size_t count = atomic_load(&s_rom_count);
    if (count == 0) {
        return SIZE_MAX;
    }
    size_t offset = atomic_load(&s_rom_list_offset);
    if (offset >= count) {
        offset = 0;
    }
    size_t cursor = atomic_load(&s_rom_cursor);

    // The first input only shows the cursor, on the page that is shown.
    if (!atomic_load(&s_rom_cursor_visible) || cursor < offset || cursor >= offset + ROM_VISIBLE_MAX ||
            cursor >= count) {
        cursor = offset;
        atomic_store(&s_rom_cursor, cursor);
        atomic_store(&s_rom_cursor_visible, true);
        draw_rom_menu(!atomic_load(&s_rom_scan_done));
        return SIZE_MAX;
    }

    if (pressed & confirm) {
        return cursor;
    }

    if (step & USB_PAD_UP) {
        cursor = cursor > 0 ? cursor - 1 : count - 1;
        offset = (cursor / ROM_VISIBLE_MAX) * ROM_VISIBLE_MAX;
    } else if (step & USB_PAD_DOWN) {
        cursor = cursor + 1 < count ? cursor + 1 : 0;
        offset = (cursor / ROM_VISIBLE_MAX) * ROM_VISIBLE_MAX;
    } else {
        // Whole pages, like the touch arrows: same row on the new page.
        size_t row = cursor - offset;
        if (step & (USB_PAD_LEFT | USB_PAD_L1)) {
            offset = offset > 0 ? offset - ROM_VISIBLE_MAX : ((count - 1) / ROM_VISIBLE_MAX) * ROM_VISIBLE_MAX;
        } else {
            offset = offset + ROM_VISIBLE_MAX < count ? offset + ROM_VISIBLE_MAX : 0;
        }
        cursor = offset + row < count ? offset + row : count - 1;
    }
    atomic_store(&s_rom_cursor, cursor);
    atomic_store(&s_rom_list_offset, offset);
    draw_rom_menu(!atomic_load(&s_rom_scan_done));
    return SIZE_MAX;
}

static size_t game_menu_row_start(size_t index)
{
    while (index > 0 && s_menu_buttons[index - 1].y == s_menu_buttons[index].y) {
        --index;
    }
    return index;
}

static size_t game_menu_row_end(size_t index)
{
    while (index + 1 < MENU_BUTTON_COUNT && s_menu_buttons[index + 1].y == s_menu_buttons[index].y) {
        ++index;
    }
    return index;
}

// The button that a direction leads to. Rows and columns wrap around; a row
// without a button in this column gives its nearest one.
static size_t game_menu_move(size_t cursor, uint32_t step)
{
    size_t first = game_menu_row_start(cursor);
    size_t last = game_menu_row_end(cursor);
    if (step & USB_PAD_LEFT) {
        return cursor > first ? cursor - 1 : last;
    }
    if (step & USB_PAD_RIGHT) {
        return cursor < last ? cursor + 1 : first;
    }
    if (step & USB_PAD_UP) {
        last = first > 0 ? first - 1 : MENU_BUTTON_COUNT - 1;
        first = game_menu_row_start(last);
    } else {
        first = last + 1 < MENU_BUTTON_COUNT ? last + 1 : 0;
        last = game_menu_row_end(first);
    }
    size_t best = first;
    for (size_t i = first + 1; i <= last; ++i) {
        if (abs(s_menu_buttons[i].x - s_menu_buttons[cursor].x) <
                abs(s_menu_buttons[best].x - s_menu_buttons[cursor].x)) {
            best = i;
        }
    }
    return best;
}

// Game menu navigation with a gamepad. Returns the command to run, or EMU_CMD_NONE.
static emu_cmd_t game_menu_handle_pad(uint32_t pad, uint32_t *last_pad, int64_t *repeat_at_us, int64_t now_us)
{
    const uint32_t nav = USB_PAD_UP | USB_PAD_DOWN | USB_PAD_LEFT | USB_PAD_RIGHT;
    uint32_t pressed = pad & ~*last_pad;
    *last_pad = pad;

    if (pressed & USB_PAD_HOME) {
        return EMU_CMD_RESUME;
    }
    uint32_t step = pad_nav_step(pad & nav, pressed & nav, repeat_at_us, now_us);
    if (!step && !(pressed & PAD_CONFIRM_BUTTONS)) {
        return EMU_CMD_NONE;
    }
    size_t cursor = atomic_load(&s_menu_cursor);
    if (!atomic_load(&s_menu_cursor_visible)) {
        // Opened by touch: the first input only shows the cursor.
        set_game_menu_cursor(cursor);
        return EMU_CMD_NONE;
    }
    if (pressed & PAD_CONFIRM_BUTTONS) {
        return s_menu_buttons[cursor].cmd;
    }
    set_game_menu_cursor(game_menu_move(cursor, step));
    return EMU_CMD_NONE;
}

static bool menu_cmd_leaves_menu(emu_cmd_t cmd)
{
    return cmd == EMU_CMD_RESUME || cmd == EMU_CMD_SAVE_STATE || cmd == EMU_CMD_LOAD_STATE ||
           cmd == EMU_CMD_ROM_MENU;
}

static void touch_task(void *arg)
{
    (void)arg;

    uint32_t last_keys = 0;
    size_t last_rom_index = SIZE_MAX;
    emu_cmd_t last_menu_cmd = EMU_CMD_NONE;
    bool ui_touch_latched = false;
    ui_mode_t last_ui_mode = atomic_load(&s_ui_mode);
    bool last_rom_menu_ready = atomic_load(&s_rom_menu_ready);
    int64_t ui_guard_until_us = 0;
    uint32_t last_pad = 0;
    int64_t pad_repeat_at_us = 0;
    bool menu_closing = false;  // the emulator task is about to leave the game menu
    bt_gamepad_state_t last_bt_state = bt_gamepad_state();
    while (true) {
        if (s_touch_irq_mode) {
            // A gamepad raises no touch interrupt: outside the game keep polling it.
            TickType_t wait_ticks = last_keys ? pdMS_TO_TICKS(TOUCH_RELEASE_POLL_MS)
                                    : atomic_load(&s_ui_mode) != UI_MODE_GAME ? pdMS_TO_TICKS(TOUCH_POLL_MS)
                                    : portMAX_DELAY;
            ulTaskNotifyTake(pdTRUE, wait_ticks);
        }

        int64_t now_us = esp_timer_get_time();
        uint32_t keys = 0;
        size_t selected_rom = SIZE_MAX;
        bool menu_pressed = false;
        emu_cmd_t menu_cmd = EMU_CMD_NONE;
        ui_mode_t ui_mode = atomic_load(&s_ui_mode);
        bool rom_menu_ready = atomic_load(&s_rom_menu_ready);
        // Guard against stale touches during UI transitions (e.g. returning from game menu to ROM list).
        // We require a touch release after switching UI modes, and after the ROM menu becomes ready.
        if (ui_mode != last_ui_mode || (ui_mode == UI_MODE_ROM_SELECT && rom_menu_ready && !last_rom_menu_ready)) {
            ui_touch_latched = true;
            // Give the touch controller time to settle after switching screens to avoid a bounce
            // selecting a ROM immediately after leaving the game menu.
            ui_guard_until_us = now_us + (int64_t)TOUCH_UI_GUARD_MS * 1000;
            last_rom_index = SIZE_MAX;
            last_menu_cmd = EMU_CMD_NONE;
            // Buttons still held from the previous screen do not count as presses.
            last_pad = gamepad_buttons();
            pad_repeat_at_us = now_us + PAD_REPEAT_DELAY_US;
            menu_closing = false;
        }
        last_ui_mode = ui_mode;
        last_rom_menu_ready = rom_menu_ready;
        bool in_ui_guard = (ui_guard_until_us != 0) && (now_us < ui_guard_until_us);
        bool touch_active = false;

        const bool touch_controls_active = (ui_mode != UI_MODE_GAME) || (atomic_load(&s_game_scale) < MAX_GBA_SCALE);
        if (touch_controls_active && s_touch_handle && esp_lcd_touch_read_data(s_touch_handle) == ESP_OK) {
            esp_lcd_touch_point_data_t points[TOUCH_MAX_POINTS] = {0};
            uint8_t point_num = 0;
            if (esp_lcd_touch_get_data(s_touch_handle, points, &point_num, TOUCH_MAX_POINTS) == ESP_OK && point_num > 0) {
                touch_active = true;
                if (ui_mode == UI_MODE_GAME) {
                    for (uint8_t point = 0; point < point_num; ++point) {
                        for (size_t i = 0; i < sizeof(s_buttons) / sizeof(s_buttons[0]); ++i) {
                            const pad_button_t *btn = &s_buttons[i];
                            if (point_in_rect(points[point].x, points[point].y, btn->x, btn->y, btn->w, btn->h)) {
                                if (btn->key) {
                                    keys |= btn->key;
                                } else {
                                    menu_pressed = true;
                                }
                            }
                        }
                    }
                } else if (ui_mode == UI_MODE_GAME_MENU) {
                    if (!ui_touch_latched) {
                        for (uint8_t point = 0; point < point_num && menu_cmd == EMU_CMD_NONE; ++point) {
                            for (size_t i = 0; i < MENU_BUTTON_COUNT; ++i) {
                                const menu_button_t *btn = &s_menu_buttons[i];
                                if (point_in_rect(points[point].x, points[point].y, btn->x, btn->y, btn->w, btn->h)) {
                                    menu_cmd = btn->cmd;
                                    break;
                                }
                            }
                        }
                    }
                } else {
                    if (!rom_menu_ready) {
                        ui_touch_latched = true;
                    } else if (!ui_touch_latched) {
                        // If the scan failed (e.g. ROM dir missing or out of PSRAM), offer a retry by tapping
                        // the message box.
                        if (atomic_load(&s_rom_scan_done) && !atomic_load(&s_rom_scan_success)) {
                            for (uint8_t point = 0; point < point_num; ++point) {
                                if (point_in_rect(points[point].x, points[point].y, 120, 180, s_lcd_width - 240, 60)) {
                                    atomic_store(&s_rom_scan_retry, true);
                                    ui_touch_latched = true;
                                    draw_rom_menu(true);
                                    break;
                                }
                            }
                        }
                        for (uint8_t point = 0; point < point_num && !ui_touch_latched; ++point) {
                            if (point_in_rect(points[point].x, points[point].y, BT_TOGGLE_X, BT_BUTTON_Y,
                                              BT_TOGGLE_W, BT_BUTTON_H) &&
                                    bt_gamepad_state() != BT_GAMEPAD_BUSY) {
                                bool enable = bt_gamepad_state() == BT_GAMEPAD_OFF ||
                                              bt_gamepad_state() == BT_GAMEPAD_FAILED;
                                bt_gamepad_set_enabled(enable);
                                atomic_store(&s_bluetooth, enable);
                                atomic_store(&s_save_settings, true);
                                ui_touch_latched = true;
                            } else if (point_in_rect(points[point].x, points[point].y, BT_PAIR_X, BT_BUTTON_Y,
                                                     BT_PAIR_W, BT_BUTTON_H)) {
                                bt_gamepad_pair();
                                ui_touch_latched = true;
                            }
                        }
                        for (uint8_t point = 0; point < point_num && selected_rom == SIZE_MAX; ++point) {
                            if (s_rom_count > ROM_VISIBLE_MAX &&
                                    point_in_rect(points[point].x, points[point].y, 686, 96, 58, 58)) {
                                size_t offset = atomic_load(&s_rom_list_offset);
                                size_t prev = offset > 0
                                              ? offset - ROM_VISIBLE_MAX
                                              : ((s_rom_count - 1) / ROM_VISIBLE_MAX) * ROM_VISIBLE_MAX;
                                atomic_store(&s_rom_list_offset, prev);
                                draw_rom_menu(!atomic_load(&s_rom_scan_done));
                                ui_touch_latched = true;
                                break;
                            }
                            if (s_rom_count > ROM_VISIBLE_MAX &&
                                    point_in_rect(points[point].x, points[point].y, 686, 390, 58, 58)) {
                                size_t offset = atomic_load(&s_rom_list_offset);
                                size_t next = offset + ROM_VISIBLE_MAX < s_rom_count
                                              ? offset + ROM_VISIBLE_MAX
                                              : 0;
                                atomic_store(&s_rom_list_offset, next);
                                draw_rom_menu(!atomic_load(&s_rom_scan_done));
                                ui_touch_latched = true;
                                break;
                            }

                            size_t offset = atomic_load(&s_rom_list_offset);
                            size_t remaining = s_rom_count > offset ? s_rom_count - offset : 0;
                            size_t visible = remaining < ROM_VISIBLE_MAX ? remaining : ROM_VISIBLE_MAX;
                            for (size_t i = 0; i < visible; ++i) {
                                if (point_in_rect(points[point].x, points[point].y, 80, 96 + (int)i * 44, s_lcd_width - 160, 34)) {
                                    selected_rom = offset + i;
                                    break;
                                }
                            }
                        }
                    }
                }
            }
        }

        if (ui_mode == UI_MODE_ROM_SELECT && rom_menu_ready && bt_gamepad_state() != last_bt_state) {
            last_bt_state = bt_gamepad_state();
            draw_rom_menu(!atomic_load(&s_rom_scan_done));
        }

        if (ui_mode == UI_MODE_ROM_SELECT && rom_menu_ready && selected_rom == SIZE_MAX) {
            uint32_t pad = gamepad_buttons();
            if (in_ui_guard) {
                last_pad = pad;
            } else {
                selected_rom = rom_menu_handle_pad(pad, &last_pad, &pad_repeat_at_us, now_us);
            }
        }

        if (ui_mode == UI_MODE_GAME) {
            // Only a new press: the one that closed the menu may still be held.
            uint32_t pad = gamepad_buttons();
            bool pad_menu_pressed = (pad & ~last_pad & USB_PAD_HOME) != 0;
            last_pad = pad;
            if (pad_menu_pressed) {
                menu_pressed = true;
            }
            if (atomic_load(&s_game_scale) < MAX_GBA_SCALE) {
                atomic_store(&s_keys, keys);
                if (keys != last_keys) {
                    draw_changed_buttons(last_keys, keys);
                    last_keys = keys;
                }
            } else {
                atomic_store(&s_keys, 0);
                last_keys = 0;
            }
            if (menu_pressed && last_menu_cmd == EMU_CMD_NONE) {
                atomic_store(&s_menu_cursor, 0);
                atomic_store(&s_menu_cursor_visible, pad_menu_pressed);
                atomic_store(&s_ui_mode, UI_MODE_GAME_MENU);
                audio_codec_set_paused(true);
                atomic_store(&s_keys, 0);
                last_keys = 0;
                draw_game_menu();
                last_menu_cmd = EMU_CMD_NONE;
                ui_touch_latched = true;
            }
        } else if (ui_mode == UI_MODE_GAME_MENU) {
            atomic_store(&s_keys, 0);
            uint32_t pad = gamepad_buttons();
            if (in_ui_guard || menu_closing || menu_cmd != EMU_CMD_NONE) {
                last_pad = pad;
            } else {
                menu_cmd = game_menu_handle_pad(pad, &last_pad, &pad_repeat_at_us, now_us);
            }
            if (menu_cmd != last_menu_cmd) {
                if (menu_cmd != EMU_CMD_NONE) {
                    xQueueOverwrite(s_emu_cmd_queue, &menu_cmd);
                    menu_closing = menu_cmd_leaves_menu(menu_cmd);
                    ui_touch_latched = true;
                }
                last_menu_cmd = menu_cmd;
            }
        } else if (selected_rom != SIZE_MAX && selected_rom != last_rom_index) {
            char selected[ROM_PATH_MAX];
            if (copy_rom_path(selected_rom, selected, sizeof(selected))) {
                xQueueOverwrite(s_rom_queue, selected);
                last_rom_index = selected_rom;
                ui_touch_latched = true;
            }
        } else if (selected_rom == SIZE_MAX) {
            last_rom_index = SIZE_MAX;
        }

        if (!touch_active && !in_ui_guard) {
            ui_touch_latched = false;
        }

        if (menu_cmd == EMU_CMD_NONE && !menu_pressed) {
            last_menu_cmd = EMU_CMD_NONE;
        }

        if (!s_touch_irq_mode) {
            vTaskDelay(pdMS_TO_TICKS(TOUCH_POLL_MS));
        }
    }
}

// Frame pacing to the microsecond. The FreeRTOS tick here is 10 ms, too coarse
// for 16.7 ms frames: vTaskDelay() kept the average right but let single frames
// come 10 ms early or late. A one-shot esp_timer wakes the task instead; the
// task blocks meanwhile, so the wait costs no CPU time.
static SemaphoreHandle_t s_pace_sem;
static esp_timer_handle_t s_pace_timer;

static void pace_timer_cb(void *arg)
{
    (void)arg;
    xSemaphoreGive(s_pace_sem);
}

// Blocks for about delay_us. Returns false if it did not wait.
static bool pace_wait_us(int64_t delay_us)
{
    if (delay_us < 100) {
        return false;
    }
    if (!s_pace_timer) {
        s_pace_sem = xSemaphoreCreateBinary();
        const esp_timer_create_args_t args = {
            .callback = pace_timer_cb,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "pace",
        };
        if (!s_pace_sem || esp_timer_create(&args, &s_pace_timer) != ESP_OK) {
            s_pace_timer = NULL;
            vTaskDelay(pdMS_TO_TICKS((delay_us + 999) / 1000));  // fallback: tick resolution
            return true;
        }
    }
    xSemaphoreTake(s_pace_sem, 0);  // drop a stale wakeup
    if (esp_timer_start_once(s_pace_timer, (uint64_t)delay_us) != ESP_OK) {
        return false;
    }
    xSemaphoreTake(s_pace_sem, portMAX_DELAY);
    return true;
}

static void emu_task(void *arg)
{
    (void)arg;

    update_status_detail("STARTING", "MOUNT SD CARD", "");
    esp_err_t sd_ret = mount_sdcard();
    if (sd_ret != ESP_OK && sd_ret != ESP_ERR_NOT_SUPPORTED) {
        update_status_detail("ERROR", "SD CARD MOUNT FAILED", esp_err_to_name(sd_ret));
        vTaskDelete(NULL);
        return;
    }
    if (sd_ret == ESP_ERR_NOT_SUPPORTED) {
        update_status_detail("ERROR", "SD CARD NOT SUPPORTED", "");
        vTaskDelete(NULL);
        return;
    }
    if (sd_ret == ESP_OK) {
        update_status_detail("STARTING", "LOADING SETTINGS", "");
        load_settings_from_sd();
    }
    if (atomic_load(&s_bluetooth)) {
        bt_gamepad_set_enabled(true);
    }

    while (true) {
        while (!atomic_load(&s_rom_scan_done)) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        bool reuse_rom_list = atomic_load(&s_rom_list_initialized) && atomic_load(&s_rom_scan_success);
        atomic_store(&s_rom_menu_ready, false);
        atomic_store(&s_ui_mode, UI_MODE_ROM_SELECT);
        atomic_store(&s_keys, 0);
        s_game_running = false;
        emu_cmd_t stale_cmd;
        while (xQueueReceive(s_emu_cmd_queue, &stale_cmd, 0) == pdTRUE) {
        }
        xQueueReset(s_rom_queue);
        if (reuse_rom_list) {
            rom_menu_preselect_last();
            atomic_store(&s_rom_menu_ready, true);
            draw_rom_menu(false);
        } else {
            atomic_store(&s_rom_scan_done, false);
            atomic_store(&s_rom_scan_success, false);
            atomic_store(&s_rom_scan_retry, false);
            atomic_store(&s_rom_list_offset, 0);
            ui_lock();
            atomic_store(&s_rom_count, 0);
            ui_unlock();
            update_status_detail("STARTING", "LOADING ROM INDEX", ROM_DIR);
            if (xTaskCreatePinnedToCore(rom_scan_task, "romscan", ROM_SCAN_TASK_STACK, NULL,
                                        ROM_SCAN_TASK_PRIORITY, NULL, ROM_SCAN_TASK_CORE) != pdPASS) {
                ESP_LOGW(TAG, "Could not create ROM scan task; scanning synchronously");
                run_rom_scan();
            }
        }
        char rom_path[ROM_PATH_MAX];
        while (true) {
            if (atomic_exchange(&s_save_settings, false)) {
                save_settings_to_sd();
            }

            // If the scan failed, wait for a retry request instead of blocking forever.
            if (atomic_load(&s_rom_scan_done) && !atomic_load(&s_rom_scan_success)) {
                if (atomic_exchange(&s_rom_scan_retry, false)) {
                    atomic_store(&s_rom_menu_ready, false);
                    atomic_store(&s_rom_scan_done, false);
                    atomic_store(&s_rom_scan_success, false);
                    atomic_store(&s_rom_list_initialized, false);
                    atomic_store(&s_rom_list_offset, 0);
                    ui_lock();
                    atomic_store(&s_rom_count, 0);
                    ui_unlock();
                    update_status_detail("STARTING", "LOADING ROM INDEX", ROM_DIR);
                    if (xTaskCreatePinnedToCore(rom_scan_task, "romscan", ROM_SCAN_TASK_STACK, NULL,
                                                ROM_SCAN_TASK_PRIORITY, NULL, ROM_SCAN_TASK_CORE) != pdPASS) {
                        ESP_LOGW(TAG, "Could not create ROM scan task; scanning synchronously");
                        run_rom_scan();
                    }
                    // Let the scan progress redraw the menu.
                }
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }

            if (xQueueReceive(s_rom_queue, rom_path, pdMS_TO_TICKS(50)) == pdTRUE) {
                break;
            }
        }
        // Do not load or run a game while the background scan/cache write is active.
        while (!atomic_load(&s_rom_scan_done)) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        atomic_store(&s_rom_menu_ready, false);

        ui_lock();
        clear_screen(RGB565(8, 12, 16));
        ui_unlock();
        ESP_LOGI(TAG, "Loading ROM: %s", path_basename(rom_path));
        make_state_path(rom_path, s_state_path, sizeof(s_state_path));
        atomic_store(&s_state_slot, 0);

        struct mCore *core = GBACoreCreate();
        if (core) {
            // Idle loop optimisation lets mGBA detect tight wait-for-interrupt
            // spins in game code and skip the emulator forward instead of
            // burning RISC-V cycles on them. Pokemon and similar games can
            // sit in idle loops 30-50% of the time, so this is by far the
            // biggest single emu-speed knob.
            mCoreConfigSetDefaultValue(&core->config, "idleOptimization", "detect");
        }
        if (!core || !core->init || !core->setVideoBuffer || !core->reset ||
                !core->runFrame || !core->setKeys || !core->deinit || !core->init(core)) {
            update_status("mGBA core init failed");
            if (core && core->deinit) {
                core->deinit(core);
            }
            continue;
        }
        ESP_LOGI(TAG, "mGBA core initialized");

        apply_runtime_options(core);
        core->opts.mute = !atomic_load(&s_audio_enabled);
        core->opts.volume = atomic_load(&s_audio_enabled) ? mgba_volume_from_percent(atomic_load(&s_audio_volume)) : 0;
        core->reloadConfigOption(core, NULL, NULL);
        core->setVideoBuffer(core, s_active_framebuffer, GBA_WIDTH);
        memset(&s_audio_stream, 0, sizeof(s_audio_stream));
        s_audio_stream.stream.audioRateChanged = audio_rate_changed;
        s_audio_stream.stream.postAudioBuffer = audio_post_buffer;
        atomic_store(&s_audio_source_rate, AUDIO_CORE_SAMPLE_RATE);
        atomic_store(&s_audio_paused, false);
        core->setAudioBufferSize(core, AUDIO_BUFFER_SAMPLES);
        core->setAVStream(core, &s_audio_stream.stream);
        clear_audio_queue();
        if (atomic_load(&s_audio_enabled)) {
            audio_codec_set_enabled(true);
        }

        // Optional: real GBA BIOS at /sdcard/bios/gba_bios.bin (16 KiB). Falls back
        // to mGBA's HLE BIOS if missing — most games run fine on HLE, but
        // some (e.g. RNG-sensitive Pokemon sequences) behave more accurately
        // with the real BIOS and avoid `Stub opcode` warnings.
        struct VFile *bios_vf = VFileOpen(BIOS_PATH, O_RDONLY);
        if (bios_vf) {
            if (core->loadBIOS && core->loadBIOS(core, bios_vf, 0)) {
                ESP_LOGI(TAG, "Real GBA BIOS loaded");
            } else {
                ESP_LOGW(TAG, "BIOS rejected (wrong size/checksum); using HLE");
                bios_vf->close(bios_vf);
            }
        } else {
            ESP_LOGI(TAG, "No " BIOS_PATH "; using HLE BIOS");
        }

        struct VFile *rom = load_rom_vfile(rom_path);
        if (!rom || !core->loadROM(core, rom)) {
            if (rom) {
                rom->close(rom);
            }
            update_status("ROM load failed");
            audio_codec_set_enabled(false);
            core->deinit(core);
            continue;
        }
        ESP_LOGI(TAG, "ROM loaded");

        // Persistent battery-backed save: <ROM>.sav on the SD card. mGBA opens
        // it as read+write; if it doesn't exist it gets created on first write.
        char save_path[STATE_PATH_MAX];
        make_save_path(s_loaded_rom_path[0] ? s_loaded_rom_path : rom_path, save_path, sizeof(save_path));
        struct VFile *save_vf = VFileOpen(save_path, O_RDWR | O_CREAT);
        if (save_vf && core->loadSave) {
            if (!core->loadSave(core, save_vf)) {
                ESP_LOGW(TAG, "Load save rejected: %s", save_path);
                save_vf->close(save_vf);
            }
        } else if (!save_vf) {
            ESP_LOGW(TAG, "Could not open save file: %s", save_path);
        }

        // RTC for games like Pokemon Emerald that have a cart RTC.
        mCoreSetRTC(core, &s_rtc_source);

        core->reset(core);
        if (GBACoreUsesThreadRenderer(core)) {
            // The backend keeps drawing into s_active_framebuffer; show the other one
            // until the first finished frame arrives.
            xSemaphoreTake(s_frame_lock, portMAX_DELAY);
            s_render_framebuffer = (s_active_framebuffer == s_framebuffers[0]) ? s_framebuffers[1] : s_framebuffers[0];
            s_thread_frames_core = core;
            xSemaphoreGive(s_frame_lock);
            ESP_LOGW(TAG, "GBA renderer draws on core 1");
        }
        s_game_running = true;
        atomic_store(&s_ui_mode, UI_MODE_GAME);
        // Remember it for the ROM menu. After a ZIP is unpacked, its list entry
        // becomes the unpacked ROM, the path that was loaded.
        const char *played = s_loaded_rom_path[0] ? s_loaded_rom_path : rom_path;
        if (strcmp(s_last_rom_path, played) != 0) {
            strlcpy(s_last_rom_path, played, sizeof(s_last_rom_path));
            save_settings_to_sd();
        }
        redraw_game_screen();
        ESP_LOGW(TAG, "GBA core running: %s", path_basename(s_loaded_rom_path[0] ? s_loaded_rom_path : rom_path));

        // The GBA shows 59.73 frames per second (280896 cycles at 16.78 MHz),
        // not 60: pacing to that rate also matches the sound the game makes.
        const int64_t frame_us = GBA_FRAME_US;
        uint32_t frame_count = 0;
        uint32_t frames_this_second = 0;
        // Performance log: average emulation time per frame (independent of pacing).
        int64_t perf_run_us = 0;
        uint32_t perf_frames = 0;
        uint64_t perf_busy0 = g_gba_thread_busy_us, perf_wait0 = g_gba_thread_wait_us;
        uint8_t perf_seconds = 0;
        // Benchmark (console command "bench"): the first frames after the start
        // are the same work every time when no key reaches the game, so this
        // compares builds exactly.
        const uint32_t bench_target = profiler_bench_take();
        int64_t bench_run_us = 0;
        uint32_t bench_frames = 0;
        bool bench_keys = false;
        uint8_t requested_frameskip = atomic_load(&s_frameskip);
        uint8_t effective_frameskip = requested_frameskip;
        uint8_t auto_fskip_stable_seconds = 0;
        uint32_t display_interval = ((uint32_t)effective_frameskip + 1) * DISPLAY_FRAME_DIV;
        uint32_t display_countdown = display_interval;
        int64_t fps_time = esp_timer_get_time();
        int64_t next_frame = fps_time;
        int64_t last_idle_yield = fps_time;
        int64_t real_time_us = fps_time;  // MAX speed: when the console would begin the next frame
        uint32_t frames_since_picture = 0;
        bool picture_pending = false;
        bool return_to_rom_menu = false;
        mColor *last_video_buffer = NULL;
        uint32_t last_emu_keys = UINT32_MAX;
        bool audio_menu_paused = false;
        bool left_menu = false;
        uint32_t pad_ignored = 0;  // held since the menu, where they chose a button

        while (!return_to_rom_menu) {
            emu_cmd_t cmd = EMU_CMD_NONE;
            while (xQueueReceive(s_emu_cmd_queue, &cmd, 0) == pdTRUE) {
                switch (cmd) {
                case EMU_CMD_RESUME:
                    atomic_store(&s_ui_mode, UI_MODE_GAME);
                    audio_codec_set_paused(false);
                    audio_menu_paused = false;
                    core->opts.mute = !atomic_load(&s_audio_enabled);
                    apply_audio_volume(core);
                    frames_this_second = 0;
                    fps_time = esp_timer_get_time();
                    next_frame = fps_time;
                    redraw_game_screen();
                    break;
                case EMU_CMD_SAVE_STATE:
                {
                    char path[STATE_PATH_MAX];
                    make_state_slot_path(atomic_load(&s_state_slot), path, sizeof(path));
                    save_state_file(core, path);
                    atomic_store(&s_ui_mode, UI_MODE_GAME);
                    audio_codec_set_paused(false);
                    audio_menu_paused = false;
                    core->opts.mute = !atomic_load(&s_audio_enabled);
                    apply_audio_volume(core);
                    frames_this_second = 0;
                    fps_time = esp_timer_get_time();
                    next_frame = fps_time;
                    redraw_game_screen();
                    break;
                }
                case EMU_CMD_LOAD_STATE:
                {
                    char path[STATE_PATH_MAX];
                    make_state_slot_path(atomic_load(&s_state_slot), path, sizeof(path));
                    load_state_file(core, path);
                    atomic_store(&s_ui_mode, UI_MODE_GAME);
                    audio_codec_set_paused(false);
                    audio_menu_paused = false;
                    core->opts.mute = !atomic_load(&s_audio_enabled);
                    apply_audio_volume(core);
                    frames_this_second = 0;
                    fps_time = esp_timer_get_time();
                    next_frame = fps_time;
                    redraw_game_screen();
                    break;
                }
                case EMU_CMD_DELETE_STATE:
                {
                    char path[STATE_PATH_MAX];
                    make_state_slot_path(atomic_load(&s_state_slot), path, sizeof(path));
                    delete_state_file(path);
                    draw_game_menu();
                    break;
                }
                case EMU_CMD_SLOT_PREV:
                case EMU_CMD_SLOT_NEXT:
                {
                    uint8_t slot = atomic_load(&s_state_slot);
                    slot += cmd == EMU_CMD_SLOT_NEXT ? 1 : STATE_SLOT_COUNT - 1;
                    atomic_store(&s_state_slot, (uint8_t)(slot % STATE_SLOT_COUNT));
                    draw_game_menu();
                    break;
                }
                case EMU_CMD_TOGGLE_FAST:
                    atomic_store(&s_fast_forward, !atomic_load(&s_fast_forward));
                    save_settings_to_sd();
                    draw_game_menu();
                    break;
                case EMU_CMD_TOGGLE_AUDIO:
                    atomic_store(&s_audio_enabled, !atomic_load(&s_audio_enabled));
                    audio_codec_set_enabled(atomic_load(&s_audio_enabled));
                    core->opts.mute = !atomic_load(&s_audio_enabled) || atomic_load(&s_audio_paused);
                    apply_audio_volume(core);
                    save_settings_to_sd();
                    draw_game_menu();
                    break;
                case EMU_CMD_VOLUME_DOWN:
                {
                    uint8_t volume = atomic_load(&s_audio_volume);
                    atomic_store(&s_audio_volume, volume > 10 ? volume - 10 : 0);
                    apply_audio_volume(core);
                    save_settings_to_sd();
                    draw_game_menu();
                    break;
                }
                case EMU_CMD_VOLUME_UP:
                {
                    uint8_t volume = atomic_load(&s_audio_volume);
                    atomic_store(&s_audio_volume, volume < 90 ? volume + 10 : 100);
                    apply_audio_volume(core);
                    save_settings_to_sd();
                    draw_game_menu();
                    break;
                }
                case EMU_CMD_CYCLE_FRAMESKIP:
                {
                    uint8_t frameskip = atomic_load(&s_frameskip);
                    atomic_store(&s_frameskip, (uint8_t)((frameskip + 1) % (MAX_FRAMESKIP + 1)));
                    requested_frameskip = atomic_load(&s_frameskip);
                    effective_frameskip = requested_frameskip;
                    auto_fskip_stable_seconds = 0;
                    display_interval = ((uint32_t)effective_frameskip + 1) * DISPLAY_FRAME_DIV;
                    display_countdown = display_interval;
                    apply_runtime_options(core);
                    apply_effective_frameskip(core, effective_frameskip);
                    save_settings_to_sd();
                    draw_game_menu();
                    break;
                }
                case EMU_CMD_TOGGLE_SKIP_BIOS:
                    atomic_store(&s_skip_bios, !atomic_load(&s_skip_bios));
                    apply_runtime_options(core);
                    save_settings_to_sd();
                    draw_game_menu();
                    break;
                case EMU_CMD_TOGGLE_AUDIO_SYNC:
                    atomic_store(&s_audio_sync, !atomic_load(&s_audio_sync));
                    apply_runtime_options(core);
                    save_settings_to_sd();
                    draw_game_menu();
                    break;
                case EMU_CMD_TOGGLE_VIDEO_SYNC:
                    atomic_store(&s_video_sync, !atomic_load(&s_video_sync));
                    apply_runtime_options(core);
                    save_settings_to_sd();
                    draw_game_menu();
                    break;
                case EMU_CMD_TOGGLE_SHOW_FPS:
                    atomic_store(&s_show_fps, !atomic_load(&s_show_fps));
                    save_settings_to_sd();
                    if (!atomic_load(&s_show_fps)) {
                        ui_lock();
                        fill_rect(650, 72, 132, 30, RGB565(8, 12, 16));
                        flush_lcd_rect(650, 72, 132, 30);
                        ui_unlock();
                    }
                    draw_game_menu();
                    break;
                case EMU_CMD_TOGGLE_SCALE_LINEAR:
                    atomic_store(&s_scale_linear, !atomic_load(&s_scale_linear));
                    save_settings_to_sd();
                    draw_game_menu();
                    break;
                case EMU_CMD_CYCLE_SCALE:
                {
                    uint8_t scale = atomic_load(&s_game_scale);
                    scale = scale >= MAX_GBA_SCALE ? MIN_GBA_SCALE : (uint8_t)(scale + 1);
                    atomic_store(&s_game_scale, scale);
                    save_settings_to_sd();
                    draw_game_menu();
                    break;
                }
                case EMU_CMD_ROM_MENU:
                    audio_codec_set_paused(true);
                    core->opts.mute = true;
                    apply_audio_volume(core);
                    return_to_rom_menu = true;
                    break;
                default:
                    break;
                }
            }

            if (return_to_rom_menu) {
                break;
            }

            if (atomic_load(&s_ui_mode) == UI_MODE_GAME_MENU) {
                if (!audio_menu_paused) {
                    audio_codec_set_paused(true);
                    core->opts.mute = true;
                    apply_audio_volume(core);
                    audio_menu_paused = true;
                }
                left_menu = true;
                vTaskDelay(pdMS_TO_TICKS(15));
                next_frame = esp_timer_get_time();
                fps_time = next_frame;
                frames_this_second = 0;
                continue;
            }

            if (s_active_framebuffer != last_video_buffer) {
                core->setVideoBuffer(core, s_active_framebuffer, GBA_WIDTH);
                last_video_buffer = s_active_framebuffer;
            }
            uint32_t pad = gamepad_buttons();
            if (left_menu) {
                left_menu = false;
                pad_ignored = PAD_CONFIRM_BUTTONS;
            }
            pad_ignored &= pad;
            uint32_t keys = atomic_load(&s_keys) | map_usb_pad_to_gba_keys(pad & ~pad_ignored);
            if (bench_frames < bench_target) {
                bench_keys |= keys != 0;
                keys = 0; // the benchmark frames run without input, so every run is the same
            }
            if (keys != last_emu_keys) {
                core->setKeys(core, keys);
                last_emu_keys = keys;
            }
            profiler_poll();
            int64_t run_start_us = esp_timer_get_time();
            // MAX speed: as fast as the pictures can be drawn and shown, none is
            // drawn for nothing. Only where that would be slower than the real
            // console, pictures are left out.
            const bool max_speed = atomic_load(&s_fast_forward) && s_thread_frames_core;
            bool draw_this = false;
            if (max_speed) {
                ++frames_since_picture;
                int64_t behind_us = run_start_us - real_time_us;
                if (behind_us > 100000) { // a pause
                    real_time_us = run_start_us;
                    behind_us = 0;
                }
                draw_this = frames_since_picture >= display_interval &&
                            (behind_us < frame_us || frames_since_picture > MAX_FRAMESKIP);
                real_time_us = (behind_us < 0 ? run_start_us : real_time_us) + frame_us;
                GBACoreDrawNextFrame(core, draw_this);
            }
            core->runFrame(core);
            int64_t run_us = esp_timer_get_time() - run_start_us;
            perf_run_us += run_us;
            ++perf_frames;
            if (bench_frames < bench_target) {
                bench_run_us += run_us;
                if (++bench_frames == bench_target) {
                    ESP_LOGW(TAG, "GBA bench: first %u frames took %.1f ms emulation (%.3f ms per frame)%s",
                             (unsigned)bench_target, (double)bench_run_us / 1000.0,
                             (double)bench_run_us / 1000.0 / bench_target,
                             bench_keys ? ", keys ignored" : "");
                }
            }
            ++frame_count;
            ++frames_this_second;
            if (max_speed) {
                if (draw_this) {
                    picture_pending = true;
                    frames_since_picture = 0;
                }
                // Core 1 has the time of the frames that aren't drawn
                if (picture_pending && frames_since_picture + 1 >= display_interval) {
                    show_finished_frame();
                    picture_pending = false;
                }
                display_countdown = display_interval;
            } else if (--display_countdown == 0) {
                request_render_frame();
                display_countdown = display_interval;
            }

            int64_t now = esp_timer_get_time();
            if (now - fps_time >= 1000000) {
                int64_t fps_window_us = now - fps_time;
                float fps = (float)frames_this_second * 1000000.0f / (float)fps_window_us;
#if AUTO_FRAMESKIP
                if (!atomic_load(&s_fast_forward)) {
                    requested_frameskip = atomic_load(&s_frameskip);
                    uint8_t new_frameskip = effective_frameskip;
                    if (fps < AUTO_FSKIP_DOWN_FPS && effective_frameskip < MAX_FRAMESKIP) {
                        new_frameskip = effective_frameskip + 1;
                        auto_fskip_stable_seconds = 0;
                    } else if (fps > AUTO_FSKIP_UP_FPS && effective_frameskip > requested_frameskip) {
                        if (++auto_fskip_stable_seconds >= 3) {
                            new_frameskip = effective_frameskip - 1;
                            auto_fskip_stable_seconds = 0;
                        }
                    } else if (fps < AUTO_FSKIP_UP_FPS) {
                        auto_fskip_stable_seconds = 0;
                    }

                    if (new_frameskip != effective_frameskip) {
                        effective_frameskip = new_frameskip;
                        display_interval = ((uint32_t)effective_frameskip + 1) * DISPLAY_FRAME_DIV;
                        if (display_countdown > display_interval) {
                            display_countdown = display_interval;
                        }
                        apply_effective_frameskip(core, effective_frameskip);
                        ESP_LOGI(TAG, "Auto frameskip: requested=%u effective=%u fps=%.1f",
                                 (unsigned)requested_frameskip, (unsigned)effective_frameskip, (double)fps);
                    }
                }
#endif
                if (atomic_load(&s_show_fps)) {
                    draw_fps(fps);
                }
                if (++perf_seconds >= 10 && perf_frames) {
                    ESP_LOGW(TAG, "GBA perf: %.2f ms emulation per frame (%.2f ms waiting for core 1, "
                             "core 1 drawing %.2f ms), %.1f fps, frameskip %u",
                             (double)perf_run_us / 1000.0 / perf_frames,
                             (double)(g_gba_thread_wait_us - perf_wait0) / 1000.0 / perf_frames,
                             (double)(g_gba_thread_busy_us - perf_busy0) / 1000.0 / perf_frames,
                             (double)fps, (unsigned)effective_frameskip);
                    perf_busy0 = g_gba_thread_busy_us;
                    perf_wait0 = g_gba_thread_wait_us;
                    perf_run_us = 0;
                    perf_frames = 0;
                    perf_seconds = 0;
                }
                frames_this_second = 0;
                fps_time = now;
            }

            bool yielded_to_idle = false;
            if (!atomic_load(&s_fast_forward)) {
                next_frame += frame_us;
                int64_t delay_us = next_frame - esp_timer_get_time();
                if (delay_us > 0) {
                    yielded_to_idle = pace_wait_us(delay_us);
                } else {
                    next_frame = esp_timer_get_time();
                    if ((frame_count & 0x0f) == 0) {
                        taskYIELD();
                    }
                }
            } else {
                next_frame = esp_timer_get_time();
                taskYIELD();
            }

            if (yielded_to_idle) {
                last_idle_yield = esp_timer_get_time();
            } else if (now - last_idle_yield >= 500000) {
                // Ensure IDLE0 runs periodically at 100 Hz tick rate to feed the task WDT.
                vTaskDelay(1);
                last_idle_yield = esp_timer_get_time();
                next_frame = last_idle_yield;
            }
        }

        s_game_running = false;
        atomic_store(&s_rom_menu_ready, false);
        atomic_store(&s_ui_mode, UI_MODE_ROM_SELECT);
        atomic_store(&s_keys, 0);
        audio_codec_set_enabled(false);
        clear_audio_queue();
        if (s_thread_frames_core) {
            // The renderer's frames go with the core: keep the last one in our own buffer.
            xSemaphoreTake(s_frame_lock, portMAX_DELAY);
            mColor *own = (s_active_framebuffer == s_framebuffers[0]) ? s_framebuffers[1] : s_framebuffers[0];
            if (s_render_framebuffer != own) {
                memcpy(own, s_render_framebuffer, GBA_WIDTH * GBA_HEIGHT * sizeof(mColor));
                s_render_framebuffer = own;
            }
            s_thread_frames_core = NULL;
            xSemaphoreGive(s_frame_lock);
        }
        core->deinit(core);
        release_rom_buffer();
    }
}

typedef struct {
    esp_err_t (*fn)(void);
    esp_err_t ret;
    SemaphoreHandle_t done;
} core1_call_t;

static void core1_call_task(void *arg)
{
    core1_call_t *call = (core1_call_t *)arg;
    call->ret = call->fn();
    xSemaphoreGive(call->done);
    vTaskDelete(NULL);
}

// Runs a driver setup on core 1 and waits for it: ESP-IDF allocates a driver's
// interrupt on the core that installs it, and core 0 belongs to the emulator.
static esp_err_t run_on_core1(esp_err_t (*fn)(void))
{
    core1_call_t call = { .fn = fn, .ret = ESP_FAIL, .done = xSemaphoreCreateBinary() };
    if (!call.done) {
        return fn();
    }
    if (xTaskCreatePinnedToCore(core1_call_task, "core1_init", 8192, &call, 5, NULL, 1) != pdPASS) {
        vSemaphoreDelete(call.done);
        return fn();
    }
    xSemaphoreTake(call.done, portMAX_DELAY);
    vSemaphoreDelete(call.done);
    return call.ret;
}

static esp_err_t usb_gamepad_init_esp_err(void)
{
    return usb_gamepad_init() ? ESP_OK : ESP_FAIL;
}

void app_main(void)
{
    // The heap that SPIRAM_MALLOC_RESERVE_INTERNAL adds starts with a minimum of 0,
    // so min_free in the memory log would be 80 KB too low.
    heap_caps_monitor_local_minimum_free_size_start();

    atomic_store(&s_rom_scan_done, true);
    atomic_store(&s_rom_scan_success, false);
    atomic_store(&s_rom_scan_retry, false);
    atomic_store(&s_audio_volume, 80);
    atomic_store(&s_audio_source_rate, AUDIO_CORE_SAMPLE_RATE);
    atomic_store(&s_audio_paused, false);
    atomic_store(&s_fast_forward, false);
    atomic_store(&s_audio_enabled, false);
    atomic_store(&s_frameskip, DEFAULT_FRAMESKIP);
    atomic_store(&s_skip_bios, true);
    atomic_store(&s_audio_sync, false);
    atomic_store(&s_video_sync, false);
    atomic_store(&s_show_fps, false);
    atomic_store(&s_bluetooth, false);
    atomic_store(&s_scale_linear, true);
    atomic_store(&s_game_scale, DEFAULT_GBA_SCALE);

    s_ui_lock = xSemaphoreCreateMutex();
    if (!s_ui_lock) {
        ESP_LOGE(TAG, "Failed to create UI lock");
        return;
    }

    s_rom_queue = xQueueCreate(1, ROM_PATH_MAX);
    if (!s_rom_queue) {
        ESP_LOGE(TAG, "Failed to create ROM queue");
        return;
    }
    s_emu_cmd_queue = xQueueCreate(1, sizeof(emu_cmd_t));
    if (!s_emu_cmd_queue) {
        ESP_LOGE(TAG, "Failed to create emulator command queue");
        return;
    }
    s_frame_lock = xSemaphoreCreateMutex();
    if (!s_frame_lock) {
        ESP_LOGE(TAG, "Failed to create frame lock");
        return;
    }
    s_ppa_done_sem = xSemaphoreCreateBinary();
    if (!s_ppa_done_sem) {
        ESP_LOGE(TAG, "Failed to create PPA done semaphore");
        return;
    }
    s_audio_ringbuf = xRingbufferCreate(AUDIO_CHUNK_SAMPLES * 2 * sizeof(int16_t) * AUDIO_RING_CHUNKS,
                                        RINGBUF_TYPE_NOSPLIT);
    if (!s_audio_ringbuf) {
        ESP_LOGE(TAG, "Failed to create audio ring buffer");
        return;
    }
    audio_resampler_reset(AUDIO_CORE_SAMPLE_RATE);

    // Frame buffers go to PSRAM on purpose: each is 150 KiB and there's not
    // enough INTERNAL DRAM left for them PLUS GBA EWRAM (288 KiB) + struct GBA
    // (~120 KiB with VRAM). EWRAM is hit millions of times per second by ARM
    // emulation and absolutely must stay in INTERNAL SRAM. Scanline renderer
    // writes to the framebuffer are sequential streams that the L1/L2 cache
    // handles well in PSRAM, and PPA reads from PSRAM equally fast either way.
    for (size_t i = 0; i < 2; ++i) {
        s_framebuffers[i] = aligned_calloc_caps(FRAMEBUFFER_ALIGN, GBA_WIDTH * GBA_HEIGHT, sizeof(mColor),
                                                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_framebuffers[i]) {
            s_framebuffers[i] = aligned_calloc_caps(FRAMEBUFFER_ALIGN, GBA_WIDTH * GBA_HEIGHT, sizeof(mColor),
                                                    MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        }
        if (!s_framebuffers[i]) {
            s_framebuffers[i] = aligned_calloc_caps(FRAMEBUFFER_ALIGN, GBA_WIDTH * GBA_HEIGHT, sizeof(mColor),
                                                    MALLOC_CAP_8BIT);
        }
        if (!s_framebuffers[i]) {
            ESP_LOGE(TAG, "Failed to allocate framebuffer %u", (unsigned)i);
            return;
        }
    }
    s_active_framebuffer = s_framebuffers[0];
    s_render_framebuffer = s_framebuffers[0];
    log_memory_usage();

    // Board manager (display, touch, audio codec), USB: their interrupts on core 1.
    esp_err_t ret = run_on_core1(init_board_display_touch);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Display/touch initialization failed: %s", esp_err_to_name(ret));
        return;
    }
    update_status_detail("STARTING", "DISPLAY READY", "");
    ret = run_on_core1(init_board_audio);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Audio codec disabled: %s", esp_err_to_name(ret));
        s_audio_codec = NULL;
        atomic_store(&s_audio_enabled, false);
        update_status_detail("STARTING", "AUDIO DISABLED", esp_err_to_name(ret));
    } else {
        update_status_detail("STARTING", "AUDIO READY", "");
    }

    if (xTaskCreatePinnedToCore(touch_task, "touch", TOUCH_TASK_STACK, NULL, TOUCH_TASK_PRIORITY,
                                &s_touch_task_handle, TOUCH_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create touch task");
        return;
    }
    init_touch_interrupt();

    if (xTaskCreatePinnedToCore(render_task, "render", RENDER_TASK_STACK, NULL, RENDER_TASK_PRIORITY,
                                &s_render_task_handle, RENDER_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create render task");
        return;
    }
    if (xTaskCreatePinnedToCore(audio_task, "audio", AUDIO_TASK_STACK, NULL, AUDIO_TASK_PRIORITY,
                                NULL, AUDIO_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create audio task");
        return;
    }

    if (xTaskCreatePinnedToCore(mem_monitor_task, "memmon", MEM_MONITOR_STACK, NULL, MEM_MONITOR_PRIORITY,
                                NULL, MEM_MONITOR_CORE) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create memory monitor task");
        return;
    }

    if (xTaskCreatePinnedToCore(emu_task, "mgba", EMU_TASK_STACK, NULL, EMU_TASK_PRIORITY,
                                NULL, EMU_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create mGBA task");
        return;
    }

    profiler_console_start();
    if (run_on_core1(usb_gamepad_init_esp_err) != ESP_OK) {
        ESP_LOGW(TAG, "USB gamepad host init failed; touch controls remain active");
    }
}
