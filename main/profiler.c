// Sampling profiler and serial console, see profiler.h. After the one in
// Adafruit Retro Metro's benchmark build.

#include "profiler.h"
#include "bt_gamepad.h"

#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gptimer.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#define PROF_PERIOD_US 97  // not a divisor of common periods
#define PROF_BUCKET_SHIFT 4
#define PROF_MIN_REPORT 3  // buckets with fewer samples are left out
#define PROF_CONSOLE_UART CONFIG_ESP_CONSOLE_UART_NUM

static const char *TAG = "profiler";

// Code ranges from the linker scripts.
extern char _iram_text_start[], _iram_text_end[];
extern char _text_start[], _text_end[];

enum {
    PROF_IDLE,
    PROF_REQUESTED,
    PROF_RUNNING,
    PROF_DONE,
};

static _Atomic int s_state = PROF_IDLE;
static _Atomic uint32_t s_request_seconds;

#define PROF_BENCH_DEFAULT_FRAMES 1500
#define PROF_BENCH_MAX_FRAMES 100000
static _Atomic uint32_t s_bench_frames;  // armed by the bench command, taken at the next game start
static int64_t s_end_us;

static uint16_t *s_buckets;
static uint32_t s_iram_lo, s_iram_buckets, s_ext_lo, s_ext_buckets;
static gptimer_handle_t s_timer;
static TaskHandle_t s_target;
static volatile uint32_t s_samples_target, s_samples_other, s_samples_unknown;

static bool IRAM_ATTR prof_tick(gptimer_handle_t timer, const gptimer_alarm_event_data_t *event, void *arg)
{
    (void)timer;
    (void)event;
    (void)arg;
    TaskHandle_t t = xTaskGetCurrentTaskHandle();
    if (t != s_target) {
        ++s_samples_other;
        return false;
    }
    ++s_samples_target;
    // The interrupted task's saved frame starts with its PC (mepc).
    uint32_t pc = **(uint32_t **)t;
    uint32_t i = (pc - s_iram_lo) >> PROF_BUCKET_SHIFT;
    if (pc >= s_iram_lo && i < s_iram_buckets) {
        if (s_buckets[i] != UINT16_MAX) {
            ++s_buckets[i];
        }
        return false;
    }
    i = (pc - s_ext_lo) >> PROF_BUCKET_SHIFT;
    if (pc >= s_ext_lo && i < s_ext_buckets) {
        i += s_iram_buckets;
        if (s_buckets[i] != UINT16_MAX) {
            ++s_buckets[i];
        }
        return false;
    }
    ++s_samples_unknown;
    return false;
}

static bool prof_setup(void)
{
    if (s_timer) {
        return true;
    }
    s_iram_lo = (uint32_t)_iram_text_start & ~((1u << PROF_BUCKET_SHIFT) - 1);
    s_iram_buckets = (((uint32_t)_iram_text_end - s_iram_lo) >> PROF_BUCKET_SHIFT) + 1;
    s_ext_lo = (uint32_t)_text_start & ~((1u << PROF_BUCKET_SHIFT) - 1);
    s_ext_buckets = (((uint32_t)_text_end - s_ext_lo) >> PROF_BUCKET_SHIFT) + 1;
    s_buckets = heap_caps_calloc(s_iram_buckets + s_ext_buckets, sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    if (!s_buckets) {
        ESP_LOGE(TAG, "no memory for %u buckets", (unsigned)(s_iram_buckets + s_ext_buckets));
        return false;
    }

    gptimer_config_t cfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    gptimer_alarm_config_t alarm = {
        .alarm_count = PROF_PERIOD_US,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    gptimer_event_callbacks_t callbacks = {
        .on_alarm = prof_tick,
    };
    // The interrupt is allocated on this core (the emulator's).
    if (gptimer_new_timer(&cfg, &s_timer) != ESP_OK ||
            gptimer_register_event_callbacks(s_timer, &callbacks, NULL) != ESP_OK ||
            gptimer_set_alarm_action(s_timer, &alarm) != ESP_OK ||
            gptimer_enable(s_timer) != ESP_OK) {
        ESP_LOGE(TAG, "no timer");
        if (s_timer) {
            gptimer_del_timer(s_timer);
            s_timer = NULL;
        }
        heap_caps_free(s_buckets);
        s_buckets = NULL;
        return false;
    }
    return true;
}

void profiler_poll(void)
{
    int state = atomic_load(&s_state);
    if (state == PROF_REQUESTED) {
        if (!prof_setup()) {
            atomic_store(&s_state, PROF_IDLE);
            return;
        }
        memset(s_buckets, 0, (s_iram_buckets + s_ext_buckets) * sizeof(uint16_t));
        s_samples_target = s_samples_other = s_samples_unknown = 0;
        s_target = xTaskGetCurrentTaskHandle();
        s_end_us = esp_timer_get_time() + (int64_t)atomic_load(&s_request_seconds) * 1000000;
        if (gptimer_start(s_timer) != ESP_OK) {
            atomic_store(&s_state, PROF_IDLE);
            return;
        }
        printf("PROF started on core %d for %u s\n", xPortGetCoreID(), (unsigned)atomic_load(&s_request_seconds));
        atomic_store(&s_state, PROF_RUNNING);
    } else if (state == PROF_RUNNING && esp_timer_get_time() >= s_end_us) {
        gptimer_stop(s_timer);
        atomic_store(&s_state, PROF_DONE);  // the console task prints it
    }
}

static void prof_report(void)
{
    printf("BH total %u emulator %u other-tasks %u outside-code %u period-us %u\n",
           (unsigned)(s_samples_target + s_samples_other), (unsigned)s_samples_target,
           (unsigned)s_samples_other, (unsigned)s_samples_unknown, (unsigned)PROF_PERIOD_US);
    uint32_t n = s_iram_buckets + s_ext_buckets;
    for (uint32_t i = 0; i < n; ++i) {
        if (s_buckets[i] < PROF_MIN_REPORT) {
            continue;
        }
        uint32_t addr = i < s_iram_buckets ? s_iram_lo + (i << PROF_BUCKET_SHIFT)
                                           : s_ext_lo + ((i - s_iram_buckets) << PROF_BUCKET_SHIFT);
        printf("BH %08lx %u\n", (unsigned long)addr, (unsigned)s_buckets[i]);
        if ((i & 63) == 0) {
            vTaskDelay(1);  // let the UART drain
        }
    }
    printf("BH end\n");
}

static void handle_command(char *line)
{
    char *cmd = strtok(line, " \t");
    if (!cmd) {
        return;
    }
    if (strcmp(cmd, "bt") == 0) {
        static const char *const names[] = { "off", "busy", "on", "searching", "connected", "failed" };
        const char *arg = strtok(NULL, " ");
        if (arg && strcmp(arg, "pair") == 0) {
            bt_gamepad_pair();
        } else if (arg) {
            bt_gamepad_set_enabled(strcmp(arg, "on") == 0);
        }
        printf("bluetooth %s, buttons %05lx, internal RAM free %u, largest %u\n", names[bt_gamepad_state()],
               (unsigned long)bt_gamepad_get_buttons(),
               (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
               (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    } else if (strcmp(cmd, "prof") == 0) {
        char *arg = strtok(NULL, " \t");
        unsigned seconds = arg ? (unsigned)strtoul(arg, NULL, 10) : 10;
        if (seconds == 0 || seconds > 120) {
            seconds = 10;
        }
        int expected = PROF_IDLE;
        atomic_store(&s_request_seconds, seconds);
        if (atomic_compare_exchange_strong(&s_state, &expected, PROF_REQUESTED)) {
            printf("PROF requested: %u s, starts with the next emulated frame\n", seconds);
        } else {
            printf("PROF busy\n");
        }
    } else if (strcmp(cmd, "bench") == 0) {
        char *arg = strtok(NULL, " \t");
        long frames = arg ? strtol(arg, NULL, 10) : PROF_BENCH_DEFAULT_FRAMES;
        if (frames < 1 || frames > PROF_BENCH_MAX_FRAMES) {
            frames = PROF_BENCH_DEFAULT_FRAMES;
        }
        atomic_store(&s_bench_frames, (uint32_t)frames);
        printf("BENCH armed: %ld frames from the next game start, keys ignored\n", frames);
    } else if (strcmp(cmd, "intr") == 0) {
        esp_intr_dump(stdout);
    } else if (strcmp(cmd, "help") == 0) {
        printf("commands: prof [seconds] | bench [frames] | intr | bt [on|off|pair] (until restart) | help\n");
    } else {
        printf("unknown command: %s (try help)\n", cmd);
    }
}

static void console_task(void *arg)
{
    (void)arg;
    // Installed here so that its interrupt is on this core (1), not the emulator's.
    if (!uart_is_driver_installed(PROF_CONSOLE_UART) &&
            uart_driver_install(PROF_CONSOLE_UART, 256, 0, 0, NULL, 0) != ESP_OK) {
        ESP_LOGW(TAG, "console UART driver not installed; no serial commands");
        vTaskDelete(NULL);
        return;
    }
    char line[64];
    size_t len = 0;
    for (;;) {
        if (atomic_load(&s_state) == PROF_DONE) {
            prof_report();
            atomic_store(&s_state, PROF_IDLE);
        }
        uint8_t ch;
        if (uart_read_bytes(PROF_CONSOLE_UART, &ch, 1, pdMS_TO_TICKS(200)) != 1) {
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (len) {
                line[len] = '\0';
                handle_command(line);
                len = 0;
            }
        } else if (len + 1 < sizeof(line)) {
            line[len++] = (char)ch;
        }
    }
}

uint32_t profiler_bench_take(void)
{
    return atomic_exchange(&s_bench_frames, 0);
}

void profiler_console_start(void)
{
    xTaskCreatePinnedToCore(console_task, "console", 3072, NULL, 2, NULL, 1);
}
