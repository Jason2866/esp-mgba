#pragma once

// Sampling profiler for the emulator core and a small serial console to drive it.
//
// Commands on the console UART (one per line):
//   prof [seconds]  profile core 0 while a game runs (default 10 s, at most 120 s)
//   bench [frames]  time the first frames of the next game started (default 1500),
//                   with the keys ignored so that every run is the same work
//   intr            print the interrupt allocation table (which core each one is on)
//   help            list the commands
//
// A timer interrupt on core 0 notes every 97 us where the emulator task was,
// in 16-byte buckets of the code in internal RAM and PSRAM. The report is a
// list of "BH <address> <samples>" lines, followed by "BH end"; match the
// addresses with the firmware's symbols (riscv32-esp-elf-nm -S firmware.elf).

#include <stdbool.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#ifdef __cplusplus
extern "C" {
#endif

// Starts the console task (on core 1).
void profiler_console_start(void);

// Called by the emulator task once per frame while a game runs: starts and
// stops a requested profile. The timer interrupt lands on the calling core.
void profiler_poll(void);

// Called by the emulator task when a game starts: the number of frames to
// benchmark if the bench command asked for it (once), otherwise 0.
uint32_t profiler_bench_take(void);

#ifdef __cplusplus
}
#endif
