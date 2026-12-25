/* Copyright (c) 2026
 * Native versions of hot loops in the GBA BIOS (the real one, loaded from the
 * SD card), from Adafruit Retro Metro. The interpreter runs them where the
 * BIOS holds exactly these loops (see arm_blockcache.h); they do what the interpreter does, instruction for instruction, cycle
 * for cycle. -DMGBA_NO_NATIVE_BIOS leaves them out.
 */
#ifndef ARM_BIOS_H
#define ARM_BIOS_H

#if !defined(MGBA_NO_NATIVE_BIOS)
#define MGBA_NATIVE_BIOS 1
#endif

#include <stdbool.h>
#include <stdint.h>

struct ARMCore;

// Values of the block cache's native field; those below 8 are the mixer's.
enum {
	ARM_BIOS_NONE = 0,
	ARM_BIOS_DIV_SHIFT = 8, // Div: shifts the divisor up to the dividend
	ARM_BIOS_DIV_LOOP = 9,  // Div: one quotient bit per round
};

#ifdef __cplusplus
extern "C" {
#endif

// For comparisons: off means the interpreter.
extern bool g_arm_bios_native;

// Is the ARM code at `offset` in the BIOS one of the loops, entered at its start?
unsigned ARMBiosFind(const uint32_t* bios, uint32_t offset);

// Runs it until an event is due or the loop is left.
void ARMBiosRun(struct ARMCore* cpu, unsigned loop);

#ifdef __cplusplus
}
#endif

#endif
