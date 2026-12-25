/* Copyright (c) 2026
 * Native code for hot guest loops (arm_mixer.c, arm_bios.c), from Adafruit
 * Retro Metro. The block cache enters it (arm_blockcache.c); this is for builds
 * without that (-DMGBA_DISABLE_BLOCKCACHE), where the interpreter does:
 * an ARM B instruction that goes backwards to the start of a known loop sets
 * a hint, and the ARM run loop then calls ARMNativeTryRun(), which checks
 * mode, pending events and the loop's code before it runs the native version.
 * The first round of a loop is interpreted, the rest runs natively.
 */
#ifndef ARM_NATIVE_H
#define ARM_NATIVE_H

#include "arm_bios.h"
#include "arm_mixer.h"

#if defined(MGBA_DISABLE_BLOCKCACHE) && (defined(MGBA_NATIVE_MIXER) || defined(MGBA_NATIVE_BIOS))
#define MGBA_NATIVE_LOOPS 1
#endif

#ifdef MGBA_NATIVE_LOOPS

#include <stdint.h>

struct ARMCore;

#ifdef __cplusplus
extern "C" {
#endif

// Only a hint: ARMNativeTryRun() checks everything again.
extern uint8_t g_arm_native_hint;

// At an instruction boundary in ARM mode: runs a native loop if the next
// instruction starts one and no event is due.
void ARMNativeTryRun(struct ARMCore* cpu);

#ifdef __cplusplus
}
#endif

#ifdef MGBA_NATIVE_MIXER
#define ARM_NATIVE_MIXER_TARGET(W) \
	((W) == ARM_MIXER_WORD_START || (W) == ARM_MIXER_WORD_INNER || (W) == ARM_MIXER_WORD_FIXED)
#else
#define ARM_NATIVE_MIXER_TARGET(W) 0
#endif
#ifdef MGBA_NATIVE_BIOS
// PC is the target + 4 after the branch: BIOS Div loops at 0x3C8 and 0x3D4.
#define ARM_NATIVE_BIOS_TARGET(PC) ((PC) == 0x3CC || (PC) == 0x3D8)
#else
#define ARM_NATIVE_BIOS_TARGET(PC) 0
#endif

// In _ARMInstructionB, after ARMWritePC().
#define ARM_NATIVE_BRANCH_HINT(CPU, OFFSET) \
	do { \
		if ((OFFSET) < 0 && (ARM_NATIVE_MIXER_TARGET((CPU)->prefetch[0]) || \
		                     ARM_NATIVE_BIOS_TARGET((uint32_t)(CPU)->gprs[ARM_PC]))) { \
			g_arm_native_hint = 1; \
		} \
	} while (0)

// In the ARM run loop, after each instruction.
#define ARM_NATIVE_CHECK(CPU) \
	do { \
		if (__builtin_expect(g_arm_native_hint, 0)) { \
			g_arm_native_hint = 0; \
			ARMNativeTryRun(CPU); \
		} \
	} while (0)

#else
#define ARM_NATIVE_BRANCH_HINT(CPU, OFFSET) ((void)0)
#define ARM_NATIVE_CHECK(CPU) ((void)0)
#endif

#endif
