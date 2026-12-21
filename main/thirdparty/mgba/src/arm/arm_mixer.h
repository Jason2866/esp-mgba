/* Copyright (c) 2026
 * Native RISC-V version of the MP2K sound mixer's sample loop, the hottest
 * code of many GBA games, from Adafruit Retro Metro. The interpreter runs it
 * wherever the guest's IWRAM holds exactly that loop: an ARM branch into the
 * loop sets a hint, the run loop checks it after the instruction.
 * -DMGBA_NO_NATIVE_MIXER leaves it out.
 */
#ifndef ARM_MIXER_H
#define ARM_MIXER_H

#if defined(__riscv) && !defined(MGBA_NO_NATIVE_MIXER)
#define MGBA_NATIVE_MIXER 1
#endif

// struct ARMMixerCtx
#define CTX_CPU 0
#define CTX_WINLO 4
#define CTX_WINLEN 8
#define CTX_WINADJ 12
#define CTX_COST8 16
#define CTX_IWRAM 20
#define CTX_PAGES 24
#define CTX_COST 28
#define CTX_LOAD8 32
#define CTX_LOAD32 36
#define CTX_STORE32 40

// struct ARMCore
#define CPU_CYCLES 72
#define CPU_NEXT_EVENT 76

// where the guest goes on
#define MIXER_EXIT_34 0  // start of the loop, an event is due
#define MIXER_EXIT_38 1  // its second instruction, an event is due
#define MIXER_EXIT_8C 2  // behind the loop: buffer full
#define MIXER_EXIT_EB8 3  // before the loop: the sample has ended

#ifndef __ASSEMBLER__

#include <stdbool.h>
#include <stdint.h>

#define ARM_MIXER_BYTES (22u * 4u)

struct ARMCore;

enum { ARM_MIXER_NONE, ARM_MIXER_AT_34, ARM_MIXER_AT_38 };

#ifdef __cplusplus
extern "C" {
#endif

// For comparisons: off means the interpreter.
extern bool g_arm_mixer_native;

// Set by the ARM B instruction when its target holds the loop's first or
// second word; only a hint, ARMMixerTryRun() checks everything again.
extern uint8_t g_arm_mixer_hint;

// Is the code at `offset` in IWRAM the loop, entered at one of its two branch targets?
unsigned ARMMixerFind(const uint32_t* iwram, uint32_t offset);

// Runs it from there until an event is due or the loop is left.
void ARMMixerRun(struct ARMCore* cpu, unsigned at);

// At an instruction boundary in ARM mode: runs the native loop if the next
// instruction is its start (or its second instruction) and no event is due.
void ARMMixerTryRun(struct ARMCore* cpu);

#ifdef __cplusplus
}
#endif

#endif
#endif

#ifdef MGBA_NATIVE_MIXER
#define ARM_MIXER_BRANCH_HINT(CPU, OFFSET) \
	do { \
		if ((OFFSET) < 0 && ((CPU)->prefetch[0] == 0xE5956000u || (CPU)->prefetch[0] == 0xE009019Eu)) { \
			g_arm_mixer_hint = 1; \
		} \
	} while (0)
#define ARM_MIXER_CHECK(CPU) \
	do { \
		if (__builtin_expect(g_arm_mixer_hint, 0)) { \
			g_arm_mixer_hint = 0; \
			ARMMixerTryRun(CPU); \
		} \
	} while (0)
#else
#define ARM_MIXER_BRANCH_HINT(CPU, OFFSET) ((void)0)
#define ARM_MIXER_CHECK(CPU) ((void)0)
#endif
