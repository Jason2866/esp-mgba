/* Copyright (c) 2026
 * Native RISC-V versions of the MP2K sound mixer's sample loops (mono, stereo
 * and stereo at the sample's own rate), the hottest code of many GBA games, from
 * Adafruit Retro Metro. The interpreter runs them wherever the guest's IWRAM
 * holds exactly such a loop (see arm_native.h). -DMGBA_NO_NATIVE_MIXER leaves
 * them out.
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
#define CTX_OFFSET2 44
#define CTX_MARGIN 48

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

#define ARM_MIXER_BYTES (28u * 4u) // the longest of the loops

// The words that the loops' backward branches go to: a branch to one of them
// may enter a loop.
#define ARM_MIXER_WORD_START 0xE5956000u // all three: ldr r6, [r5]
#define ARM_MIXER_WORD_INNER 0xE009019Eu // mono, stereo: mul r9, lr, r1
#define ARM_MIXER_WORD_FIXED 0xE0D300D1u // fixed rate: ldrsb r0, [r3], #1

struct ARMCore;

// Which loop, and where it is entered: at its start, or at the target of its
// inner branch, behind the loads of the mixing buffer.
enum {
	ARM_MIXER_NONE,
	ARM_MIXER_AT_34,
	ARM_MIXER_AT_38,
	ARM_MIXER_STEREO,
	ARM_MIXER_STEREO_INNER,
	ARM_MIXER_FIXED,
	ARM_MIXER_FIXED_INNER,
	ARM_MIXER_END
};

#ifdef __cplusplus
extern "C" {
#endif

// For comparisons: off means the interpreter.
extern bool g_arm_mixer_native;

// Is the code at `offset` in IWRAM a loop, entered at one of its two branch targets?
unsigned ARMMixerFind(const uint32_t* iwram, uint32_t offset);

// Bytes from the start of the loop to where `at` enters it.
unsigned ARMMixerEntry(unsigned at);

// ARMMixerRun() needs more cycles than this before the next event, how many more
// depends on where the samples and the buffer are.
unsigned ARMMixerCycles(unsigned at);

// Runs it from there until shortly before the next event or until the loop is
// left. False if the event is too close to begin: the interpreter has to go on,
// so that the event comes at the right instruction.
bool ARMMixerRun(struct ARMCore* cpu, unsigned at);

#ifdef __cplusplus
}
#endif

#endif
#endif
