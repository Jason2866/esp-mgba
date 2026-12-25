/* Copyright (c) 2026
 * Translates the guest's code to RISC-V (RV32IM), each block the first time it
 * runs. The block cache (arm_blockcache.c) finds the blocks and enters them.
 *
 * Translated code is exact: at every point where the interpreter would take an
 * event, it leaves with the state and the cycle count the interpreter would
 * have there. Its memory is reserved when the firmware is linked, so there is
 * always room for it.
 */
#ifndef ARM_JIT_H
#define ARM_JIT_H

#if defined(__riscv) && !defined(MGBA_DISABLE_BLOCKCACHE)
#define MGBA_JIT 1
#endif

#include <stdbool.h>
#include <stdint.h>

struct ARMCore;

// Where translated code stopped inside a block: an event may be due before the
// next check, so bc_step() goes on from instruction `index` of block `tag`.
struct ARMJitStop {
	uint32_t index;
	uint32_t pc;   // gprs[ARM_PC] there
	uint32_t tag;
};

struct ARMJitBlock {
	uint32_t tag;            // start address | mode
	const void* code;        // the guest's instructions
	uint32_t count;          // how many
	const uint16_t* gen;     // RAM blocks: valid while *gen == genValue
	uint16_t genValue;
};

#ifdef __cplusplus
extern "C" {
#endif

#ifdef MGBA_JIT
// Something the code has built in has changed (wait states, idle loop, a new
// game): drop it all before running any of it again.
extern bool g_arm_jit_stale;
static inline void ARMJitInvalidate(void) {
	g_arm_jit_stale = true;
}
// Forgets all code and prepares for the CPU as it is set up now.
void ARMJitRestart(struct ARMCore* cpu);

// Entry of the translated block, 0 if it can't be translated. Sets
// g_arm_jit_stale if there was no room. With `slow`, its code in PSRAM: writes
// it again in internal RAM, 0 if that is full.
uint32_t ARMJitTranslate(struct ARMCore* cpu, const struct ARMJitBlock* block, uint32_t slow);

// A RAM block whose page was written: true if the guest's instructions are still
// (or again) those that `code` was made of. It is valid for this generation then.
// Without `guest` for the mixer's code: the caller knows that it is the same.
bool ARMJitRenew(uint32_t code, uint32_t tag, const void* guest, uint16_t genValue);

// The part in internal RAM: is this code there, is there room, its version in
// PSRAM, and back to that for all.
bool ARMJitIsFast(uint32_t code);
bool ARMJitFastFull(void);
void ARMJitEmptyFast(void);

extern struct ARMJitStats {
	uint32_t stubBytes, slowBlocks, slowBytes, fastBlocks, fastFlushes, flushes;
	uint32_t samples, fastSamples; // events that came due in translated code
	uint64_t stepped; // cycles outside of it, only counted in the simulator
} g_arm_jit_stats;

// Runs from `code` until C is needed: NULL to go on at gprs[ARM_PC]. a2: for code
// from ARMJitMiddle(), the block's tag at its start.
extern const struct ARMJitStop* (*g_arm_jit_enter)(struct ARMCore* cpu, uint32_t code, uint32_t a2);

// Where the block at `code` can be entered before its instruction i: false if it
// can't. `cost` cycles have to be added first, and no event may come due by that.
struct ARMJitMiddle {
	uint32_t code;
	uint32_t a2;
	int32_t cost;
};
bool ARMJitFindMiddle(uint32_t tag, uint32_t code, uint32_t i, struct ARMJitMiddle* middle);

// From the block cache, for the translated code.
extern const void* const g_arm_bc_table;
#define ARM_JIT_HEADER_BYTES 16
#define ARM_JIT_HEADER_CODE 12
#define ARM_JIT_SETS 8192
#define ARM_JIT_WAYS 4
#define ARM_JIT_CODE_MIN 256u // smaller values in the header's code field are no code
uint32_t ARMBlockCacheFindCode(uint32_t tag);
void ARMBlockCacheSetSlow(uint32_t tag, uint32_t fast, uint32_t slow);

// Code that runs the native mixer (`native` from ARMMixerFind()) for a block at
// one of its loops, so that translated code gets there and back without the run
// loop. 0 if there is no room; code is dropped then.
uint32_t ARMJitTranslateMixer(uint32_t tag, unsigned native, const uint16_t* gen, uint16_t genValue);
#else
static inline void ARMJitInvalidate(void) {}
#endif

#ifdef __cplusplus
}
#endif

#endif
