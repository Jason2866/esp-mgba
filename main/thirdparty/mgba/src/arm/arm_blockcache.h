/* Copyright (c) 2026
 * The blocks of the guest's code, and the loop that runs them translated.
 */
#ifndef ARM_BLOCKCACHE_H
#define ARM_BLOCKCACHE_H

#include <mgba-util/common.h>

#if defined(MGBA_DISABLE_BLOCKCACHE) && !defined(MGBA_JIT_SIM)
#error Games always run translated. Only SelfTest/gba_jit_sim interprets them, to compare.
#endif

#ifndef MGBA_DISABLE_BLOCKCACHE

CXX_GUARD_START

struct ARMCore;

// In an ARM block's tag: made of the guest's instructions, although the native
// mixer knows the loop there. It runs when an event is too close for that.
#define BC_PLAIN 2u

// Execute cached blocks while cpu->cycles < cpu->nextEvent, then sync prefetch
// before returning to the caller for event processing.
void ARMBlockCacheRunLoop(struct ARMCore* cpu);

// Flush the entire block cache (e.g. on ARMReset).
void ARMBlockCacheFlush(void);
// ARMReset: flushes, and notes the CPU whose blocks a code write must end.
void ARMBlockCacheReset(struct ARMCore* cpu);
// A saved state is about to replace the RAM, between two frames. Only the blocks
// whose code differs there go; what a game keeps in ROM or has in RAM all the
// time stays, translated too.
void ARMBlockCacheReplaceWRAM(const void* ewram, const void* newEwram, const void* iwram, const void* newIwram);

// Fast-path WRAM invalidation hook called on stores to EWRAM (0x02xxxxxx) or
// IWRAM (0x03xxxxxx). Inline bitmap check keeps normal data writes ~free.
extern uint32_t g_arm_bc_wram_pages[];
void ARMBlockCacheInvalidateWRAM(uint32_t bit);
void ARMBlockCacheSyncPrefetch(struct ARMCore* cpu);

static inline void ARMBlockCacheNotifyWRAMWrite(uint32_t address) {
	uint32_t region = address >> 24;
	uint32_t bit;
	if (region == 2) {
		// EWRAM: 256 KiB / 64 B = 4096 pages (words 0..127)
		bit = (address & 0x3FFFFu) >> 6;
	} else if (region == 3) {
		// IWRAM: 32 KiB / 64 B = 512 pages (words 128..143)
		bit = 4096u + ((address & 0x7FFFu) >> 6);
	} else {
		return;
	}
	if (__builtin_expect((g_arm_bc_wram_pages[bit >> 5] & (1u << (bit & 31u))) != 0, 0)) {
		ARMBlockCacheInvalidateWRAM(bit);
	}
}

static inline void ARMBlockCacheNotifyWRAMRange(uint32_t address, uint32_t bytes) {
	uint32_t region = address >> 24;
	if (region != 2 && region != 3) {
		return;
	}
	uint32_t start = address;
	uint32_t end = address + (bytes ? bytes - 1u : 0u);
	for (uint32_t a = start & ~63u; a <= (end & ~63u); a += 64u) {
		ARMBlockCacheNotifyWRAMWrite(a);
	}
}

CXX_GUARD_END

#else
#define ARMBlockCacheFlush() ((void)0)
#define ARMBlockCacheReplaceWRAM(EWRAM, NEW_EWRAM, IWRAM, NEW_IWRAM) ((void)0)
#define ARMBlockCacheSyncPrefetch(CPU) ((void)0)
#define ARMBlockCacheNotifyWRAMWrite(ADDRESS) ((void)0)
#define ARMBlockCacheNotifyWRAMRange(ADDRESS, BYTES) ((void)0)
#endif


#endif
