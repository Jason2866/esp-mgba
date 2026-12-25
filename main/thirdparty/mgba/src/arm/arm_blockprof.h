/* Copyright (c) 2026
 * Block profiler for the ARM/Thumb block cache: which guest blocks run most,
 * and what they cost in host cycles. Measurement builds only
 * (MGBA_BLOCK_PROFILE, env esp32_p4_ev_blockprof); otherwise all of it
 * compiles to nothing.
 */
#ifndef ARM_BLOCKPROF_H
#define ARM_BLOCKPROF_H

#include <stdbool.h>
#include <stdint.h>

#ifdef MGBA_BLOCK_PROFILE

#ifdef __cplusplus
extern "C" {
#endif

// Takes its table from PSRAM. Call it before the ROM cache claims the rest.
bool ARMBlockProfInit(void);

// Prints and clears the counters every 30 s. Call between frames, on the task
// that runs the core. Printing stalls the game for about half a second.
void ARMBlockProfFrame(void);

#ifdef __cplusplus
}
#endif

#include <esp_cpu.h>

#define BP_MAX_OPS 16u
#define BP_EVENT_KINDS 16u

typedef struct {
	uint32_t tag;       // start pc | mode, as in ARMBlockHeader
	uint32_t execs;
	uint32_t builds;    // how often the block cache had to decode it
	uint32_t changed;   // builds that found other code at the same address
	uint64_t host;      // host cycles, lookup included, build excluded
	uint64_t guest;     // guest cycles
	uint64_t handlers;  // handler calls (a fused pair is one)
	uint8_t used;
	uint8_t raw;        // guest instructions in the block
	uint32_t ops[BP_MAX_OPS];
} ARMBlockProfEntry;

struct ARMBlockProfState {
	ARMBlockProfEntry* cur;
	uint32_t t0;        // host cycle stamp the current block is charged from
	int32_t g0;         // guest cycles at that point
	uint32_t t_build;
	uint32_t n_ops;
	uint32_t ops[BP_MAX_OPS];
	uint64_t events_host, build_host;
	struct {
		const char* name;  // mTimingEvent.name
		uint32_t calls;
		uint64_t host;
	} events[BP_EVENT_KINDS];
	uint32_t wram_flushes, pool_flushes, fallbacks;
	uint32_t miss_cold, miss_conflict, miss_stale;  // why a block was built
};
extern struct ARMBlockProfState g_bp;

ARMBlockProfEntry* ARMBlockProfFind(uint32_t tag, uint32_t set);
void ARMBlockProfBuilt(uint32_t tag, uint32_t set);
void ARMBlockProfEvent(const char* name, uint32_t host);

#define BP_NOW() ((uint32_t)esp_cpu_get_cycle_count())

// The profiler's own lookups are kept out of the block's time.
#define BP_ENTER(CPU)            \
	do {                         \
		g_bp.t0 = BP_NOW();      \
		g_bp.g0 = (CPU)->cycles; \
	} while (0)
#define BP_BUILD_BEGIN()         \
	do {                         \
		g_bp.t_build = BP_NOW(); \
		g_bp.n_ops = 0;          \
	} while (0)
#define BP_BUILD_OP(OP)                                             \
	do {                                                            \
		if (g_bp.n_ops < BP_MAX_OPS) g_bp.ops[g_bp.n_ops++] = (OP); \
	} while (0)
#define BP_BUILD_END(TAG, SET)                    \
	do {                                          \
		uint32_t bp_dt = BP_NOW() - g_bp.t_build; \
		g_bp.build_host += bp_dt;                 \
		ARMBlockProfBuilt((TAG), (SET));          \
		g_bp.t0 += BP_NOW() - g_bp.t_build;       \
	} while (0)
#define BP_BLOCK_BEGIN(TAG, SET)                   \
	do {                                           \
		uint32_t bp_t = BP_NOW();                  \
		g_bp.cur = ARMBlockProfFind((TAG), (SET)); \
		g_bp.t0 += BP_NOW() - bp_t;                \
	} while (0)
#define BP_BLOCK_END(CPU, HANDLERS)                             \
	do {                                                        \
		uint32_t bp_dt = BP_NOW() - g_bp.t0;                    \
		g_bp.cur->host += bp_dt;                                \
		g_bp.cur->guest += (uint32_t)((CPU)->cycles - g_bp.g0); \
		g_bp.cur->handlers += (HANDLERS);                       \
		++g_bp.cur->execs;                                      \
		BP_ENTER(CPU);                                          \
	} while (0)
#define BP_EVENTS_BEGIN()   \
	do {                    \
		g_bp.t0 = BP_NOW(); \
	} while (0)
#define BP_EVENTS_END()                                     \
	do {                                                    \
		g_bp.events_host += (uint32_t)(BP_NOW() - g_bp.t0); \
	} while (0)
// Around one timing event's callback.
#define BP_EVENT_BEGIN(NAME)       \
	const char* bp_event = (NAME); \
	uint32_t bp_event_t = BP_NOW()
#define BP_EVENT_END() ARMBlockProfEvent(bp_event, BP_NOW() - bp_event_t)
#define BP_COUNT(WHAT) \
	do {               \
		++g_bp.WHAT;   \
	} while (0)
// An ARM instruction whose condition failed: no handler call (BP_BLOCK_END
// counts instructions, this takes one back; unsigned, so the sum comes out).
#define BP_SKIPPED()          \
	do {                      \
		--g_bp.cur->handlers; \
	} while (0)

#else

#define BP_ENTER(CPU) ((void)0)
#define BP_BUILD_BEGIN() ((void)0)
#define BP_BUILD_OP(OP) ((void)0)
#define BP_BUILD_END(TAG, SET) ((void)0)
#define BP_BLOCK_BEGIN(TAG, SET) ((void)0)
#define BP_BLOCK_END(CPU, HANDLERS) ((void)0)
#define BP_EVENTS_BEGIN() ((void)0)
#define BP_EVENTS_END() ((void)0)
#define BP_EVENT_BEGIN(NAME) ((void)0)
#define BP_EVENT_END() ((void)0)
#define BP_COUNT(WHAT) ((void)0)
#define BP_SKIPPED() ((void)0)

#endif

#endif
