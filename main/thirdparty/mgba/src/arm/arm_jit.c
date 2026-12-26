/* Copyright (c) 2026
 * ARM7TDMI to RV32IM translator, see arm_jit.h.
 *
 * Registers: the guest's r0-r14, its flags and the cycles until the next event
 * live in host registers from block to block; gprs[] and cpsr are only up to
 * date while C code runs. The PC is a constant everywhere. At the start of a
 * block A2 is its tag, from which its code makes other constants.
 *
 * Size: a block's code is short because all it calls is within reach of one
 * register (STUBS), and because what is rarely needed, like the way out for an
 * event or the first use of a link, is in stubs and not in every block.
 *
 * Time: a run of instructions with a fixed cost is paid for at its start; if
 * that reaches the next event, nothing of it runs here and bc_step()
 * takes over at its first instruction (ARMJitStop). Loads, stores and
 * multiplications add their cost as they run. So the events come between the
 * same two instructions as in the interpreter.
 *
 * Memory: IWRAM, EWRAM and the cartridge are accessed by stubs, everything
 * else by the core's functions.
 *
 * Where the code is decides how fast it is: a cache miss in PSRAM takes longer
 * than most blocks. So there are two areas. Every block starts in the large one
 * in PSRAM; those in which events keep coming due, which makes a sample of
 * where the time goes, are translated again into the small one in internal RAM.
 * The stubs are there from the start.
 */
#include "arm_jit.h"

#ifdef MGBA_JIT

#include "arm_blockcache.h"
#include "arm_mixer.h"

#include <mgba/internal/arm/arm.h>
#include <mgba/internal/arm/isa-arm.h>
#include <mgba/internal/arm/isa-inlines.h>
#include <mgba/internal/arm/isa-thumb.h>
#include <mgba/internal/gba/gba.h>
#include <mgba/internal/gba/memory.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <esp_attr.h>

#ifdef MGBA_ROM_CACHE
#include "rom_cache.h"
extern uint32_t g_rom_cache_pc_lo;
extern uint32_t g_rom_cache_pc_hi;
extern uint32_t g_rom_cache_fast_mask;
#endif

#ifndef MGBA_JIT_SIM // the simulator in SelfTest/gba_jit_sim has no caches
#include <esp_memory_utils.h>
#include <esp_private/esp_cache_private.h>
#include <hal/cache_ll.h>
#endif

// Reserved when the firmware is linked: there is always a place for the code
#define POOL_BYTES (1u << 20) // PSRAM
#ifndef MGBA_JIT_FAST_BYTES
#define MGBA_JIT_FAST_BYTES (128u * 1024u) // internal RAM
#endif
#define BLOCK_ROOM 12288u   // more than any block can take
#define FAST_BLOCK_ROOM 3072u // the same, but for the free end of the small area
#define MAX_INSNS 16u
#define MAX_SLOTS 32768u
#define FAST_SLOTS (MGBA_JIT_FAST_BYTES / 12) // a link is a jump and two words

// Code: 16 or 32 bits each
typedef uint32_t __attribute__((aligned(2), may_alias)) insn_t;

// In front of each block in internal RAM
struct FastBlock {
	insn_t* slow;    // its first version, which now sends its callers here
	uint32_t old[2]; // what that began with
	uint32_t bytes;  // from here to the next one
	uint32_t tag;
	const struct Middle* middles; // stands before every block's code
};

// For every instruction, at the end of the memory in PSRAM: how to go on there
// after an event. The guest stops in the middle of a block hundreds of times per
// frame; a block of its own from each of these places would cost more.
struct Middle {
	uint16_t at;   // of its code, in halfwords from the entry; 0: not possible.
	               // For the first instruction: how many there are
	uint8_t cost;  // of the instructions from here that are paid at once
	int8_t a2;     // A2 is the PC of this instruction, -1: not needed,
	               // -2: the block's tag
};

enum {
	X0, RA, SP, GP, TP, T0, T1, T2, S0, S1, A0, A1, A2, A3, A4, A5, A6, A7,
	S2, S3, S4, S5, S6, S7, S8, S9, S10, S11, T3, T4, T5, T6
};

// Free for each instruction's code: T0-T2, A0-A2, RA
#define CPU S9
#define CYC S11 // cycles - nextEvent: an event is due from 0 on
#define STUBS S10 // see STUB_WINDOW
#define NZ A4 // its sign is N; Z if it is 0
#define CF A5 // 0 or 1
#define VF A6 // its sign is V
// Those that 16-bit instructions reach go to what guests use most
static const uint8_t G[15] = {S0, S1, A3, S2, S3, S4, S5, S6, A7, T3, T4, T5, T6, S7, S8};

#define FLAG_NZ 1u
#define FLAG_C 2u
#define FLAG_V 4u
#define FLAG_ALL 7u

// What blocks call is within 2 KB of STUBS, as far as it fits: from PSRAM that
// takes 4 bytes instead of 8.
#define STUB_WINDOW 2048

enum { LD32, LD16, LDS16, LD8, LDS8, ST32, ST16, ST8, MEM_KINDS };

#define FRAME 128
#define F_SAVE 48  // light calls: flags, r2 and r8-r12
#define F_RA 88    // of the stub that calls C
#define F_RA2 92   // of the stub that calls that
#define F_EXTRA 96
#define F_PC 104
#define F_LINK 108

bool g_arm_jit_stale;
struct ARMJitStats g_arm_jit_stats;
const struct ARMJitStop* (*g_arm_jit_enter)(struct ARMCore* cpu, uint32_t code, uint32_t a2);

static struct ARMJitStop s_stopped;

enum { KIND_EWRAM, KIND_IWRAM, KIND_ROM, KIND_BIOS, KINDS };
static const uint8_t s_kindRegion[KINDS] = {GBA_REGION_EWRAM, GBA_REGION_IWRAM, GBA_REGION_ROM0, GBA_REGION_BIOS};

static EXT_RAM_BSS_ATTR uint8_t s_pool[POOL_BYTES] __attribute__((aligned(64)));
static EXT_RAM_BSS_ATTR uint32_t s_links[MAX_SLOTS + FAST_SLOTS];
static uint8_t s_fast[MGBA_JIT_FAST_BYTES] __attribute__((aligned(64))); // the stubs, then blocks

static struct {
	uint32_t stubs;  // the value of STUBS
	insn_t* next;
	insn_t* limit;     // from here on: struct Middle of the blocks, growing down
	uint32_t nSlots;   // links to other blocks from PSRAM
	uint32_t* linksEnd; // of s_links: those of them that lead to internal RAM
	uint8_t* fastStart;
	uint8_t* fastNext;
	bool inFast;     // where the block being written goes
	bool full;

	struct GBA* gba;
	// What the code has built in, by region of the running code
	uint8_t s16[16], n16[16], s32[16], n32[16];
	bool prefetch;
	uint32_t romSize;
	uint32_t idleLoop;
	int idleOptimization;

	// [0]: code whose memory accesses don't touch the cartridge's prefetch buffer, [1]: ROM code that does
	insn_t* mem[2][MEM_KINDS];
	insn_t* mul[2][2]; // [signed]
	insn_t* ldm[2];
	insn_t* stm[2];
	// [thumb][KIND_...], see emitBranchStubs()
	insn_t* branchGo[2][KINDS]; // the others not for the BIOS
	insn_t* farGo[2][3];
	insn_t* reg[2][3];
	insn_t* bx[2][3];
	insn_t* call;
	insn_t* handler;
	insn_t* handlerBios;
	insn_t* handlerExit;
	insn_t* handlerBiosExit;
	insn_t* dispatch;
	insn_t* dispatchMem;
	insn_t* go;
	insn_t* resolve;
	insn_t* expired;
	insn_t* stop;
	insn_t* exitPc;
	insn_t* exitNull;
} s;

// GBAMemoryStall() for a wait of w, with p = (lastPrefetchedPc - PC) / 2:
// {cycles, new lastPrefetchedPc - PC}
#define STALL_WAITS 64
static int8_t s_stall[STALL_WAITS][8][2];

// ---- assembler ----

static insn_t* e;

// The 16-bit form of an instruction, 0 if it has none
static uint32_t compressed(uint32_t w) {
	uint32_t opc = w & 0x7F, f3 = w >> 12 & 7, rd = w >> 7 & 31, a = w >> 15 & 31, c = w >> 20 & 31, f7 = w >> 25;
	int32_t imm = (int32_t)w >> 20;
#define LOW(R) (((R) & 24) == 8)
	switch (opc) {
		case 0x13:
			if (!rd) {
				return 0;
			}
			if (f3 == 0) {
				if (!imm && a) {
					return 0x8002 | rd << 7 | a << 2; // mv
				}
				if (imm >= -32 && imm < 32 && (!a || (a == rd && imm))) {
					return (a ? 0x0001u : 0x4001u) | ((uint32_t)imm >> 5 & 1) << 12 | rd << 7 | ((uint32_t)imm & 31) << 2;
				}
			} else if (f3 == 1 && a == rd && c) {
				return 0x0002 | rd << 7 | c << 2;
			} else if (f3 == 5 && a == rd && LOW(rd) && c) {
				return (f7 ? 0x8401u : 0x8001u) | (rd & 7) << 7 | c << 2;
			} else if (f3 == 7 && a == rd && LOW(rd) && imm >= -32 && imm < 32) {
				return 0x8801 | ((uint32_t)imm >> 5 & 1) << 12 | (rd & 7) << 7 | ((uint32_t)imm & 31) << 2;
			}
			return 0;
		case 0x33:
			if (f7 & 1) {
				return 0;
			}
			if (!f7 && (f3 == 0 || f3 == 4 || f3 == 6 || f3 == 7) && c == rd) { // commutative
				c = a;
				a = rd;
			}
			if (a != rd || !c || !rd) {
				return 0;
			}
			if (f3 == 0 && !f7) {
				return 0x9002 | rd << 7 | c << 2;
			}
			if (LOW(rd) && LOW(c)) {
				uint32_t base = f3 == 0 ? 0x8C01 : f3 == 4 ? 0x8C21 : f3 == 6 ? 0x8C41 : f3 == 7 ? 0x8C61 : 0;
				return base ? base | (rd & 7) << 7 | (c & 7) << 2 : 0;
			}
			return 0;
		case 0x37: {
			int32_t hi = (int32_t)w >> 12;
			if (rd && rd != SP && hi && hi >= -32 && hi < 32) {
				return 0x6001 | ((uint32_t)hi >> 5 & 1) << 12 | rd << 7 | ((uint32_t)hi & 31) << 2;
			}
			return 0;
		}
		case 0x03:
			if (f3 != 2 || imm < 0 || (imm & 3)) {
				return 0;
			}
			if (a == SP && rd && imm < 256) {
				return 0x4002 | ((uint32_t)imm >> 5 & 1) << 12 | rd << 7 | ((uint32_t)imm >> 2 & 7) << 4 | ((uint32_t)imm >> 6) << 2;
			}
			if (LOW(a) && LOW(rd) && imm < 128) {
				return 0x4000 | ((uint32_t)imm >> 3 & 7) << 10 | (a & 7) << 7 | ((uint32_t)imm >> 2 & 1) << 6 |
				       ((uint32_t)imm >> 6) << 5 | (rd & 7) << 2;
			}
			return 0;
		case 0x23: {
			uint32_t off = f7 << 5 | rd;
			if (f3 != 2 || (off & 3)) {
				return 0;
			}
			if (a == SP && off < 256) {
				return 0xC002 | (off >> 2 & 15) << 9 | (off >> 6) << 7 | c << 2;
			}
			if (LOW(a) && LOW(c) && off < 128) {
				return 0xC000 | (off >> 3 & 7) << 10 | (a & 7) << 7 | (off >> 2 & 1) << 6 | (off >> 6) << 5 | (c & 7) << 2;
			}
			return 0;
		}
		case 0x67:
			return !imm && a && rd < 2 ? (rd ? 0x9002u : 0x8002u) | a << 7 : 0;
		default: return 0;
	}
#undef LOW
}

static void put(uint32_t w) {
	uint32_t c = compressed(w);
	if (c) {
		*(uint16_t*)e = (uint16_t)c;
		e = (insn_t*)((uint8_t*)e + 2);
	} else {
		*e++ = w;
	}
}

static void align4(void) {
	if ((uintptr_t)e & 2) {
		*(uint16_t*)e = 1; // nop
		e = (insn_t*)((uint8_t*)e + 2);
	}
}

static inline void op_r(uint32_t f7, int f3, int rd, int a, int b) {
	put(f7 << 25 | (uint32_t)b << 20 | (uint32_t)a << 15 | (uint32_t)f3 << 12 | (uint32_t)rd << 7 | 0x33);
}
static inline void op_i(int opc, int f3, int rd, int a, int32_t imm) {
	put((uint32_t)imm << 20 | (uint32_t)a << 15 | (uint32_t)f3 << 12 | (uint32_t)rd << 7 | (uint32_t)opc);
}
static inline void op_s(int f3, int src, int base, int32_t imm) {
	put(((uint32_t)imm >> 5 & 0x7F) << 25 | (uint32_t)src << 20 | (uint32_t)base << 15 | (uint32_t)f3 << 12 |
	    ((uint32_t)imm & 31) << 7 | 0x23);
}
#define ADD(d, a, b) op_r(0, 0, d, a, b)
#define SUB(d, a, b) op_r(32, 0, d, a, b)
#define SLL(d, a, b) op_r(0, 1, d, a, b)
#define SLTU(d, a, b) op_r(0, 3, d, a, b)
#define XOR(d, a, b) op_r(0, 4, d, a, b)
#define SRL(d, a, b) op_r(0, 5, d, a, b)
#define SRA(d, a, b) op_r(32, 5, d, a, b)
#define OR(d, a, b) op_r(0, 6, d, a, b)
#define AND(d, a, b) op_r(0, 7, d, a, b)
#define MUL(d, a, b) op_r(1, 0, d, a, b)
#define MULH(d, a, b) op_r(1, 1, d, a, b)
#define MULHU(d, a, b) op_r(1, 3, d, a, b)
#define ADDI(d, a, i) op_i(0x13, 0, d, a, i)
#define SLLI(d, a, i) op_i(0x13, 1, d, a, i)
#define SLTIU(d, a, i) op_i(0x13, 3, d, a, i)
#define XORI(d, a, i) op_i(0x13, 4, d, a, i)
#define SRLI(d, a, i) op_i(0x13, 5, d, a, i)
#define SRAI(d, a, i) op_i(0x13, 5, d, a, (i) | 0x400)
#define ORI(d, a, i) op_i(0x13, 6, d, a, i)
#define ANDI(d, a, i) op_i(0x13, 7, d, a, i)
#define LB(d, i, a) op_i(3, 0, d, a, i)
#define LH(d, i, a) op_i(3, 1, d, a, i)
#define LW(d, i, a) op_i(3, 2, d, a, i)
#define LBU(d, i, a) op_i(3, 4, d, a, i)
#define LHU(d, i, a) op_i(3, 5, d, a, i)
#define SB(r, i, a) op_s(0, r, a, i)
#define SH(r, i, a) op_s(1, r, a, i)
#define SW(r, i, a) op_s(2, r, a, i)
#define JALR(d, a) op_i(0x67, 0, d, a, 0)
#define JR(a) JALR(X0, a)
#define RET() JR(RA)
#define NOT(d, a) XORI(d, a, -1)
#define LUI(d, hi) put((uint32_t)(hi) << 12 | (uint32_t)(d) << 7 | 0x37)
#define AUIPC(d) (*e++ = (uint32_t)(d) << 7 | 0x17)

static inline void MV(int d, int a) {
	if (d != a) {
		ADDI(d, a, 0);
	}
}

static inline bool fits12(int32_t v) {
	return v >= -2048 && v < 2048;
}

static inline uint32_t hi20(uint32_t v) {
	return (v + 0x800) >> 12;
}
static inline int32_t lo12(uint32_t v) {
	return (int32_t)(v << 20) >> 20;
}

static void li(int d, uint32_t v) {
	if (fits12((int32_t)v)) {
		ADDI(d, X0, (int32_t)v);
		return;
	}
	LUI(d, hi20(v) & 0xFFFFF);
	if (lo12(v)) {
		ADDI(d, d, lo12(v));
	}
}

// base = the upper part of a host address; the rest goes in the access
static int32_t la_hi(int base, const volatile void* p) {
	uint32_t v = (uint32_t)(uintptr_t)p;
	LUI(base, hi20(v) & 0xFFFFF);
	return lo12(v);
}

static void addCycles(int32_t n) {
	if (n) {
		ADDI(CYC, CYC, n); // never close to 2048
	}
}

static uint32_t jal_word(int d, int32_t off) {
	uint32_t o = (uint32_t)off;
	return (o >> 20 & 1) << 31 | (o >> 1 & 0x3FF) << 21 | (o >> 11 & 1) << 20 | (o >> 12 & 0xFF) << 12 |
	       (uint32_t)d << 7 | 0x6F;
}
static bool jal_reaches(const insn_t* from, const insn_t* to) {
	int32_t off = (int32_t)((uintptr_t)to - (uintptr_t)from);
	return off >= -(1 << 20) && off < 1 << 20;
}
static void jal(int d, const insn_t* to) {
	int32_t off = (int32_t)((uintptr_t)to - (uintptr_t)e);
	if (off >= -2048 && off < 2048 && (d == X0 || d == RA)) {
		uint32_t o = (uint32_t)off;
		*(uint16_t*)e = (uint16_t)((d ? 0x2001 : 0xA001) | (o >> 11 & 1) << 12 | (o >> 4 & 1) << 11 | (o >> 8 & 3) << 9 |
		                           (o >> 10 & 1) << 8 | (o >> 6 & 1) << 7 | (o >> 7 & 1) << 6 | (o >> 1 & 7) << 3 |
		                           (o >> 5 & 1) << 2);
		e = (insn_t*)((uint8_t*)e + 2);
		return;
	}
	if (jal_reaches(e, to)) {
		*e = jal_word(d, (int32_t)((uintptr_t)to - (uintptr_t)e));
		++e;
		return;
	}
	// The stubs are in the other memory
	int32_t near = (int32_t)((uint32_t)(uintptr_t)to - s.stubs);
	if (fits12(near)) {
		*e++ = (uint32_t)near << 20 | STUBS << 15 | (uint32_t)d << 7 | 0x67;
		return;
	}
	// None of them expects anything in T1
	uint32_t v = (uint32_t)(uintptr_t)to;
	*e++ = hi20(v) << 12 | T1 << 7 | 0x37;
	*e++ = (uint32_t)lo12(v) << 20 | T1 << 15 | (uint32_t)d << 7 | 0x67;
}
#define J(to) jal(X0, to)
#define CALL(to) jal(RA, to)

enum { BEQ = 0, BNE = 1, BLT = 4, BGE = 5, BLTU = 6, BGEU = 7 };

// Forward branch: returns its place for here()
static insn_t* br(int cond, int a, int b) {
	*e = (uint32_t)b << 20 | (uint32_t)a << 15 | (uint32_t)cond << 12 | 0x63;
	return e++;
}
// The same in 16 bits if that's possible, for less than 256 bytes
static insn_t* brShort(int cond, int a, int b) {
	if (cond > BNE || b != X0 || (a & 24) != 8) {
		return br(cond, a, b);
	}
	insn_t* at = e;
	*(uint16_t*)e = (uint16_t)((cond == BEQ ? 0xC001 : 0xE001) | (a & 7) << 7);
	e = (insn_t*)((uint8_t*)e + 2);
	return at;
}
static insn_t* jump(void) {
	*e = 0x6F;
	return e++;
}
static void aim(insn_t* at, const insn_t* to) {
	int32_t off = (int32_t)((uintptr_t)to - (uintptr_t)at);
	if ((*(uint16_t*)at & 3) != 3) {
		uint32_t o = (uint32_t)off;
		if (off < -256 || off >= 256) {
			s.full = true; // can't happen: only over a single instruction
			return;
		}
		*(uint16_t*)at |= (uint16_t)((o >> 8 & 1) << 12 | (o >> 3 & 3) << 10 | (o >> 6 & 3) << 5 | (o >> 1 & 3) << 3 |
		                             (o >> 5 & 1) << 2);
		return;
	}
	if ((*at & 0x7F) == 0x6F) {
		*at = jal_word(X0, off);
		return;
	}
	if (off < -4096 || off >= 4096) {
		s.full = true; // can't happen with BLOCK_ROOM as it is; the block is dropped
		return;
	}
	uint32_t o = (uint32_t)off;
	*at = (*at & 0x01FFF07F) | (o >> 12 & 1) << 31 | (o >> 5 & 0x3F) << 25 | (o >> 1 & 15) << 8 | (o >> 11 & 1) << 7;
}
static inline void here(insn_t* at) {
	aim(at, e);
}
static void brTo(int cond, int a, int b, const insn_t* to) {
	aim(br(cond, a, b), to);
}

// The other core never runs this code; only this one's instruction cache can
// hold old bytes.
static void publish(const insn_t* from, const insn_t* to) {
#ifndef MGBA_JIT_SIM
	uint32_t start = (uint32_t)(uintptr_t)from & ~63u;
	uint32_t size = (((uint32_t)(uintptr_t)to + 63u) & ~63u) - start;
	__asm__ volatile("fence iorw, iorw" ::: "memory");
	// The ESP32-S31's caches are for flash and PSRAM; both cores reach the
	// internal RAM directly
	if (esp_ptr_external_ram(from)) {
		esp_cache_sync_ops_enter_critical_section();
		cache_ll_l1_writeback_dcache_addr(CACHE_LL_ID_ALL, start, size);
		cache_ll_l1_invalidate_icache_addr(CACHE_LL_ID_ALL, start, size);
		esp_cache_sync_ops_exit_critical_section();
	}
#else
	(void)from;
	(void)to;
#endif
	__asm__ volatile("fence.i" ::: "memory");
}

// ---- C side of the stubs ----

// What a store or a branch may have changed ends the code after this instruction.
static inline void _checkStale(struct ARMCore* cpu) {
	if (UNLIKELY(g_arm_jit_stale)) {
		cpu->nextEvent = cpu->cycles;
	}
}

#define DEFINE_LOAD(NAME, FN, EXPR)                               \
	static uint32_t NAME(struct ARMCore* cpu, uint32_t address) { \
		int wait = 0;                                             \
		uint32_t v = cpu->memory.FN(cpu, address, &wait);         \
		cpu->cycles += wait;                                      \
		return EXPR;                                              \
	}
DEFINE_LOAD(_load32, load32, v)
DEFINE_LOAD(_load16, load16, v)
DEFINE_LOAD(_loads16, load16, (uint32_t)(address & 1 ? ARM_SXT_8(v) : ARM_SXT_16(v)))
DEFINE_LOAD(_load8, load8, v)
DEFINE_LOAD(_loads8, load8, (uint32_t)ARM_SXT_8(v))

// The caller adds N - S as it was at translation; a store to WAITCNT changes it.
#define DEFINE_STORE(NAME, FN, TYPE)                                                               \
	static void NAME(struct ARMCore* cpu, uint32_t address, uint32_t value) {                      \
		int wait = 0;                                                                              \
		bool thumb = cpu->cpsr.t;                                                                  \
		int before = thumb ? cpu->memory.activeNonseqCycles16 - cpu->memory.activeSeqCycles16      \
		                   : cpu->memory.activeNonseqCycles32 - cpu->memory.activeSeqCycles32;     \
		cpu->memory.FN(cpu, address, (TYPE)value, &wait);                                          \
		wait += (thumb ? (int)(cpu->memory.activeNonseqCycles16 - cpu->memory.activeSeqCycles16)   \
		               : (int)(cpu->memory.activeNonseqCycles32 - cpu->memory.activeSeqCycles32)) - \
		        before;                                                                            \
		cpu->cycles += wait;                                                                       \
		_checkStale(cpu);                                                                          \
	}
DEFINE_STORE(_store32, store32, int32_t)
DEFINE_STORE(_store16, store16, int16_t)
DEFINE_STORE(_store8, store8, int8_t)

static const void* const s_memFns[MEM_KINDS] = {_load32, _load16, _loads16, _load8, _loads8, _store32, _store16, _store8};

// A branch in the running code's page that the idle loop detection looks at. It
// compares the PC as well, which is the target already.
static uint32_t _branchSlow(struct ARMCore* cpu, uint32_t target) {
	cpu->gprs[ARM_PC] = (int32_t)target;
	cpu->memory.setActiveRegion(cpu, target, false);
	_checkStale(cpu);
	return target;
}

// A branch out of it: the new block's tag. ARMWritePC() and ThumbWritePC() fill
// the prefetch; what a game reads from the BIOS later is what was in it there.
static uint32_t _branchFar(struct ARMCore* cpu, uint32_t target) {
	bool thumb = cpu->executionMode == MODE_THUMB;
	cpu->gprs[ARM_PC] = (int32_t)target;
	cpu->cycles += thumb ? ThumbWritePC(cpu) : ARMWritePC(cpu);
	_checkStale(cpu);
	return thumb ? target | 1 : target & ~3u;
}

// BX to the other mode
static uint32_t _branchMode(struct ARMCore* cpu, uint32_t target) {
	_ARMSetMode(cpu, (enum ExecutionMode)(target & 1));
	return _branchFar(cpu, target & ~1u);
}

// The instruction at the PC is left to its handler
static uint32_t _handler(struct ARMCore* cpu) {
	uint32_t pc = (uint32_t)cpu->gprs[ARM_PC], op;
#ifdef MGBA_JIT_SIM
	int32_t before = cpu->cycles;
#endif
	if (cpu->executionMode == MODE_THUMB) {
		LOAD_16(op, (pc - 2 * WORD_SIZE_THUMB) & cpu->memory.activeMask, cpu->memory.activeRegion);
		_thumbTable[op >> 6](cpu, op);
	} else {
		LOAD_32(op, (pc - 2 * WORD_SIZE_ARM) & cpu->memory.activeMask, cpu->memory.activeRegion);
		_armTable[((op >> 16) & 0xFF0u) | ((op >> 4) & 0x00Fu)](cpu, op);
	}
#ifdef MGBA_JIT_SIM
	if (cpu->cycles > before) {
		g_arm_jit_stats.stepped += (uint32_t)(cpu->cycles - before);
	}
#endif
	return 0;
}

// The same for what may leave the BIOS. The word prefetched there is what the
// game reads from the BIOS from then on.
static uint32_t _handlerBios(struct ARMCore* cpu) {
	uint32_t pc = (uint32_t)cpu->gprs[ARM_PC];
	if (cpu->executionMode == MODE_THUMB) {
		LOAD_16(cpu->prefetch[1], pc & cpu->memory.activeMask, cpu->memory.activeRegion);
	} else {
		LOAD_32(cpu->prefetch[1], pc & cpu->memory.activeMask, cpu->memory.activeRegion);
	}
	return _handler(cpu);
}

#ifdef MGBA_NATIVE_MIXER
// The tag of the block after the mixer's loop, or of the loop's ordinary
// version if the next event is too close
static uint32_t _mixer(struct ARMCore* cpu, uint32_t native) {
	uint32_t plain = ARMMixerRun(cpu, native) ? 0 : BC_PLAIN;
	return ((uint32_t)cpu->gprs[ARM_PC] - WORD_SIZE_ARM) | plain;
}
#endif

// ---- stubs ----

#define CPU_GPR(N) ((int32_t)offsetof(struct ARMCore, gprs) + 4 * (N))
#define CPU_FLAGS ((int32_t)offsetof(struct ARMCore, cpsr) + 3)
#define CPU_PSR ((int32_t)offsetof(struct ARMCore, cpsr))
#define CPU_CYCLES ((int32_t)offsetof(struct ARMCore, cycles))
#define CPU_NEXT ((int32_t)offsetof(struct ARMCore, nextEvent))
#define CPU_MEM(FIELD) ((int32_t)offsetof(struct ARMCore, memory.FIELD))
_Static_assert(offsetof(struct ARMCore, memory) + sizeof(struct ARMMemory) < 2048, "offset doesn't fit");

static void emitSpillCycles(void) { // uses T1
	LW(T1, CPU_NEXT, CPU);
	ADD(T1, T1, CYC);
	SW(T1, CPU_CYCLES, CPU);
}

static void emitFillCycles(void) { // uses T1
	LW(CYC, CPU_CYCLES, CPU);
	LW(T1, CPU_NEXT, CPU);
	SUB(CYC, CYC, T1);
}

static void emitSpill(void) {
	for (int i = 0; i < 15; ++i) {
		SW(G[i], CPU_GPR(i), CPU);
	}
	SRLI(T0, NZ, 31);
	SLLI(T0, T0, 1);
	SLTIU(T1, NZ, 1);
	OR(T0, T0, T1);
	SLLI(T0, T0, 1);
	OR(T0, T0, CF);
	SLLI(T0, T0, 1);
	SRLI(T1, VF, 31);
	OR(T0, T0, T1);
	SLLI(T0, T0, 4);
	SB(T0, CPU_FLAGS, CPU);
	emitSpillCycles();
}

static void emitFill(void) {
	for (int i = 0; i < 15; ++i) {
		LW(G[i], CPU_GPR(i), CPU);
	}
	LBU(T0, CPU_FLAGS, CPU);
	SRLI(CF, T0, 5);
	ANDI(CF, CF, 1);
	SLLI(VF, T0, 27);
	SRLI(NZ, T0, 7);
	SLLI(NZ, NZ, 31);
	ORI(NZ, NZ, 1);
	SRLI(T0, T0, 6);
	ANDI(T0, T0, 1);
	ADDI(T0, T0, -1); // Z: 0, else ~0
	AND(NZ, NZ, T0);
	emitFillCycles();
}

// T0 = wait * 16, A2 = PC: adds the cycles, returns. Leaves A0.
static insn_t* emitStallGeneral(void) {
	insn_t* at = e;
	int32_t last = la_hi(T1, &s.gba->memory.lastPrefetchedPc);
	LW(T2, last, T1);
	SUB(T2, T2, A2);
	SLTIU(A1, T2, 16);
	SUB(A1, X0, A1);
	AND(T2, T2, A1);
	ADD(T0, T0, T2);
	int32_t table = la_hi(A1, s_stall);
	ADD(T0, T0, A1);
	ADDI(T0, T0, table);
	LB(T2, 0, T0);
	ADD(CYC, CYC, T2);
	LB(T2, 1, T0);
	ADD(T2, T2, A2);
	SW(T2, last, T1);
	RET();
	return at;
}

// Ends an access to IWRAM. For its wait of 1 or 2 the general rule comes down to this.
static void emitStallIwram(int cls, int wait) {
	if (!cls) {
		addCycles(wait);
		RET();
		return;
	}
	int32_t last = la_hi(T1, &s.gba->memory.lastPrefetchedPc);
	LW(T2, last, T1);
	SUB(T2, T2, A2);
	SLTIU(T2, T2, 16);
	insn_t* near = br(BNE, T2, X0);
	SW(A2, last, T1);
	here(near);
	addCycles(-(s.n16[8] - s.s16[8]));
	RET();
}

static void emitStall(int cls, int wait, const insn_t* general) {
	if (!cls) {
		addCycles(wait);
		RET();
	} else {
		li(T0, (uint32_t)wait * 16);
		J(general);
	}
}

static void emitLoad(int kind, int d, int32_t off, int base) {
	switch (kind) {
		case LD32: LW(d, off, base); break;
		case LD16: LHU(d, off, base); break;
		case LDS16: LH(d, off, base); break;
		case LD8: LBU(d, off, base); break;
		default: LB(d, off, base); break;
	}
}

static int alignMask(int kind) {
	return kind == LD32 || kind == ST32 ? 3 : kind == LD16 || kind == LDS16 || kind == ST16 ? 1 : 0;
}

// Calls C for an access: A0 = address, A1 = value, A2 = PC, T0 = the function.
// The guest registers the callee may use are saved here, the others stay.
static insn_t* emitLightCall(void) {
	static const uint8_t saved[] = {NZ, CF, VF, A3, A7, T3, T4, T5, T6};
	insn_t* at = e;
	SW(RA, F_RA, SP);
	SW(A2, CPU_GPR(ARM_PC), CPU);
	emitSpillCycles();
	for (unsigned i = 0; i < sizeof(saved); ++i) {
		SW(saved[i], F_SAVE + 4 * (int)i, SP);
	}
	MV(A2, A1);
	MV(A1, A0);
	MV(A0, CPU);
	JALR(RA, T0);
	LW(RA, F_RA, SP);
	LW(A2, CPU_GPR(ARM_PC), CPU);
	emitFillCycles();
	for (unsigned i = 0; i < sizeof(saved); ++i) {
		LW(saved[i], F_SAVE + 4 * (int)i, SP);
	}
	RET();
	return at;
}

static void emitMemStubs(int cls, const insn_t* general, const insn_t* light) {
	struct GBAMemory* memory = &s.gba->memory;
	for (int kind = 0; kind < MEM_KINDS; ++kind) {
		insn_t* slow[6];
		int n = 0;
		int align = alignMask(kind);
		bool wide = align == 3;
		bool store = kind >= ST32;
		s.mem[cls][kind] = e;
		SRLI(T0, A0, 24);
		if (!store && align) {
			ANDI(T1, A0, align);
			slow[n++] = br(BNE, T1, X0);
		}
		ADDI(T0, T0, -GBA_REGION_IWRAM);
		insn_t* notIwram = br(BNE, T0, X0);
		for (int ewram = 0; ewram < 2; ++ewram) {
			int shift = ewram ? 14 : 17;
			SLLI(T1, A0, shift);
			SRLI(T1, T1, shift);
			if (store) {
				// Code there?
				SRLI(T0, T1, 11);
				SLLI(T0, T0, 2);
				int32_t pages = la_hi(T2, g_arm_bc_wram_pages + (ewram ? 0 : 128));
				ADD(T0, T0, T2);
				LW(T0, pages, T0);
				SRLI(T2, T1, 6);
				SRL(T0, T0, T2);
				ANDI(T0, T0, 1);
				slow[n++] = br(BNE, T0, X0);
				if (align) {
					ANDI(T1, T1, ~align);
				}
			}
			int32_t ram = la_hi(T2, ewram ? (void*)memory->wram : (void*)memory->iwram);
			ADD(T1, T1, T2);
			if (!store) {
				emitLoad(kind, A0, ram, T1);
			} else if (kind == ST32) {
				SW(A1, ram, T1);
			} else if (kind == ST16) {
				SH(A1, ram, T1);
			} else {
				SB(A1, ram, T1);
			}
			int wait = store ? 1 : 2;
			if (!ewram) {
				emitStallIwram(cls, wait);
				here(notIwram);
				ADDI(T0, T0, GBA_REGION_IWRAM - GBA_REGION_EWRAM);
				notIwram = br(BNE, T0, X0);
			} else {
				emitStall(cls, wait + (wide ? s.n32 : s.n16)[GBA_REGION_EWRAM], general);
				here(notIwram);
			}
		}
		if (!store) {
			ADDI(T0, T0, GBA_REGION_EWRAM - GBA_REGION_ROM0);
			SLTIU(T0, T0, 2);
			slow[n++] = br(BEQ, T0, X0);
#ifdef MGBA_ROM_CACHE
			if (rom_cache_active()) {
				rom_cache_t* cache = rom_cache_get();
				SLLI(T1, A0, 7);
				SRLI(T1, T1, 7 + ROM_CACHE_PAGE_SHIFT);
				li(T0, cache->rom_pages);
				slow[n++] = br(BGEU, T1, T0);
				SLLI(T1, T1, 1);
				int32_t map = la_hi(T2, cache->page_to_slot);
				ADD(T1, T1, T2);
				LH(T1, map, T1);
				slow[n++] = br(BLT, T1, X0); // not in memory
				if (cache->slot_count < cache->rom_pages + 1) {
					// Not all of the ROM fits: keep the order of use
					int32_t counter = la_hi(T2, &cache->lru_counter);
					LW(T0, counter, T2);
					ADDI(T0, T0, 1);
					SW(T0, counter, T2);
					SLLI(T2, T1, 2);
					int32_t used = la_hi(A1, cache->slot_last_used);
					ADD(T2, T2, A1);
					SW(T0, used, T2);
				}
				SLLI(T1, T1, ROM_CACHE_PAGE_SHIFT);
				SLLI(T0, A0, 32 - ROM_CACHE_PAGE_SHIFT);
				SRLI(T0, T0, 32 - ROM_CACHE_PAGE_SHIFT);
				ADD(T1, T1, T0);
				int32_t base = la_hi(T2, cache->base);
				ADD(T1, T1, T2);
				emitLoad(kind, A0, base, T1);
			} else
#endif
			{
				SLLI(T1, A0, 7);
				SRLI(T1, T1, 7);
				li(T0, s.romSize);
				slow[n++] = br(BGEU, T1, T0);
				int32_t base = la_hi(T2, memory->rom);
				ADD(T1, T1, T2);
				emitLoad(kind, A0, base, T1);
			}
			addCycles(2 + (wide ? s.n32 : s.n16)[GBA_REGION_ROM0]);
			RET();
		}
		for (int i = 0; i < n; ++i) {
			here(slow[i]);
		}
		li(T0, (uint32_t)(uintptr_t)s_memFns[kind]);
		J(light);
	}
}

// A0 = the operand the time depends on, A1 = 1 + the instruction's own wait, A2 = PC
static void emitMulStubs(int cls, const insn_t* general) {
	s.mul[cls][1] = e;
	SRAI(T0, A0, 31);
	XOR(A0, A0, T0);
	s.mul[cls][0] = e;
	SLTIU(T0, A0, 256);
	insn_t* done1 = br(BNE, T0, X0);
	ADDI(A1, A1, 1);
	SRLI(T0, A0, 16);
	insn_t* done2 = br(BEQ, T0, X0);
	ADDI(A1, A1, 1);
	SRLI(T0, A0, 24);
	insn_t* done3 = br(BEQ, T0, X0);
	ADDI(A1, A1, 1);
	here(done1);
	here(done2);
	here(done3);
	if (!cls) {
		ADD(CYC, CYC, A1);
		RET();
	} else {
		SLLI(T0, A1, 4);
		J(general);
	}
}

// A0 = lowest address, A1 = number of words, A2 = PC. Returns A0 = where they
// are in the host's memory and adds the cycles, or 0: the handler has to do it.
static insn_t* emitMultipleStub(int cls, bool store, const insn_t* general) {
	insn_t* at = e;
	SRLI(T0, A0, 24);
	ADDI(T0, T0, -GBA_REGION_IWRAM);
	ANDI(T1, A0, 3);
	OR(T0, T0, T1);
	insn_t* no[4];
	int n = 0;
	no[n++] = br(BNE, T0, X0);
	SLLI(T0, A0, 17);
	SRLI(T0, T0, 17);
	SLLI(T1, A1, 2);
	ADD(T1, T0, T1);
	LUI(T2, GBA_SIZE_IWRAM >> 12);
	no[n++] = br(BLTU, T2, T1);
	if (store) {
		// Up to 64 bytes: the first and the last page cover it
		ADDI(T1, T1, -1);
		for (int i = 0; i < 2; ++i) {
			int off = i ? T1 : T0;
			SRLI(A0, off, 11);
			SLLI(A0, A0, 2);
			int32_t pages = la_hi(T2, g_arm_bc_wram_pages + 128);
			ADD(A0, A0, T2);
			LW(A0, pages, A0);
			SRLI(T2, off, 6);
			SRL(A0, A0, T2);
			ANDI(A0, A0, 1);
			no[n++] = br(BNE, A0, X0);
		}
	}
	int32_t ram = la_hi(T2, s.gba->memory.iwram);
	ADD(A0, T0, T2);
	ADDI(A0, A0, ram);
	if (!cls) {
		ADD(CYC, CYC, A1);
		addCycles(store ? 0 : 1);
		RET();
	} else {
		if (!store) {
			ADDI(A1, A1, 1);
		}
		SLLI(T0, A1, 4);
		J(general);
	}
	for (int i = 0; i < n; ++i) {
		here(no[i]);
	}
	MV(A0, X0);
	RET();
	return at;
}

// A0 = tag. Jumps to its code, or leaves. link: A1 = the link that asks, which
// remembers the answer. self: A1 = the code that has expired. Code begins with
// its tag in A2.
static void emitDispatch(bool link, bool self) {
	SRLI(T0, A0, 1);
	SRLI(T1, A0, 10);
	XOR(T0, T0, T1);
	ANDI(T1, A0, 1);
	SLLI(T1, T1, 7);
	XOR(T0, T0, T1);
	_Static_assert(ARM_JIT_SETS == 1 << 13 && ARM_JIT_WAYS * ARM_JIT_HEADER_BYTES == 1 << 6, "table layout");
	SLLI(T0, T0, 32 - 13);
	SRLI(T0, T0, 32 - 13 - 6);
	li(T1, (uint32_t)(uintptr_t)g_arm_bc_table);
	ADD(T0, T0, T1);
	insn_t* found[ARM_JIT_WAYS - 1];
	insn_t* none = NULL;
	for (int i = 0; i < ARM_JIT_WAYS; ++i) {
		if (i) {
			ADDI(T0, T0, ARM_JIT_HEADER_BYTES);
		}
		LW(T1, 0, T0);
		if (i < ARM_JIT_WAYS - 1) {
			found[i] = br(BEQ, T1, A0);
		} else {
			none = br(BNE, T1, A0);
		}
	}
	for (int i = 0; i < ARM_JIT_WAYS - 1; ++i) {
		here(found[i]);
	}
	LW(T1, ARM_JIT_HEADER_CODE, T0);
	SLTIU(T2, T1, ARM_JIT_CODE_MIN);
	insn_t* cold = br(BNE, T2, X0);
	insn_t* same = self ? br(BEQ, T1, A1) : NULL;
	if (link) {
		{
			li(T2, (uint32_t)(uintptr_t)s_fast);
			SUB(T2, T1, T2);
			li(T0, sizeof(s_fast));
			insn_t* slow = br(BGEU, T2, T0);
			int32_t end = la_hi(T2, &s.linksEnd);
			LW(T0, end, T2);
			SW(A1, 0, T0);
			ADDI(T0, T0, 4);
			SW(T0, end, T2);
			here(slow);
		}
		SW(T1, 0, A1);
	}
	MV(A2, A0);
	JR(T1);
	here(none);
	here(cold);
	if (same) {
		here(same);
	}
}

// GBASetActiveRegion() for a branch out of the page, from code that isn't in the
// BIOS: A0 = target (kept). Adds the branch's cycles. What needs more
// than new pointers goes to C: pages that aren't in memory, idle loops, the BIOS
// and invalid addresses. The prefetch words stay as they are: before anything
// reads them they are fetched anew, except those of the BIOS.
static insn_t* emitHop(bool thumb) {
	struct GBA* gba = s.gba;
	struct GBAMemory* memory = &gba->memory;
	const uint32_t step = thumb ? WORD_SIZE_THUMB : WORD_SIZE_ARM;
	const uint8_t* n = thumb ? s.n16 : s.n32;
	const uint8_t* sq = thumb ? s.s16 : s.s32;
	insn_t* slow[8];
	int nSlow = 0;
	insn_t* at = e;
	SRLI(T0, A0, 24);
	if (!thumb) {
		ANDI(T1, A0, 3);
		slow[nSlow++] = br(BNE, T1, X0);
	}
	if (gba->idleOptimization >= IDLE_LOOP_REMOVE && gba->idleLoop != GBA_IDLE_LOOP_NONE) {
		li(T1, gba->idleLoop);
		slow[nSlow++] = br(BEQ, A0, T1);
	}
	if (gba->idleOptimization >= IDLE_LOOP_DETECT) {
		int32_t active = la_hi(T1, &memory->activeRegion);
		LW(T1, active, T1);
		insn_t* other = br(BNE, T1, T0);
		int32_t jumpAt = la_hi(T1, &gba->lastJump);
		LW(T1, jumpAt, T1);
		slow[nSlow++] = br(BEQ, T1, A0);
		int32_t count = la_hi(T1, &gba->idleDetectionStep);
		SW(X0, count, T1);
		here(other);
	}
	ADDI(T1, T0, -GBA_REGION_ROM0);
	SLTIU(T1, T1, 2);
	insn_t* wram = br(BEQ, T1, X0);

	bool paged = false;
#ifdef MGBA_ROM_CACHE
	paged = g_rom_cache_fast_mask != 0;
	if (paged) {
		rom_cache_t* cache = rom_cache_get();
		uint32_t pages = s.romSize >> ROM_CACHE_PAGE_SHIFT;
		if (pages > cache->rom_pages) {
			pages = cache->rom_pages; // behind it is padding
		}
		SLLI(A2, A0, 7);
		SRLI(A2, A2, 7 + ROM_CACHE_PAGE_SHIFT);
		li(T1, pages);
		slow[nSlow++] = br(BGEU, A2, T1);
		SLLI(T2, A2, 1);
		int32_t map = la_hi(T1, cache->page_to_slot);
		ADD(T2, T2, T1);
		LH(T2, map, T2);
		slow[nSlow++] = br(BLT, T2, X0); // not in memory
		if (cache->slot_count < cache->rom_pages + 1) {
			// Not all of the ROM fits: keep the order of use, and this page
			int32_t exec = la_hi(T1, rom_cache_exec_page());
			SW(A2, exec, T1);
			int32_t counter = la_hi(T1, &cache->lru_counter);
			LW(A2, counter, T1);
			ADDI(A2, A2, 1);
			SW(A2, counter, T1);
			SLLI(A1, T2, 2);
			int32_t used = la_hi(T1, cache->slot_last_used);
			ADD(A1, A1, T1);
			SW(A2, used, A1);
		}
		SLLI(T2, T2, ROM_CACHE_PAGE_SHIFT);
		li(T1, (uint32_t)(uintptr_t)cache->base);
		ADD(T2, T2, T1);
		SW(T2, CPU_MEM(activeRegion), CPU);
		li(T2, ROM_CACHE_PAGE_MASK & -step);
		SW(T2, CPU_MEM(activeMask), CPU);
		LUI(T1, ROM_CACHE_PAGE_SIZE >> 12);
		SRLI(T2, A0, ROM_CACHE_PAGE_SHIFT);
		SLLI(T2, T2, ROM_CACHE_PAGE_SHIFT);
		int32_t lo = la_hi(A2, &g_rom_cache_pc_lo);
		SW(T2, lo, A2);
		ADD(T2, T2, T1);
		int32_t hi = la_hi(A2, &g_rom_cache_pc_hi);
		SW(T2, hi, A2);
	}
#endif
	if (!paged) {
		SLLI(A2, A0, 7);
		SRLI(A2, A2, 7);
		li(T1, s.romSize);
		slow[nSlow++] = br(BGEU, A2, T1);
		int32_t rom = la_hi(T1, &memory->rom);
		LW(T1, rom, T1);
		SW(T1, CPU_MEM(activeRegion), CPU);
		li(T1, memory->romMask & -step);
		SW(T1, CPU_MEM(activeMask), CPU);
	}
	insn_t* ends[2];
	insn_t* same = NULL;
	for (int i = 0; i < 3; ++i) {
		static const uint8_t regions[] = {GBA_REGION_ROM0, GBA_REGION_IWRAM, GBA_REGION_EWRAM};
		int region = regions[i];
		if (i) {
			here(wram);
			ADDI(T1, T0, -region);
			insn_t* not = br(BNE, T1, X0);
			if (i == 1) {
				wram = not;
			} else {
				slow[nSlow++] = not;
			}
			li(T1, (uint32_t)(uintptr_t)(i == 1 ? memory->iwram : memory->wram));
			SW(T1, CPU_MEM(activeRegion), CPU);
			li(T1, ((i == 1 ? GBA_SIZE_IWRAM : GBA_SIZE_EWRAM) - 1) & -step);
			SW(T1, CPU_MEM(activeMask), CPU);
			if (paged) {
				int32_t lo = la_hi(T1, &g_rom_cache_pc_lo);
				SW(X0, lo, T1);
				li(T2, 0xFFFFFFFFu);
				int32_t hi = la_hi(T1, &g_rom_cache_pc_hi);
				SW(T2, hi, T1);
			}
		}
		addCycles(2 + n[region] + sq[region]);
		int32_t active = la_hi(T1, &memory->activeRegion);
		if (!i) {
			LW(T2, active, T1);
			same = br(BEQ, T2, T0);
		}
		SW(T0, active, T1);
		li(T1, s.s32[region]);
		SW(T1, CPU_MEM(activeSeqCycles32), CPU);
		li(T1, s.s16[region]);
		SW(T1, CPU_MEM(activeSeqCycles16), CPU);
		li(T1, s.n32[region]);
		SW(T1, CPU_MEM(activeNonseqCycles32), CPU);
		li(T1, s.n16[region]);
		SW(T1, CPU_MEM(activeNonseqCycles16), CPU);
		if (i < 2) {
			ends[i] = jump();
		}
	}
	here(ends[0]);
	here(ends[1]);
	here(same);
	int32_t jumpAt = la_hi(T1, &gba->lastJump);
	SW(A0, jumpAt, T1);
	int32_t lastPc = la_hi(T1, &memory->lastPrefetchedPc);
	SW(X0, lastPc, T1);
	RET();

	while (nSlow) {
		here(slow[--nSlow]);
	}
	SW(RA, F_RA2, SP);
	MV(A1, A0);
	li(T0, (uint32_t)(uintptr_t)_branchFar);
	CALL(s.call);
	LW(RA, F_RA2, SP);
	RET();
	return at;
}

// The bookkeeping of GBASetActiveRegion() for a branch inside the page, A0 =
// target. Returns the way out for what C has to look at; it comes back to *done.
static insn_t* s_branchSlow[2];
static insn_t* emitBranchNear(int kind) {
	struct GBA* gba = s.gba;
	s_branchSlow[0] = s_branchSlow[1] = NULL;
	bool idle = kind != KIND_BIOS; // no idle loops are looked for there
	if (idle && gba->idleOptimization >= IDLE_LOOP_REMOVE && gba->idleLoop != GBA_IDLE_LOOP_NONE) {
		li(T0, gba->idleLoop);
		s_branchSlow[0] = br(BEQ, A0, T0);
	}
	int32_t jumpAt = la_hi(T0, &gba->lastJump);
	insn_t* counted = NULL;
	if (idle && gba->idleOptimization >= IDLE_LOOP_DETECT) {
		int32_t step = la_hi(A1, &gba->idleDetectionStep);
		LW(T1, jumpAt, T0);
		s_branchSlow[1] = br(BEQ, T1, A0);
		SW(X0, step, A1);
		counted = e;
	}
	SW(A0, jumpAt, T0);
	int32_t lastPc = la_hi(T0, &gba->memory.lastPrefetchedPc);
	SW(X0, lastPc, T0);
	return counted;
}
static void emitBranchNearSlow(const insn_t* counted, const insn_t* done) {
	if (s_branchSlow[1]) {
		here(s_branchSlow[1]);
		int32_t step = la_hi(A1, &s.gba->idleDetectionStep);
		LW(T1, step, A1);
		SLTIU(T1, T1, 2);
		brTo(BEQ, T1, X0, counted);
	}
	if (s_branchSlow[0]) {
		here(s_branchSlow[0]);
	}
	if (s_branchSlow[0] || s_branchSlow[1]) {
		SW(T2, F_LINK, SP);
		MV(A1, A0);
		li(T0, (uint32_t)(uintptr_t)_branchSlow);
		CALL(s.call);
		LW(T2, F_LINK, SP);
		J(done);
	}
}

// Branches to a known address inside the page: T2 = the link's words
static void emitBranchGo(bool thumb, int kind) {
	int region = s_kindRegion[kind];
	int32_t n = thumb ? s.n16[region] : s.n32[region], sq = thumb ? s.s16[region] : s.s32[region];
	s.branchGo[thumb][kind] = e;
	LW(A2, 4, T2);
	ANDI(A0, A2, -2);
	const insn_t* counted = emitBranchNear(kind);
	const insn_t* done = e;
	LW(T0, 0, T2);
	addCycles(1 + sq + 2 + n + sq);
	JR(T0);
	emitBranchNearSlow(counted, done);
}

// To any address, in A0. T2 = the instruction's own cycles, A2 = an address in
// the running code's page.
static void emitBranchReg(bool thumb, int kind, const insn_t* far) {
	int region = s_kindRegion[kind];
	int32_t n = thumb ? s.n16[region] : s.n32[region], sq = thumb ? s.s16[region] : s.s32[region];
	int shift = kind == KIND_ROM ? 16 : 24;
	s.bx[thumb][kind] = e;
	ANDI(T0, A0, thumb ? 1 : 3);
	insn_t* mode = br(thumb ? BEQ : BNE, T0, X0);
	s.reg[thumb][kind] = e;
	if (thumb) {
		ANDI(A0, A0, -2);
	}
	SRLI(T0, A0, shift);
	SRLI(T1, A2, shift);
	brTo(BNE, T0, T1, far);
	const insn_t* counted = emitBranchNear(kind);
	const insn_t* done = e;
	ADD(CYC, CYC, T2);
	addCycles(2 + n + sq);
	if (thumb) {
		ORI(A0, A0, 1);
	}
	J(s.dispatch);
	emitBranchNearSlow(counted, done);
	here(mode);
	SW(T2, F_EXTRA, SP);
	MV(A1, A0);
	li(T0, (uint32_t)(uintptr_t)_branchMode);
	CALL(s.call);
	LW(T2, F_EXTRA, SP);
	ADD(CYC, CYC, T2);
	J(s.dispatch);
}

// Out of the page, to a known address: T2 = the link's words
static void emitFarGo(bool thumb, int kind, const insn_t* hop) {
	int region = s_kindRegion[kind];
	s.farGo[thumb][kind] = e;
	LW(A0, 4, T2);
	SW(T2, F_LINK, SP);
	if (thumb) {
		ANDI(A0, A0, -2);
	}
	CALL(hop);
	LW(T2, F_LINK, SP);
	addCycles(1 + (thumb ? s.s16 : s.s32)[region]);
	LW(A2, 4, T2);
	LW(T0, 0, T2);
	JR(T0);
}

static void emitStubs(void) {

	// Enter: A0 = cpu, A1 = code, A2 = what the code expects there
	static const uint8_t saved[] = {RA, S0, S1, S2, S3, S4, S5, S6, S7, S8, S9, S10, S11};
	g_arm_jit_enter = (const struct ARMJitStop* (*)(struct ARMCore*, uint32_t, uint32_t))(uintptr_t)e;
	ADDI(SP, SP, -FRAME);
	for (unsigned i = 0; i < sizeof(saved); ++i) {
		SW(saved[i], i == 0 ? 100 : 4 * (int)(i - 1), SP);
	}
	MV(CPU, A0);
	li(STUBS, s.stubs);
	emitFill();
	JR(A1);

	// Leave: A0 = tag
	s.exitPc = e;
	ANDI(T0, A0, 1);
	XORI(T1, T0, 1);
	SLLI(T1, T1, 1);
	NOT(T1, T1);
	AND(A0, A0, T1); // ARM: without bit 1, which is not part of the address
	SUB(A0, A0, T0);
	SLLI(T0, T0, 1);
	SUB(A0, A0, T0);
	ADDI(A0, A0, 4);
	SW(A0, CPU_GPR(ARM_PC), CPU);
	s.exitNull = e;
	MV(A0, X0);
	insn_t* leave = e;
	emitSpill();
	insn_t* unwind = e; // the guest's state is in memory
	for (unsigned i = 0; i < sizeof(saved); ++i) {
		LW(saved[i], i == 0 ? 100 : 4 * (int)(i - 1), SP);
	}
	ADDI(SP, SP, FRAME);
	RET();

	// Stop inside a block: RA = its halfword behind the block, T2 = the tag's word
	s.stop = e;
	LHU(A0, 0, RA);
	LW(T0, 0, T2);
	int32_t stopped = la_hi(A2, &s_stopped);
	ADDI(A2, A2, stopped);
	SW(T0, offsetof(struct ARMJitStop, tag), A2);
	ANDI(T1, A0, 0xFF);
	SUB(CYC, CYC, T1);
	SRLI(T1, A0, 8);
	ANDI(T1, T1, 15);
	SW(T1, offsetof(struct ARMJitStop, index), A2);
	ADDI(T1, T1, 1);
	ANDI(T2, T0, 1);
	SUB(T0, T0, T2);
	XORI(T2, T2, 1);
	SLLI(A1, T2, 1);
	NOT(A1, A1);
	AND(T0, T0, A1);
	SLL(T1, T1, T2);
	SLLI(T1, T1, 1);
	ADD(T0, T0, T1); // + (insn + 1) * 2 or 4
	SW(T0, CPU_GPR(ARM_PC), CPU);
	MV(A0, A2);
	J(leave);

	// Links: T2 = their words from linkWords()
	s.go = e;
	LW(T0, 0, T2);
	LW(A2, 4, T2);
	JR(T0);

	s.dispatch = e;
	emitDispatch(false, false);
	J(s.exitPc);
	s.resolve = e;
	LW(A0, 4, T2);
	MV(A1, T2);
	emitDispatch(true, false);
	J(s.exitPc);
	// The code of a block in RAM is no longer valid: A2 = its tag, T2 = a word with
	// the distance to its beginning
	s.expired = e;
	LW(T0, 0, T2);
	SUB(A1, T2, T0);
	MV(A0, A2);
	emitDispatch(false, true);
	J(s.exitPc);

	// Go on where a handler left the PC
	s.dispatchMem = e;
	LW(A0, CPU_GPR(ARM_PC), CPU);
	LBU(T0, CPU_PSR, CPU);
	SRLI(T0, T0, 5);
	ANDI(T0, T0, 1); // Thumb
	SLLI(T1, T0, 1);
	ADD(A0, A0, T1);
	ADDI(A0, A0, -4);
	ANDI(T1, T0, 1);
	XORI(T1, T1, 1);
	SLLI(T1, T1, 1);
	ORI(T1, T1, 1);
	NOT(T1, T1); // ~1 or ~3
	AND(A0, A0, T1);
	OR(A0, A0, T0);
	J(s.dispatch);

	// Calls C with all of the guest's state in place: T0 = function, A1 = its
	// second argument, A2 = PC. Returns A0 from it.
	s.call = e;
	SW(RA, F_RA, SP);
	SW(A2, CPU_GPR(ARM_PC), CPU);
	SW(A2, F_PC, SP);
	MV(A2, T0);
	emitSpill();
	MV(A0, CPU);
	JALR(RA, A2);
	emitFill();
	int32_t stale = la_hi(T0, &g_arm_jit_stale);
	LBU(T0, stale, T0);
	insn_t* fine = br(BEQ, T0, X0);
	LW(T0, CPU_CYCLES, CPU);
	SW(T0, CPU_NEXT, CPU);
	MV(CYC, X0);
	here(fine);
	LW(RA, F_RA, SP);
	LW(A2, F_PC, SP);
	RET();

	// An instruction for its handler: A2 = PC
	s.handler = e;
	li(T0, (uint32_t)(uintptr_t)_handler);
	J(s.call);

	// The same as the end of the translated code (to be jumped to), for what may set N
	// and Z at once: the flags must not come back into our registers, which can't hold that
	s.handlerExit = e;
	li(T0, (uint32_t)(uintptr_t)_handler);
	insn_t* callExit = e;
	SW(A2, CPU_GPR(ARM_PC), CPU);
	MV(A2, T0);
	emitSpill();
	MV(A0, CPU);
	JALR(RA, A2);
	MV(A0, X0);
	J(unwind);

	insn_t* light = emitLightCall();
	insn_t* general = s.prefetch ? emitStallGeneral() : NULL;
	for (int cls = s.prefetch ? 1 : 0; cls >= 0; --cls) {
		emitMemStubs(cls, general, light);
		emitMulStubs(cls, general);
		s.ldm[cls] = emitMultipleStub(cls, false, general);
		s.stm[cls] = emitMultipleStub(cls, true, general);
	}
	for (int thumb = 1; thumb >= 0; --thumb) {
		for (int kind = 2; kind >= 0; --kind) {
			emitBranchGo(thumb, kind);
		}
	}
	for (int thumb = 1; thumb >= 0; --thumb) {
		insn_t* hop = emitHop(thumb);
		insn_t* far = e;
		SW(T2, F_EXTRA, SP);
		CALL(hop);
		LW(T2, F_EXTRA, SP);
		if (thumb) {
			ORI(A0, A0, 1);
		} else {
			ANDI(A0, A0, -4);
		}
		ADD(CYC, CYC, T2);
		J(s.dispatch);
		for (int kind = 2; kind >= 0; --kind) {
			emitFarGo(thumb, kind, hop);
			emitBranchReg(thumb, kind, far);
		}
	}
	for (int thumb = 1; thumb >= 0; --thumb) {
		emitBranchGo(thumb, KIND_BIOS);
	}
	s.handlerBios = e;
	li(T0, (uint32_t)(uintptr_t)_handlerBios);
	J(s.call);
	s.handlerBiosExit = e;
	li(T0, (uint32_t)(uintptr_t)_handlerBios);
	J(callExit);
}

// ---- translation ----

static struct {
	const struct ARMJitBlock* block;
	insn_t* entry;
	uint32_t start;   // guest address
	bool thumb;
	uint32_t step;
	uint32_t region;
	int cls;
	int kind;
	bool plain;       // one of the ROM's mirrors, with wait states of its own: see kindHere()
	int32_t n, sq;    // N and S of a fetch
	// Exits written behind the code
	struct {
		insn_t* at;
		uint16_t cost;
		uint8_t insn;
	} stops[MAX_INSNS + 2];
	unsigned nStops;
	struct {
		insn_t* at;
		insn_t* back;  // NULL: the handler has branched
		int32_t own;   // cycles that are added at `back` again
	} calls[MAX_INSNS + 2];
	unsigned nCalls;
	insn_t* expired;
	struct Middle middles[MAX_INSNS];
	bool a2Known;     // A2 holds a2: the tag, or the PC of the last instruction that needed it
	uint32_t a2;
} b;

static inline uint32_t insnAt(unsigned i) {
	return b.thumb ? ((const uint16_t*)b.block->code)[i] : ((const insn_t*)b.block->code)[i];
}
static inline uint32_t addrOf(unsigned i) {
	return b.start + i * b.step;
}
// gprs[ARM_PC] while the instruction runs
static inline uint32_t pcOf(unsigned i) {
	return addrOf(i) + 2 * b.step;
}

static void liPc(unsigned i) {
	uint32_t pc = pcOf(i);
	if (!b.a2Known) {
		li(A2, pc);
	} else if (pc != b.a2) {
		ADDI(A2, A2, (int32_t)(pc - b.a2));
	}
	b.a2Known = true;
	b.a2 = pc;
}

// An address close to the block
static void liNear(int d, uint32_t v) {
	int32_t delta = (int32_t)(v - b.a2);
	if (b.a2Known && fits12(delta) && !fits12((int32_t)v)) {
		ADDI(d, A2, delta);
	} else {
		li(d, v);
	}
}

enum {
	K_FIXED,  // costs 1 + S + extra
	K_VAR,    // adds a part of its cost as it runs
	K_CALL,   // left to its handler
	K_TERM,   // ends the block
	K_LEAVE   // ends it too, but left to its handler, whatever that does
};

struct Info {
	uint8_t kind;
	uint8_t uses;  // flags
	uint8_t kills; // flags it surely sets
	uint8_t extra;
	bool literal;  // a load of a constant
	uint32_t value;
};

// The word a PC-relative load gets from ROM. Not the GPIO port, which changes.
static bool romLiteral(struct ARMCore* cpu, uint32_t address, uint32_t* value) {
	uint32_t region = address >> 24;
	uint32_t offset = address & (GBA_SIZE_ROM0 - 1);
	if (region < GBA_REGION_ROM0 || region > GBA_REGION_ROM0_EX || (address & 3) || offset + 4 > s.romSize ||
	    (offset >= 0xC0 && offset < 0xD0) || s.gba->memory.agbPrintBuffer) {
		return false;
	}
	*value = cpu->memory.load32(cpu, address, NULL);
	return true;
}

static struct Info thumbInfo(struct ARMCore* cpu, uint32_t op, unsigned i) {
	struct Info r = {K_FIXED, 0, 0, 0, false, 0};
	switch (op >> 12) {
		case 0:
			r.kills = (op & 0x0FC0) ? FLAG_NZ | FLAG_C : FLAG_NZ;
			return r;
		case 1: r.kills = op < 0x1800 ? FLAG_NZ | FLAG_C : FLAG_ALL; return r;
		case 2: r.kills = op < 0x2800 ? FLAG_NZ : FLAG_ALL; return r;
		case 3: r.kills = FLAG_ALL; return r;
		case 4:
			if (op < 0x4400) {
				unsigned alu = op >> 6 & 15;
				r.kills = FLAG_NZ;
				if (alu == 5 || alu == 6) {
					r.uses = FLAG_C;
				}
				if (alu == 5 || alu == 6 || (alu >= 9 && alu <= 11)) {
					r.kills = FLAG_ALL;
				}
				if ((alu >= 2 && alu <= 4) || alu == 7) {
					r.extra = 1;
				}
				if (alu == 13) {
					r.kind = K_VAR;
				}
			} else if (op < 0x4700) {
				unsigned rd = (op & 7) | (op >> 4 & 8);
				if ((op & 0x0300) == 0x0100) {
					r.kills = FLAG_ALL;
					if (rd == ARM_PC || (op >> 3 & 15) == ARM_PC) {
						r.kind = K_LEAVE;
					}
				} else if (rd == ARM_PC) {
					r.kind = K_TERM;
				}
			} else if (op < 0x4800) {
				r.kind = K_TERM;
			} else {
				uint32_t address = (pcOf(i) & ~3u) + ((op & 0xFF) << 2);
				r.literal = romLiteral(cpu, address, &r.value);
				if (r.literal) {
					r.extra = (uint8_t)(2 + s.n32[GBA_REGION_ROM0] + b.n - b.sq);
				} else {
					r.kind = K_VAR;
				}
			}
			return r;
		case 10: return r;
		case 11:
			if ((op & 0xFF00) == 0xB000) {
				return r;
			}
			if ((op & 0xFF00) == 0xBD00) {
				r.kind = K_TERM;
			} else if ((op & 0xF600) == 0xB400 && (op & 0x1FF)) {
				r.kind = K_VAR;
			} else {
				r.kind = K_LEAVE;
			}
			return r;
		case 12: r.kind = (op & 0xFF) ? K_VAR : K_LEAVE; return r;
		case 13:
		case 14:
			r.kind = op >= 0xE800 && op < 0xF000 ? K_LEAVE : K_TERM;
			return r;
		case 15: r.kind = op & 0x800 ? K_TERM : K_FIXED; return r;
		default: r.kind = K_VAR; return r;
	}
}

static uint8_t condUses(unsigned cond) {
	static const uint8_t uses[16] = {FLAG_NZ, FLAG_NZ, FLAG_C, FLAG_C, FLAG_NZ, FLAG_NZ, FLAG_V, FLAG_V,
	                                 FLAG_NZ | FLAG_C, FLAG_NZ | FLAG_C, FLAG_NZ | FLAG_V, FLAG_NZ | FLAG_V,
	                                 FLAG_NZ | FLAG_V, FLAG_NZ | FLAG_V, 0, 0};
	return uses[cond];
}

static struct Info armInfo(struct ARMCore* cpu, uint32_t op, unsigned i) {
	struct Info r = {K_FIXED, 0, 0, 0, false, 0};
	unsigned cond = op >> 28;
	unsigned rn = op >> 16 & 15, rd = op >> 12 & 15, rs = op >> 8 & 15, rm = op & 15;
	if (cond == 15) {
		return r; // never runs
	}
	r.uses = condUses(cond);
	switch (op >> 25 & 7) {
		case 0:
			if ((op & 0x90) == 0x90) {
				if (op & 0x60) {
					if (rd == ARM_PC && (op & 0x00100000)) {
						r.kind = K_TERM;
					} else if (!(op & 0x00100000) && (op & 0x40)) {
						r.kind = K_LEAVE; // not in ARMv4
					} else if (rd == ARM_PC || (!(op & 0x00400000) && rm == ARM_PC) ||
					           (!(op & 0x01000000) && (op & 0x00200000))) {
						r.kind = rn == ARM_PC ? K_LEAVE : K_CALL;
					} else {
						r.kind = K_VAR;
						if (rn == ARM_PC && ((op & 0x00200000) || !(op & 0x01000000))) {
							r.kind = K_LEAVE;
						}
					}
				} else if ((op & 0x0F800000) == 0x00800000) {
					r.kind = rn == ARM_PC || rd == ARM_PC || rs == ARM_PC || rm == ARM_PC || rn == rd ? K_CALL : K_VAR;
				} else if ((op & 0x0FC00000) == 0) {
					r.kind = rn == ARM_PC || rs == ARM_PC || rm == ARM_PC || ((op & 0x00200000) && rd == ARM_PC) ? K_CALL
					                                                                                           : K_VAR;
				} else if ((op & 0x0FB00F00) == 0x01000000) {
					r.kind = rd == ARM_PC ? K_LEAVE : K_CALL; // SWP
				} else {
					r.kind = K_LEAVE;
				}
				if (rd == ARM_PC && r.kind == K_CALL && !(op & 0x60)) {
					r.kind = K_TERM; // the block cache ends the block here
				}
				if (r.kind == K_VAR && !(op & 0x60) && (op & 0x00100000)) {
					r.kills = FLAG_NZ;
				}
				break;
			}
			// Fall through
		case 1: {
			unsigned alu = op >> 21 & 15;
			bool set = op & 0x00100000;
			if (rd == ARM_PC) {
				r.kind = K_TERM;
				break;
			}
			if (alu >= 8 && alu < 12 && !set) {
				if ((op & 0x0FBF0FFF) == 0x010F0000) {
					r.kind = K_CALL; // MRS
				} else if ((op & 0x0FB00000) == 0x01200000 || (op & 0x0FB00000) == 0x03200000) {
					r.kind = K_TERM; // MSR
				} else {
					r.kind = K_LEAVE;
				}
				break;
			}
			bool byReg = !(op & 0x02000000) && (op & 0x10);
			if (byReg) {
				r.extra = 1;
				if (rn == ARM_PC || rm == ARM_PC || rs == ARM_PC) {
					r.kind = K_CALL;
					break;
				}
			}
			bool logic = alu < 2 || alu == 8 || alu == 9 || alu >= 12;
			if (alu >= 5 && alu <= 7) {
				r.uses |= FLAG_C;
			}
			if ((op & 0x02000FF0) == 0x060) {
				r.uses |= FLAG_C; // RRX
			}
			if (set) {
				bool noCarry = (op & 0x02000000) ? !(op & 0xF00) : byReg || !(op & 0xFF0);
				r.kills = logic ? (noCarry ? FLAG_NZ : FLAG_NZ | FLAG_C) : FLAG_ALL;
			}
			break;
		}
		case 2:
		case 3: {
			bool load = op & 0x00100000;
			bool writeback = !(op & 0x01000000) || (op & 0x00200000);
			if ((op & 0x02000010) == 0x02000010 || (rn == ARM_PC && writeback)) {
				r.kind = K_LEAVE;
			} else if (load && rd == ARM_PC) {
				r.kind = K_TERM;
			} else if (rd == ARM_PC || (!(op & 0x01000000) && (op & 0x00200000)) ||
			           ((op & 0x02000000) && rm == ARM_PC)) {
				r.kind = K_CALL;
			} else {
				r.kind = K_VAR;
				if ((op & 0x0F7F0000) == 0x051F0000) {
					uint32_t offset = op & 0xFFF;
					uint32_t address = op & 0x00800000 ? pcOf(i) + offset : pcOf(i) - offset;
					r.literal = cond == 14 && !(op & 0x00400000) && romLiteral(cpu, address, &r.value);
					if (r.literal) {
						r.kind = K_FIXED;
						r.extra = (uint8_t)(2 + s.n32[GBA_REGION_ROM0] + b.n - b.sq);
					}
				}
				if ((op & 0x02000FF0) == 0x02000060) {
					r.uses |= FLAG_C;
				}
			}
			break;
		}
		case 4:
			if (!(op & 0xFFFF) || rn == ARM_PC) {
				r.kind = K_LEAVE;
			} else if ((op & 0x00108000) == 0x00108000) {
				r.kind = K_TERM;
			} else if (op & 0x00408000) {
				r.kind = K_CALL;
			} else {
				r.kind = K_VAR;
			}
			break;
		case 5: r.kind = K_TERM; break;
		case 7: r.kind = (op & 0x01000000) ? K_TERM : K_LEAVE; break;
		default: r.kind = K_LEAVE; break;
	}
	if (cond != 14) {
		r.kills = 0;
		if (r.kind == K_FIXED && r.extra) {
			r.kind = K_VAR; // costs less if it doesn't run
		}
	}
	return r;
}

// Branches taken if the condition is false; returns how many
static unsigned emitUnless(unsigned cond, insn_t** out) {
	switch (cond) {
		case 0x0: out[0] = brShort(BNE, NZ, X0); return 1;
		case 0x1: out[0] = brShort(BEQ, NZ, X0); return 1;
		case 0x2: out[0] = brShort(BEQ, CF, X0); return 1;
		case 0x3: out[0] = brShort(BNE, CF, X0); return 1;
		case 0x4: out[0] = brShort(BGE, NZ, X0); return 1;
		case 0x5: out[0] = brShort(BLT, NZ, X0); return 1;
		case 0x6: out[0] = brShort(BGE, VF, X0); return 1;
		case 0x7: out[0] = brShort(BLT, VF, X0); return 1;
		case 0x8:
			out[0] = brShort(BEQ, CF, X0);
			out[1] = brShort(BEQ, NZ, X0);
			return 2;
		case 0x9:
			SLTU(T0, X0, NZ);
			AND(T0, T0, CF);
			out[0] = brShort(BNE, T0, X0);
			return 1;
		case 0xA:
			XOR(T0, NZ, VF);
			out[0] = brShort(BLT, T0, X0);
			return 1;
		case 0xB:
			XOR(T0, NZ, VF);
			out[0] = brShort(BGE, T0, X0);
			return 1;
		case 0xC:
			out[0] = brShort(BEQ, NZ, X0);
			XOR(T0, NZ, VF);
			out[1] = brShort(BLT, T0, X0);
			return 2;
		case 0xD: {
			XOR(T0, NZ, VF);
			insn_t* yes = brShort(BLT, T0, X0);
			out[0] = brShort(BNE, NZ, X0);
			here(yes);
			return 1;
		}
		default: return 0;
	}
}

// d = m + n or m - n, with flags. d < 0: only the flags. imm: n is a constant 0-2047.
static void emitArith(bool sub, int d, int m, int n, int32_t imm, unsigned live) {
	bool isImm = n < 0;
	if (!(live & (FLAG_C | FLAG_V)) || isImm) {
		int res = d >= 0 && (d != m || !(live & (FLAG_C | FLAG_V))) ? d : T0;
		if (isImm) {
			ADDI(res, m, sub ? -imm : imm);
		} else if (sub) {
			SUB(res, m, n);
		} else {
			ADD(res, m, n);
		}
		if (live & FLAG_C) {
			if (sub) {
				SLTIU(CF, m, imm);
				XORI(CF, CF, 1);
			} else {
				SLTU(CF, res, m);
			}
		}
		if (live & FLAG_V) {
			NOT(T1, sub ? res : m);
			AND(VF, sub ? m : res, T1);
		}
		if (d >= 0) {
			MV(d, res);
		}
		if (live & FLAG_NZ) {
			MV(NZ, res);
		}
		return;
	}
	if (sub) {
		SUB(T0, m, n);
	} else {
		ADD(T0, m, n);
	}
	if (live & FLAG_C) {
		if (sub) {
			SLTU(CF, m, n);
			XORI(CF, CF, 1);
		} else {
			SLTU(CF, T0, m);
		}
	}
	if (live & FLAG_V) {
		XOR(T1, m, n);
		XOR(T2, m, T0);
		if (!sub) {
			NOT(T1, T1);
		}
		AND(VF, T1, T2);
	}
	if (d >= 0) {
		MV(d, T0);
	}
	if (live & FLAG_NZ) {
		MV(NZ, T0);
	}
}

// d = m + n + C or m - n - !C
static void emitArithCarry(bool sub, int d, int m, int n, unsigned live) {
	if (sub) {
		XORI(T2, CF, 1);
		SUB(T0, m, n);
		SUB(T0, T0, T2);
		if (live & FLAG_C) {
			// !(m < n || (m == n && !C))
			SUB(T1, m, n);
			SLTIU(T1, T1, 1);
			AND(T2, T1, T2);
			SLTU(T1, m, n);
			OR(T1, T1, T2);
			XORI(CF, T1, 1);
		}
	} else {
		ADD(T0, m, n);
		ADD(T0, T0, CF);
		if (live & FLAG_C) {
			OR(T1, m, n);
			NOT(T2, T0);
			AND(T1, T1, T2);
			AND(T2, m, n);
			OR(T1, T1, T2);
			SRLI(CF, T1, 31);
		}
	}
	if (live & FLAG_V) {
		XOR(T1, m, n);
		XOR(T2, m, T0);
		if (!sub) {
			NOT(T1, T1);
		}
		AND(VF, T1, T2);
	}
	MV(d, T0);
	if (live & FLAG_NZ) {
		MV(NZ, T0);
	}
}

enum { LSL, LSR, ASR, ROR_ };

// out = val shifted by the low byte of `by` (T0-T2 and A0 used, out may be val). The carry stays for 0.
static void emitShiftByReg(int type, int out, int val, int by, bool carry) {
	ANDI(T2, by, 0xFF);
	int res = carry ? A0 : out;
	switch (type) {
		case LSL:
		case LSR:
			SLTIU(T1, T2, 32);
			SUB(T1, X0, T1);
			if (type == LSL) {
				SLL(T0, val, T2);
			} else {
				SRL(T0, val, T2);
			}
			AND(res, T0, T1);
			break;
		case ASR: {
			SLTIU(T1, T2, 32);
			MV(T0, T2);
			insn_t* small = br(BNE, T1, X0);
			ADDI(T0, X0, 31);
			here(small);
			SRA(res, val, T0);
			break;
		}
		default:
			SUB(T1, X0, T2);
			SRL(T0, val, T2);
			SLL(T1, val, T1);
			OR(res, T0, T1);
			break;
	}
	if (!carry) {
		return;
	}
	insn_t* zero = br(BEQ, T2, X0);
	if (type == LSL) {
		ADDI(T0, X0, 32);
		SUB(T0, T0, T2);
		SRL(CF, val, T0);
		ANDI(CF, CF, 1);
		insn_t* ok = br(BGE, T0, X0);
		ADDI(CF, X0, 0);
		here(ok);
	} else if (type == LSR) {
		ADDI(T0, T2, -1);
		SRL(CF, val, T0);
		ANDI(CF, CF, 1);
		SLTIU(T0, T0, 32);
		SUB(T0, X0, T0);
		AND(CF, CF, T0);
	} else if (type == ASR) {
		ADDI(T0, T2, -1);
		SLTIU(T1, T0, 32);
		insn_t* ok = br(BNE, T1, X0);
		ADDI(T0, X0, 31);
		here(ok);
		SRL(CF, val, T0);
		ANDI(CF, CF, 1);
	} else {
		ADDI(T0, T2, -1);
		SRL(CF, val, T0);
		ANDI(CF, CF, 1);
	}
	here(zero);
	MV(out, A0);
}

// out = val shifted by an instruction's constant (0 as the ARM means it).
// val is read before CF and out are written; they may be the same.
static void emitShiftConst(int type, int out, int val, unsigned n, bool carry) {
	if (type == LSL && n == 0) {
		MV(out, val);
		return;
	}
	if (type == ROR_ && n == 0) {
		SLLI(T0, CF, 31);
		if (carry) {
			ANDI(CF, val, 1);
		}
		SRLI(T1, val, 1);
		OR(out, T0, T1);
		return;
	}
	if (carry) {
		unsigned bit = type == LSL ? 32 - n : n ? n - 1 : 31;
		if (bit == 31) {
			SRLI(CF, val, 31);
		} else if (bit == 0) {
			ANDI(CF, val, 1);
		} else {
			SRLI(CF, val, (int)bit);
			ANDI(CF, CF, 1);
		}
	}
	switch (type) {
		case LSL: SLLI(out, val, (int)n); break;
		case LSR:
			if (n) {
				SRLI(out, val, (int)n);
			} else {
				ADDI(out, X0, 0);
			}
			break;
		case ASR: SRAI(out, val, n ? (int)n : 31); break;
		default:
			SRLI(T0, val, (int)n);
			SLLI(T1, val, (int)(32 - n));
			OR(out, T0, T1);
			break;
	}
}

static void setNZ(int reg, unsigned live) {
	if (live & FLAG_NZ) {
		MV(NZ, reg);
	}
}

// A0 = address (A1 = value) are set
static void emitAccess(int kind, unsigned i, int d) {
	liPc(i);
	CALL(s.mem[b.cls][kind]);
	if (kind < ST32) {
		MV(d, A0);
	}
}

// own: what the caller adds to the cycles after the instruction, which the
// handler has added too. A2 = PC at `at`.
static void emitCallLater(insn_t* at, insn_t* back, int32_t own) {
	b.calls[b.nCalls].at = at;
	b.calls[b.nCalls].back = back;
	b.calls[b.nCalls].own = own;
	++b.nCalls;
}

static void emitHandlerCall(unsigned i) {
	liPc(i);
	CALL(s.handler);
}

// The registers of `list` from or to the words at rn - 4 * below. The base
// changes by `change` words (not if it was loaded).
static void emitMultiple(unsigned i, unsigned rn, unsigned list, bool load, int below, int change, int32_t own) {
	unsigned count = (unsigned)__builtin_popcount(list);
	ADDI(A0, G[rn], -4 * below);
	li(A1, count);
	liPc(i);
	CALL(load ? s.ldm[b.cls] : s.stm[b.cls]);
	insn_t* no = br(BEQ, A0, X0);
	int32_t off = 0;
	for (unsigned r = 0; r < 15; ++r) {
		if (list >> r & 1) {
			if (load) {
				LW(G[r], off, A0);
			} else {
				SW(G[r], off, A0);
			}
			off += 4;
		}
	}
	if (change && !(load && (list >> rn & 1))) {
		ADDI(G[rn], G[rn], 4 * change);
	}
	emitCallLater(no, NULL, own);
}

static bool inPage(uint32_t target) {
	if ((target >> 24) != b.region) {
		return false;
	}
	if (b.region < GBA_REGION_ROM0) {
		return true;
	}
	return ((target ^ b.start) >> 16) == 0 && (target & (GBA_SIZE_ROM0 - 1)) < s.romSize;
}

// The words of a link: where to, as long as it isn't known the resolver; and the
// block's tag. Blocks in PSRAM may move, so links to them always go through this.
static void linkWords(uint32_t tag) {
	const insn_t* to = NULL;
	if (s.inFast) {
		to = tag == b.block->tag ? b.entry : (const insn_t*)(uintptr_t)ARMBlockCacheFindCode(tag);
		if (to && !ARMJitIsFast((uint32_t)(uintptr_t)to)) {
			to = NULL;
		}
	}
	if (!s.inFast && ++s.nSlots > MAX_SLOTS) {
		s.full = true;
		g_arm_jit_stale = true;
	}
	*e++ = (uint32_t)(uintptr_t)(to ? to : s.resolve);
	*e++ = tag;
}

// Goes on at `tag`; the cycles are added
static void emitLink(uint32_t tag) {
	align4();
	jal(T2, s.go);
	linkWords(tag);
}

static void emitBranchTo(uint32_t target) {
	align4();
	jal(T2, inPage(target) ? s.branchGo[b.thumb][b.kind] : s.farGo[b.thumb][b.kind]);
	linkWords(b.thumb ? target | 1 : target & ~3u);
}

// To the address in A0. own: cycles of the instruction without the branch
static void emitBranchA0(int32_t own, bool bx) {
	if (!b.a2Known || (b.a2 ^ b.start) >> (b.kind == KIND_ROM ? 16 : 24)) {
		li(A2, b.start);
	}
	li(T2, (uint32_t)own);
	J((bx ? s.bx : s.reg)[b.thumb][b.kind]);
}

static void emitBx(int reg) {
	MV(A0, reg);
	emitBranchA0(1 + b.sq, true);
}

// Fixed or variable; true if the block goes on
static void emitThumb(const struct Info* info, uint32_t op, unsigned i, unsigned live) {
	int d = G[op & 7], n = G[op >> 3 & 7], m = G[op >> 6 & 7], d8 = G[op >> 8 & 7];
	unsigned imm5 = op >> 6 & 31, imm8 = op & 0xFF;
	switch (op >> 11) {
		case 0x00:
		case 0x01:
		case 0x02:
			emitShiftConst((int)(op >> 11), d, n, imm5, (live & FLAG_C) && (imm5 || op >= 0x0800));
			setNZ(d, live);
			break;
		case 0x03:
			if (op & 0x0400) {
				emitArith(op & 0x0200, d, n, -1, (int32_t)(op >> 6 & 7), live);
			} else {
				emitArith(op & 0x0200, d, n, m, 0, live);
			}
			break;
		case 0x04:
			ADDI(d8, X0, (int32_t)imm8);
			setNZ(d8, live);
			break;
		case 0x05: emitArith(true, -1, d8, -1, (int32_t)imm8, live); break;
		case 0x06: emitArith(false, d8, d8, -1, (int32_t)imm8, live); break;
		case 0x07: emitArith(true, d8, d8, -1, (int32_t)imm8, live); break;
		case 0x08:
			if (op < 0x4400) {
				switch (op >> 6 & 15) {
					case 0: AND(d, d, n); setNZ(d, live); break;
					case 1: XOR(d, d, n); setNZ(d, live); break;
					case 2: emitShiftByReg(LSL, d, d, n, live & FLAG_C); setNZ(d, live); break;
					case 3: emitShiftByReg(LSR, d, d, n, live & FLAG_C); setNZ(d, live); break;
					case 4: emitShiftByReg(ASR, d, d, n, live & FLAG_C); setNZ(d, live); break;
					case 5: emitArithCarry(false, d, d, n, live); break;
					case 6: emitArithCarry(true, d, d, n, live); break;
					case 7: emitShiftByReg(ROR_, d, d, n, live & FLAG_C); setNZ(d, live); break;
					case 8:
						if (live & FLAG_NZ) {
							AND(NZ, d, n);
						}
						break;
					case 9: emitArith(true, d, X0, n, 0, live); break;
					case 10: emitArith(true, -1, d, n, 0, live); break;
					case 11: emitArith(false, -1, d, n, 0, live); break;
					case 12: OR(d, d, n); setNZ(d, live); break;
					case 13:
						MV(A0, d);
						li(A1, 1);
						liPc(i);
						CALL(s.mul[b.cls][1]);
						MUL(d, d, n);
						setNZ(d, live);
						break;
					case 14: NOT(T0, n); AND(d, d, T0); setNZ(d, live); break;
					default: NOT(d, n); setNZ(d, live); break;
				}
			} else {
				unsigned rd = (op & 7) | (op >> 4 & 8), rm = op >> 3 & 15;
				int src = A0;
				if (rm == ARM_PC) {
					liNear(A0, pcOf(i));
				} else {
					src = G[rm];
				}
				if ((op & 0x0300) == 0x0000) {
					ADD(G[rd], G[rd], src);
				} else if ((op & 0x0300) == 0x0100) {
					emitArith(true, -1, G[rd], src, 0, live);
				} else {
					MV(G[rd], src);
				}
			}
			break;
		case 0x09:
			if (info->literal) {
				li(d8, info->value);
			} else {
				liNear(A0, (pcOf(i) & ~3u) + (imm8 << 2));
				emitAccess(LD32, i, d8);
			}
			break;
		case 0x0A:
		case 0x0B: {
			static const uint8_t kinds[8] = {ST32, ST16, ST8, LDS8, LD32, LD16, LD8, LDS16};
			int kind = kinds[op >> 9 & 7];
			ADD(A0, n, m);
			if (kind >= ST32) {
				MV(A1, d);
			}
			emitAccess(kind, i, d);
			break;
		}
		case 0x0C:
		case 0x0E:
		case 0x10: {
			int kind = op < 0x7000 ? ST32 : op < 0x8000 ? ST8 : ST16;
			ADDI(A0, n, (int32_t)(imm5 << (kind == ST32 ? 2 : kind == ST16 ? 1 : 0)));
			MV(A1, d);
			emitAccess(kind, i, 0);
			break;
		}
		case 0x0D:
		case 0x0F:
		case 0x11: {
			int kind = op < 0x7000 ? LD32 : op < 0x8000 ? LD8 : LD16;
			ADDI(A0, n, (int32_t)(imm5 << (kind == LD32 ? 2 : kind == LD16 ? 1 : 0)));
			emitAccess(kind, i, d);
			break;
		}
		case 0x12:
			ADDI(A0, G[ARM_SP], (int32_t)(imm8 << 2));
			MV(A1, d8);
			emitAccess(ST32, i, 0);
			break;
		case 0x13:
			ADDI(A0, G[ARM_SP], (int32_t)(imm8 << 2));
			emitAccess(LD32, i, d8);
			break;
		case 0x14: liNear(d8, (pcOf(i) & ~3u) + (imm8 << 2)); break;
		case 0x15: ADDI(d8, G[ARM_SP], (int32_t)(imm8 << 2)); break;
		case 0x16:
		case 0x17:
			if ((op & 0xFF00) == 0xB000) {
				int32_t off = (int32_t)((op & 0x7F) << 2);
				ADDI(G[ARM_SP], G[ARM_SP], op & 0x80 ? -off : off);
			} else if (op & 0x0800) {
				unsigned list = imm8;
				emitMultiple(i, ARM_SP, list, true, 0, __builtin_popcount(list), 1 + b.n);
			} else {
				unsigned list = imm8 | (op & 0x100 ? 1u << ARM_LR : 0);
				int count = __builtin_popcount(list);
				emitMultiple(i, ARM_SP, list, false, count, -count, 1 + b.n);
			}
			break;
		case 0x18:
		case 0x19:
			emitMultiple(i, op >> 8 & 7, imm8, op & 0x0800, 0, __builtin_popcount(imm8), 1 + b.n);
			break;
		case 0x1E: // BL, first half
			if (i + 1 < b.block->count && insnAt(i + 1) >= 0xF800 && !b.plain && b.kind != KIND_BIOS) {
				break; // nobody sees what the second one doesn't use, see emitThumbTerm()
			}
			li(G[ARM_LR], pcOf(i) + (uint32_t)((int32_t)(op << 21) >> 21) * 4096u);
			break;
		default: s.full = true; break; // not reached
	}
}

static void emitThumbTerm(uint32_t op, unsigned i) {
	int32_t own = 1 + b.sq;
	if ((op & 0xF000) == 0xD000 && (op >> 8 & 15) < 14) {
		insn_t* no[2];
		unsigned n = emitUnless(op >> 8 & 15, no);
		emitBranchTo(pcOf(i) + (uint32_t)((int32_t)(int8_t)op * 2));
		while (n) {
			here(no[--n]);
		}
		addCycles(own);
		return; // on to the next instruction
	}
	if ((op & 0xF800) == 0xE000) {
		emitBranchTo(pcOf(i) + (uint32_t)((int32_t)(op << 21) >> 20));
	} else if (op >= 0xF800) {
		uint32_t offset = (op & 0x7FF) << 1;
		if (i && (insnAt(i - 1) & 0xF800) == 0xF000) {
			uint32_t target = pcOf(i - 1) + (uint32_t)((int32_t)(insnAt(i - 1) << 21) >> 21) * 4096u + offset;
			liNear(G[ARM_LR], pcOf(i) - 1);
			if (!(target & 0xF0000000u)) {
				emitBranchTo(target);
				return;
			}
			li(A0, target);
		} else {
			ADDI(A0, G[ARM_LR], 0);
			li(T0, offset);
			ADD(A0, A0, T0);
			liNear(G[ARM_LR], pcOf(i) - 1);
		}
		emitBranchA0(own, false);
	} else if ((op & 0xFF80) == 0x4700 && (op >> 3 & 15) != ARM_PC) {
		emitBx(G[op >> 3 & 15]);
	} else if ((op & 0xFD00) == 0x4400 && (op & 0x87) == 0x87) {
		unsigned rm = op >> 3 & 15;
		if (rm == ARM_PC) {
			liNear(A0, pcOf(i));
		} else {
			MV(A0, G[rm]);
		}
		if (!(op & 0x0200)) {
			liNear(T0, pcOf(i));
			ADD(A0, A0, T0);
		}
		emitBranchA0(own, false);
	} else if ((op & 0xFF00) == 0xBD00) {
		unsigned list = op & 0xFF;
		int count = __builtin_popcount(list) + 1;
		emitMultiple(i, ARM_SP, list | 1u << ARM_PC, true, 0, count, 0);
		LW(A0, 4 * (count - 1), A0);
		emitBranchA0(1 + b.n, false);
		b.calls[b.nCalls - 1].back = NULL;
		b.calls[b.nCalls - 1].own = -1;
	} else {
		// SWI, BKPT, undefined: C goes on
		liPc(i);
		J(s.handlerExit);
	}
}

static inline uint32_t armImm(uint32_t op) {
	unsigned rot = op >> 7 & 30;
	uint32_t v = op & 0xFF;
	return rot ? v >> rot | v << (32 - rot) : v;
}

static void emitAlu(uint32_t op, unsigned i, unsigned live) {
	unsigned alu = op >> 21 & 15;
	bool set = op & 0x00100000;
	unsigned rn = op >> 16 & 15, rm = op & 15;
	int d = G[op >> 12 & 15];
	bool logic = alu < 2 || alu == 8 || alu == 9 || alu >= 12;
	if (!set) {
		live = 0;
	}
	int m = A0;
	if (alu != 13 && alu != 15) {
		if (rn == ARM_PC) {
			liNear(A0, pcOf(i));
		} else {
			m = G[rn];
		}
	}
	bool carry = logic && (live & FLAG_C);
	int n = A1;
	int32_t imm = 0;
	if (op & 0x02000000) {
		uint32_t v = armImm(op);
		if (carry && (op & 0xF00)) {
			ADDI(CF, X0, (int32_t)(v >> 31));
		}
		imm = (int32_t)v;
		if (alu == 13 || alu == 15) {
			li(d, alu == 13 ? v : ~v);
			setNZ(d, live);
			return;
		}
		if (alu == 14) {
			v = ~v;
			imm = (int32_t)v;
		}
		bool small = logic ? fits12(imm) : v < 2048;
		if (small && alu != 3 && (alu < 5 || alu > 7)) {
			n = -1;
		} else {
			li(A1, v);
		}
	} else {
		int type = op >> 5 & 3;
		int src = A1;
		if (rm == ARM_PC) {
			liNear(A1, pcOf(i));
		} else {
			src = G[rm];
		}
		if (op & 0x10) {
			emitShiftByReg(type, A1, src, G[op >> 8 & 15], carry);
		} else if (!(op & 0xFE0)) {
			n = src;
		} else if (alu == 13) {
			emitShiftConst(type, d, src, op >> 7 & 31, carry);
			setNZ(d, live);
			return;
		} else {
			emitShiftConst(type, A1, src, op >> 7 & 31, carry);
		}
		if (alu == 14) {
			NOT(A1, n);
			n = A1;
		}
	}
	int out = d;
	switch (alu) {
		case 8:
		case 9:
			if (!(live & FLAG_NZ)) {
				return;
			}
			out = NZ;
			// Fall through
		case 0:
		case 1:
		case 12:
		case 14: {
			bool and = alu == 0 || alu == 8 || alu == 14;
			bool or = alu == 12;
			if (n < 0) {
				if (and) {
					ANDI(out, m, imm);
				} else if (or) {
					ORI(out, m, imm);
				} else {
					XORI(out, m, imm);
				}
			} else if (and) {
				AND(out, m, n);
			} else if (or) {
				OR(out, m, n);
			} else {
				XOR(out, m, n);
			}
			if (out != NZ) {
				setNZ(d, live);
			}
			break;
		}
		case 2: emitArith(true, d, m, n, imm, live); break;
		case 3: emitArith(true, d, n, m, 0, live); break;
		case 4: emitArith(false, d, m, n, imm, live); break;
		case 5: emitArithCarry(false, d, m, n, live); break;
		case 6: emitArithCarry(true, d, m, n, live); break;
		case 7: emitArithCarry(true, d, n, m, live); break;
		case 10: emitArith(true, -1, m, n, imm, live); break;
		case 11: emitArith(false, -1, m, n, imm, live); break;
		case 13:
			MV(d, n);
			setNZ(d, live);
			break;
		default:
			NOT(d, n);
			setNZ(d, live);
			break;
	}
}

// A0 = address, and the base register's new value
static void emitAddress(uint32_t op, unsigned i, int offReg, uint32_t offImm) {
	unsigned rn = op >> 16 & 15;
	bool up = op & 0x00800000, pre = op & 0x01000000, wb = op & 0x00200000;
	int base = A0;
	if (rn == ARM_PC) {
		liNear(A0, pcOf(i));
	} else {
		base = G[rn];
	}
	int32_t off = up ? (int32_t)offImm : -(int32_t)offImm;
	if (offReg < 0 && !fits12(off)) {
		li(T2, (uint32_t)off);
		offReg = T2;
		up = true;
	}
#define APPLY(D)               \
	if (offReg < 0) {          \
		ADDI(D, base, off);    \
	} else if (up) {           \
		ADD(D, base, offReg);  \
	} else {                   \
		SUB(D, base, offReg);  \
	}
	if (pre) {
		APPLY(A0);
		if (wb) {
			MV(G[rn], A0);
		}
	} else {
		MV(A0, base);
		APPLY(G[rn]);
	}
#undef APPLY
}

static void emitArm(const struct Info* info, uint32_t op, unsigned i, unsigned live, int32_t own) {
	unsigned rn = op >> 16 & 15, rd = op >> 12 & 15, rs = op >> 8 & 15, rm = op & 15;
	bool load = op & 0x00100000;
	switch (op >> 25 & 7) {
		case 0:
			if ((op & 0x90) == 0x90) {
				if (op & 0x60) {
					int kind = !load ? ST16 : (op & 0x60) == 0x20 ? LD16 : (op & 0x60) == 0x40 ? LDS8 : LDS16;
					if (!load) {
						MV(A1, G[rd]);
					}
					if (op & 0x00400000) {
						emitAddress(op, i, -1, (op >> 4 & 0xF0) | (op & 15));
					} else {
						emitAddress(op, i, G[rm], 0);
					}
					emitAccess(kind, i, G[rd]);
					return;
				}
				bool isLong = op & 0x00800000, isSigned = !isLong || (op & 0x00400000), acc = op & 0x00200000;
				MV(A0, G[rs]);
				li(A1, 1u + isLong + acc);
				liPc(i);
				CALL(s.mul[b.cls][isSigned]);
				if (!isLong) {
					if (acc) {
						MUL(T0, G[rm], G[rs]);
						ADD(G[rn], T0, G[rd]);
					} else {
						MUL(G[rn], G[rm], G[rs]);
					}
					if (load) {
						setNZ(G[rn], live);
					}
					return;
				}
				MUL(T0, G[rm], G[rs]);
				if (isSigned) {
					MULH(T1, G[rm], G[rs]);
				} else {
					MULHU(T1, G[rm], G[rs]);
				}
				if (acc) {
					ADD(G[rd], T0, G[rd]);
					SLTU(T0, G[rd], T0);
					ADD(T1, T1, T0);
					ADD(G[rn], G[rn], T1);
				} else {
					MV(G[rd], T0);
					MV(G[rn], T1);
				}
				if (load && (live & FLAG_NZ)) {
					SLTU(T0, X0, G[rd]);
					OR(NZ, G[rn], T0);
				}
				return;
			}
			// Fall through
		case 1: emitAlu(op, i, live); return;
		case 2:
		case 3: {
			if (info->literal) {
				li(G[rd], info->value);
				return;
			}
			if (!load) {
				MV(A1, G[rd]);
			}
			if (op & 0x02000000) {
				int off = G[rm];
				if (op & 0xFE0) {
					emitShiftConst(op >> 5 & 3, T2, G[rm], op >> 7 & 31, false);
					off = T2;
				}
				emitAddress(op, i, off, 0);
			} else {
				emitAddress(op, i, -1, op & 0xFFF);
			}
			bool byte = op & 0x00400000;
			emitAccess(load ? (byte ? LD8 : LD32) : (byte ? ST8 : ST32), i, G[rd]);
			return;
		}
		case 4: {
			unsigned list = op & 0x7FFF;
			int count = __builtin_popcount(list);
			bool up = op & 0x00800000, before = op & 0x01000000, wb = op & 0x00200000;
			int below = up ? (before ? -1 : 0) : (before ? count : count - 1);
			emitMultiple(i, rn, list, load, below, wb ? (up ? count : -count) : 0, own);
			return;
		}
		default: s.full = true; return; // not reached
	}
}

// Those that may change the flags to something our registers can't hold go through C
static bool armSetsPsr(uint32_t op) {
	return (op & 0x0F000000) == 0x0F000000 || ((op & 0x0E000000) == 0x08000000 && (op & 0x00400000)) ||
	       ((op & 0x0C000000) == 0 && (op & 0x90) != 0x90 && (op & 0x00100000)) ||
	       ((op & 0x0E000000) == 0x02000000 && (op & 0x00100000)) || (op & 0x0FB00000) == 0x01200000 ||
	       (op & 0x0FB00000) == 0x03200000;
}

static void emitArmTerm(uint32_t op, unsigned i) {
	insn_t* no[2];
	unsigned n = emitUnless(op >> 28, no);
	int32_t own = 1 + b.sq;
	if ((op & 0x0E000000) == 0x0A000000) {
		if (op & 0x01000000) {
			liNear(G[ARM_LR], pcOf(i) - WORD_SIZE_ARM);
		}
		uint32_t target = pcOf(i) + (uint32_t)((int32_t)(op << 8) >> 6);
		emitBranchTo(target);
	} else if ((op & 0x0FFFFFF0) == 0x012FFF10 && (op & 15) != ARM_PC) {
		emitBx(G[op & 15]);
	} else {
		if (armSetsPsr(op)) {
			liPc(i);
			J(s.handlerExit);
		} else {
			emitHandlerCall(i);
			J(s.dispatchMem);
		}
	}
	if (op >> 28 != 14) {
		while (n) {
			here(no[--n]);
		}
		addCycles(own);
	}
}

// The stubs for branches and memory know the regions that games run in, which are
// EWRAM, IWRAM and the ROM's first mirror. In the BIOS that goes for memory and
// for branches inside of it. Elsewhere all that isn't simple is left to C.
static uint8_t kindHere(uint8_t kind, uint32_t op, unsigned i) {
	if (kind == K_FIXED || kind == K_LEAVE) {
		return kind;
	}
	if (b.plain) {
		return kind == K_TERM ? K_LEAVE : K_CALL;
	}
	if (b.kind == KIND_BIOS && kind == K_TERM) {
		uint32_t target;
		if (!b.thumb && (op & 0x0E000000) == 0x0A000000 && op >> 28 != 15) {
			target = pcOf(i) + (uint32_t)((int32_t)(op << 8) >> 6);
		} else if (b.thumb && (op & 0xF000) == 0xD000 && (op >> 8 & 15) < 14) {
			target = pcOf(i) + (uint32_t)((int32_t)(int8_t)op * 2);
		} else if (b.thumb && (op & 0xF800) == 0xE000) {
			target = pcOf(i) + (uint32_t)((int32_t)(op << 21) >> 20);
		} else {
			return K_LEAVE;
		}
		return inPage(target) ? K_TERM : K_LEAVE;
	}
	return kind;
}

// Returns whether the guest may go on behind it
static bool emitLeave(uint32_t op, unsigned i, bool known) {
	insn_t* no[2];
	unsigned n = 0;
	bool psr = !known;
	liPc(i); // on both ways if there is a condition
	if (b.thumb) {
		psr |= (op & 0xFF00) == 0xDF00 || (op & 0xFF00) == 0xBE00 || (op & 0xFF00) == 0xDE00;
	} else {
		n = emitUnless(op >> 28, no);
		psr |= armSetsPsr(op);
	}
	if (psr) {
		J(b.kind == KIND_BIOS ? s.handlerBiosExit : s.handlerExit);
	} else {
		CALL(b.kind == KIND_BIOS ? s.handlerBios : s.handler);
		J(s.dispatchMem);
	}
	bool open = n;
	while (n) {
		here(no[--n]);
	}
	if (open) {
		addCycles(1 + b.sq);
	}
	return open;
}

// The code of instruction i begins here
static void noteMiddle(unsigned i, int32_t cost) {
	struct Middle* m = &b.middles[i];
	ptrdiff_t at = (uint16_t*)e - (uint16_t*)b.entry;
	if (cost > 255 || at > UINT16_MAX) {
		return;
	}
	m->at = (uint16_t)at;
	m->cost = (uint8_t)cost;
	m->a2 = !b.a2Known ? -1 : b.a2 == b.block->tag ? -2 : (int8_t)((b.a2 - pcOf(0)) / b.step);
}

static void setGenValue(insn_t* entry, uint16_t value) {
	entry[2] = hi20(value) << 12 | T1 << 7 | 0x37;
	entry[3] = (uint32_t)lo12(value) << 20 | T1 << 15 | T1 << 7 | 0x13;
}

static void emitExpired(insn_t* at, const insn_t* entry) {
	align4();
	here(at);
	jal(T2, s.expired);
	*e = (uint32_t)((uint8_t*)e - (uint8_t*)entry);
	++e;
}

static void emitCheck(int32_t pending, int32_t cost, unsigned insn) {
	addCycles(pending + cost);
	b.stops[b.nStops].at = br(BGE, CYC, X0);
	b.stops[b.nStops].cost = (uint16_t)cost;
	b.stops[b.nStops].insn = (uint8_t)insn;
	++b.nStops;
}

// At the start of RAM blocks. The value is loaded in the third and fourth word,
// see renew().
static insn_t* emitGenCheck(const uint16_t* gen, uint16_t value) {
	const insn_t* start = e;
	int32_t at = la_hi(T0, gen);
	LHU(T0, at, T0);
	if (e != start + 2) {
		abort(); // can't happen: neither has a 16-bit form
	}
	*e++ = 0;
	*e++ = 0;
	setGenValue((insn_t*)(uintptr_t)start, value);
	return br(BNE, T0, T1);
}

static void renew(insn_t* entry, uint16_t genValue) {
	setGenValue(entry, genValue);
	publish(entry + 2, entry + 4);
}

bool ARMJitRenew(uint32_t code, uint32_t tag, const void* guest, uint16_t genValue) {
	insn_t* entry = (insn_t*)(uintptr_t)code;
	if (guest) {
		const struct Middle* middles = ((const struct Middle* const*)(uintptr_t)code)[-1];
		uint32_t count = middles->at;
		if (memcmp(middles + count, guest, count * (tag & 1u ? WORD_SIZE_THUMB : WORD_SIZE_ARM))) {
			return false;
		}
		if (ARMJitIsFast(code)) {
			renew(((struct FastBlock*)(uintptr_t)code)[-1].slow, genValue);
		}
	}
	renew(entry, genValue);
	return true;
}

bool ARMJitIsFast(uint32_t code) {
	return code - (uint32_t)(uintptr_t)s_fast < sizeof(s_fast);
}

uint32_t ARMJitTranslate(struct ARMCore* cpu, const struct ARMJitBlock* block, uint32_t slow) {
	uint32_t region = block->tag >> 24;
	if (g_arm_jit_stale) {
		return 0;
	}
	if (s.next + BLOCK_ROOM / 4 > s.limit) {
		g_arm_jit_stale = true;
		return 0;
	}
	s.inFast = slow != 0;
	uint32_t firstSlot = s.nSlots;
	memset(&b, 0, sizeof(b));
	b.block = block;
	b.thumb = block->tag & 1;
	b.start = block->tag & (b.thumb ? ~1u : ~3u);
	b.step = b.thumb ? WORD_SIZE_THUMB : WORD_SIZE_ARM;
	b.region = region;
	b.cls = region >= GBA_REGION_ROM0 && s.prefetch;
	b.kind = region >= GBA_REGION_ROM0      ? KIND_ROM
	         : region == GBA_REGION_IWRAM ? KIND_IWRAM
	         : region == GBA_REGION_EWRAM ? KIND_EWRAM
	                                      : KIND_BIOS;
	b.plain = region > GBA_REGION_ROM0_EX;
	b.a2Known = true;
	b.a2 = block->tag;
	b.n = b.thumb ? s.n16[region] : s.n32[region];
	b.sq = b.thumb ? s.s16[region] : s.s32[region];
	unsigned count = block->count;

	struct Info info[MAX_INSNS];
	bool known[MAX_INSNS];
	for (unsigned i = 0; i < count; ++i) {
		info[i] = b.thumb ? thumbInfo(cpu, insnAt(i), i) : armInfo(cpu, insnAt(i), i);
		known[i] = info[i].kind != K_LEAVE;
		uint8_t kind = kindHere(info[i].kind, insnAt(i), i);
		if (kind != info[i].kind) {
			info[i].kind = kind;
			info[i].kills = 0;
			info[i].extra = 0;
		}
	}

	// Which flags does anyone see? At every check, all of them.
	uint8_t live[MAX_INSNS];
	unsigned after = FLAG_ALL;
	for (unsigned i = count; i-- > 0;) {
		if (info[i].kind != K_FIXED) {
			after = FLAG_ALL;
		}
		live[i] = (uint8_t)after;
		after = (after & ~info[i].kills) | info[i].uses;
		if (i && info[i - 1].kind != K_FIXED) {
			after = FLAG_ALL;
		}
	}

	s.full = false;
	if (s.inFast) {
		if (s.fastNext + FAST_BLOCK_ROOM > s_fast + sizeof(s_fast)) {
			return 0;
		}
		e = (insn_t*)(s.fastNext + sizeof(struct FastBlock));
	} else {
		e = s.next + 1; // the word before is for b.middles
	}
	b.entry = e;
	if (block->gen) {
		b.expired = emitGenCheck(block->gen, block->genValue);
	}

	int32_t fetch = 1 + b.sq;
	int32_t pending = 0; // cycles that were spent but not counted yet
	bool open = true;    // falls out of the end of the block
	unsigned done = count;
	for (unsigned i = 0; i < count;) {
		// The next instructions with a fixed cost, paid at once
		unsigned end = i;
		int32_t cost = 0;
		while (end < count && info[end].kind == K_FIXED) {
			cost += fetch + info[end].extra;
			++end;
		}
		emitCheck(pending, cost, i);
		pending = 0;
		for (; i < end; ++i) {
			uint32_t op = insnAt(i);
			noteMiddle(i, cost);
			cost -= fetch + info[i].extra;
			if (b.thumb) {
				emitThumb(&info[i], op, i, live[i]);
			} else if (op >> 28 != 15) {
				insn_t* no[2];
				unsigned n = emitUnless(op >> 28, no);
				emitArm(&info[i], op, i, live[i], 0);
				while (n) {
					here(no[--n]);
				}
			}
		}
		if (i == count) {
			break;
		}
		noteMiddle(i, 0);
		uint32_t op = insnAt(i);
		if (info[i].kind == K_LEAVE) {
			open = emitLeave(op, i, known[i]);
			done = i + 1;
			break;
		}
		if (info[i].kind == K_TERM) {
			if (b.thumb) {
				emitThumbTerm(op, i);
				open = (op & 0xF000) == 0xD000 && (op >> 8 & 15) < 14;
			} else {
				emitArmTerm(op, i);
				open = op >> 28 != 14;
			}
			++i;
			break;
		}
		// Costs time as it runs
		insn_t* no[2];
		if (info[i].kind == K_CALL || !info[i].extra) {
			liPc(i); // on both ways if there is a condition
		}
		unsigned n = b.thumb ? 0 : emitUnless(op >> 28, no);
		unsigned firstCall = b.nCalls;
		int32_t own;
		if (info[i].kind == K_CALL) {
			emitHandlerCall(i);
			own = 0;
		} else if (info[i].extra) {
			own = fetch + info[i].extra; // conditional, shifted by a register
			emitArm(&info[i], op, i, live[i], own);
		} else {
			own = 1 + b.n; // the fetch, and the next one isn't sequential
			if (b.thumb) {
				emitThumb(&info[i], op, i, live[i]);
			} else {
				emitArm(&info[i], op, i, live[i], own);
			}
		}
		for (unsigned k = firstCall; k < b.nCalls; ++k) {
			b.calls[k].back = e;
		}
		if (n) {
			// The two ways meet with the same cycles still to count
			int32_t skip = own - fetch;
			insn_t* join = NULL;
			if (skip) {
				join = jump();
			}
			while (n) {
				here(no[--n]);
			}
			if (skip) {
				addCycles(-skip);
				here(join);
			}
		}
		pending = own;
		++i;
	}
	if (open) {
		addCycles(pending);
		uint32_t next = addrOf(done);
		if (inPage(next)) {
			emitLink(next | b.thumb);
		} else {
			li(A0, next | b.thumb);
			J(s.exitPc);
		}
	}

	// ---- behind the code ----
	for (unsigned k = 0; k < b.nCalls; ++k) {
		here(b.calls[k].at);
		CALL(s.handler);
		if (b.calls[k].back) {
			addCycles(-b.calls[k].own);
			J(b.calls[k].back);
		} else {
			J(s.dispatchMem);
		}
	}
	// The stops: each leaves its place in RA for the halfword behind it
	align4();
	const insn_t* stop = e;
	jal(T2, s.stop);
	*e++ = block->tag;
	for (unsigned k = 0; k < b.nStops; ++k) {
		here(b.stops[k].at);
		CALL(stop);
		if (b.stops[k].cost > 255) {
			s.full = true; // 16 instructions don't add up to that
		}
		*(uint16_t*)e = (uint16_t)(b.stops[k].cost | b.stops[k].insn << 8);
		e = (insn_t*)((uint8_t*)e + 2);
	}
	if (b.expired) {
		emitExpired(b.expired, b.entry);
	}
	align4();
	if (s.full) {
		s.nSlots = firstSlot;
		return 0;
	}
	// Behind them, for RAM blocks, the guest's code: see ARMJitRenew()
	uint32_t guestBytes = block->gen ? count * b.step : 0;
	struct Middle* middles = (struct Middle*)(uintptr_t)s.limit - (guestBytes + 3) / 4 - count;
	memcpy(middles + count, block->code, guestBytes);
	b.middles[0].at = (uint16_t)count;
	memcpy(middles, b.middles, count * sizeof(*middles));
	s.limit = (insn_t*)(uintptr_t)middles;
	((const struct Middle**)(uintptr_t)b.entry)[-1] = middles;
	publish(b.entry, e);
	if (!s.inFast) {
		s.next = e;
		g_arm_jit_stats.slowBlocks++;
		g_arm_jit_stats.slowBytes += (uint32_t)((uint8_t*)e - (uint8_t*)b.entry);
		return (uint32_t)(uintptr_t)b.entry;
	}
	struct FastBlock* f = (struct FastBlock*)s.fastNext;
	insn_t* first = (insn_t*)(uintptr_t)slow;
	f->slow = first;
	f->tag = block->tag;
	f->old[0] = first[0];
	f->old[1] = first[1];
	f->bytes = (uint32_t)((uint8_t*)e - (uint8_t*)f);
	s.fastNext = (uint8_t*)e;
	g_arm_jit_stats.fastBlocks++;
	// Only slots lead to the old code from now on, and T2 is the slot then
	uint32_t v = (uint32_t)(uintptr_t)s.resolve;
	first[0] = hi20(v) << 12 | T1 << 7 | 0x37;
	first[1] = (uint32_t)lo12(v) << 20 | T1 << 15 | 0x67;
	publish(first, first + 2);
	return (uint32_t)(uintptr_t)b.entry;
}

bool ARMJitFindMiddle(uint32_t tag, uint32_t code, uint32_t i, struct ARMJitMiddle* middle) {
	const struct Middle* m = ((const struct Middle* const*)(uintptr_t)code)[-1];
	if (!i || i >= m->at || !(m += i)->at) {
		return false;
	}
	uint32_t step = tag & 1u ? WORD_SIZE_THUMB : WORD_SIZE_ARM;
	middle->code = code + 2u * m->at;
	middle->cost = m->cost;
	middle->a2 = m->a2 == -2 ? tag : m->a2 < 0 ? 0 : (tag & (tag & 1u ? ~1u : ~3u)) + ((uint32_t)m->a2 + 2u) * step;
	return true;
}

#ifdef MGBA_NATIVE_MIXER
uint32_t ARMJitTranslateMixer(uint32_t tag, unsigned native, const uint16_t* gen, uint16_t genValue) {
	if (s.next + BLOCK_ROOM / 4 > s.limit) {
		g_arm_jit_stale = true;
		return 0;
	}
	insn_t* entry = s.next;
	e = entry;
	insn_t* expired = emitGenCheck(gen, genValue);
	li(T0, ARMMixerCycles(native));
	ADD(T0, CYC, T0);
	insn_t* close = br(BGE, T0, X0);
	li(A1, native);
	ADDI(A2, A2, WORD_SIZE_ARM);
	li(T0, (uint32_t)(uintptr_t)_mixer);
	CALL(s.call);
	J(s.dispatch);
	here(close);
	s.inFast = false;
	emitLink(tag | BC_PLAIN);
	emitExpired(expired, entry);
	publish(entry, e);
	s.next = e;
	return (uint32_t)(uintptr_t)entry;
}
#endif

void ARMJitEmptyFast(void) {
	for (uint8_t* p = s.fastStart; p < s.fastNext;) {
		struct FastBlock* f = (struct FastBlock*)p;
		f->slow[0] = f->old[0];
		f->slow[1] = f->old[1];
		ARMBlockCacheSetSlow(f->tag, (uint32_t)(uintptr_t)(f + 1), (uint32_t)(uintptr_t)f->slow);
		publish(f->slow, f->slow + 2);
		p += f->bytes;
	}
	for (uint32_t* link = s_links; link < s.linksEnd; ++link) {
		if (!ARMJitIsFast(*link)) { // else gone with its block
			*(uint32_t*)(uintptr_t)*link = (uint32_t)(uintptr_t)s.resolve;
		}
	}
	s.linksEnd = s_links;
	s.fastNext = s.fastStart;
	g_arm_jit_stats.fastFlushes++;
}

bool ARMJitFastFull(void) {
	return s.fastNext + FAST_BLOCK_ROOM > s_fast + sizeof(s_fast);
}

static void buildStallTable(void) {
	int32_t sq = s.s16[GBA_REGION_ROM0], n = s.n16[GBA_REGION_ROM0];
	for (int wait = 0; wait < STALL_WAITS; ++wait) {
		for (int previous = 0; previous < 8; ++previous) {
			int32_t stall = sq + 1, loads = 1, w = wait;
			while (stall < w && loads < 8 - previous) {
				stall += sq;
				++loads;
			}
			if (stall > w) {
				w = stall;
			}
			w -= n - sq;
			w -= stall;
			s_stall[wait][previous][0] = (int8_t)w;
			s_stall[wait][previous][1] = (int8_t)(WORD_SIZE_THUMB * (loads + previous - 1));
		}
	}
}

void ARMJitRestart(struct ARMCore* cpu) {
	g_arm_jit_stale = false;
	s.gba = (struct GBA*)cpu->master;
	struct GBAMemory* memory = &s.gba->memory;
	for (int i = 0; i < 16; ++i) {
		s.s16[i] = (uint8_t)memory->waitstatesSeq16[i];
		s.n16[i] = (uint8_t)memory->waitstatesNonseq16[i];
		s.s32[i] = (uint8_t)memory->waitstatesSeq32[i];
		s.n32[i] = (uint8_t)memory->waitstatesNonseq32[i];
	}
	s.prefetch = memory->prefetch;
	s.romSize = (uint32_t)memory->romSize;
	buildStallTable();
	// Not in the scratchpad RAM: with the stubs there, Spyro took 12 % longer
	insn_t* stubs = (insn_t*)s_fast;
	s.stubs = (uint32_t)(uintptr_t)stubs + STUB_WINDOW;
	e = stubs;
	emitStubs();
	align4();
	publish(stubs, e);
	g_arm_jit_stats.stubBytes = (uint32_t)((uint8_t*)e - (uint8_t*)stubs);
	uint8_t* behind = (uint8_t*)(((uintptr_t)e + 15) & ~(uintptr_t)15);
	s.fastStart = s.fastNext = behind;
	s.next = (insn_t*)s_pool;
	s.limit = (insn_t*)(s_pool + sizeof(s_pool));
	s.nSlots = 0;
	s.linksEnd = s_links;
	g_arm_jit_stats.flushes++;
}

#endif
