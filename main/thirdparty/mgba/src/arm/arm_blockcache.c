/* Copyright (c) 2026
 * Direct-threaded + Stage 2 IRAM-resident fast handlers & superinstructions
 * for mGBA ARM/Thumb core.
 */
#include "arm_blockcache.h"

#ifndef MGBA_DISABLE_BLOCKCACHE

#include "arm_bios.h"
#include "arm_blockprof.h"
#include "arm_jit.h"
#include "arm_mixer.h"

#include <mgba/internal/arm/arm.h>
#include <mgba/internal/arm/isa-arm.h>
#include <mgba/internal/arm/isa-inlines.h>
#include <mgba/internal/arm/isa-thumb.h>
#include <mgba/internal/gba/gba.h>
#include <mgba/internal/gba/memory.h>
#include <stddef.h>
#include <string.h>

#ifdef MGBA_STANDALONE
#include <esp_attr.h>
#ifdef MGBA_BLOCK_PROFILE
#define BC_HOT MGBA_HOT_HIGH  // the profiler's code doesn't fit in IRAM as well
#else
#define BC_HOT IRAM_ATTR
#endif
#define BC_DATA DRAM_ATTR
#define BC_LARGE EXT_RAM_BSS_ATTR __attribute__((aligned(128)))
#else
#define BC_HOT
#define BC_DATA
#define BC_LARGE
#endif

#ifndef MGBA_HOT_HIGH
#define MGBA_HOT_HIGH // runs from PSRAM like most code
#endif

#ifdef MGBA_ROM_CACHE
extern uint32_t g_rom_cache_pc_lo;
extern uint32_t g_rom_cache_pc_hi;
extern uint32_t g_rom_cache_check_mask;
#endif

#define BC_MAX_BLOCK_LEN 16u
#define BC_POOL_CAP 65536u // as far as a header's offset reaches
#define BC_SETS 8192u
// The newest block of a set first. Games use up to 12000 blocks within seconds;
// with two ways, blocks that ran in every frame pushed each other out.
#define BC_WAYS 4u
#define BC_SET_MASK (BC_SETS - 1u)

typedef struct {
	void* fn;
	uint32_t arg;
} ARMBlockInsn;

typedef struct {
	uint32_t tag;     // start_pc | mode (bit 0 = MODE_THUMB) | BC_PLAIN
	uint32_t epoch;   // WRAM blocks: page << 16 | s_page_gen[page]; 0 for ROM/BIOS
	uint16_t offset;  // index in s_pool
	uint8_t count;    // number of instructions in block (0 = empty)
	uint8_t is_wram : 1; // EWRAM/IWRAM
	uint8_t native : 4;  // ARMMixerFind(), ARMBiosFind(): no instructions in the pool
	uint8_t gone : 1;    // translated, and its instructions have left the pool
	uint8_t due : 2;     // events that came due in it, see bc_sample()
	uint32_t code;       // the translated block, or how often it ran (up to BC_NO_CODE)
} ARMBlockHeader;

#ifdef MGBA_JIT
#define BC_HEAT 12u     // runs before a block is translated: most never get there
#ifndef BC_WINDOW
#define BC_WINDOW 100000u // events; some seconds
#endif
#define BC_DUE 3u       // events in a block before it moves to internal RAM
#define BC_NO_CODE 255u // can't be translated
_Static_assert(sizeof(ARMBlockHeader) == ARM_JIT_HEADER_BYTES, "header layout");
_Static_assert(offsetof(ARMBlockHeader, code) == ARM_JIT_HEADER_CODE, "header layout");
_Static_assert(BC_SETS == ARM_JIT_SETS && BC_WAYS == ARM_JIT_WAYS, "table layout");
_Static_assert(BC_NO_CODE < ARM_JIT_CODE_MIN, "code or count");
#endif

// 4096 EWRAM 64B pages + 512 IWRAM 64B pages = 4608 bits = 144 uint32_t words (576 bytes).
// Kept in internal DRAM so GBAStore* never touches PSRAM on normal data writes.
uint32_t g_arm_bc_wram_pages[144];

// In PSRAM (1 MiB): a game runs through thousands of blocks every second.
// The ones in use stay in the L1 and L2 caches; what doesn't fit costs a cache
// miss there, far less than decoding the block again.
static BC_LARGE ARMBlockInsn s_pool[BC_POOL_CAP];
static BC_LARGE ARMBlockHeader s_table[BC_SETS * BC_WAYS];
// A generation per WRAM page (the bits of g_arm_bc_wram_pages): a store of
// code to a page ends the blocks over it, and only those.
static BC_LARGE uint16_t s_page_gen[4608];
#ifdef MGBA_JIT
const void* const g_arm_bc_table = s_table;
#endif
// A block covers its first page and at most the two after it (the native
// mixer loops, up to 112 bytes; other blocks 64 at most).
#define BC_WRAM_SPAN_PAGES 3u

static struct {
	uint32_t pool_used;
	struct ARMCore* cpu;  // since ARMBlockCacheReset
	uint32_t event_tag;   // the block that the last event came in, or 0
} s_bc;

static BC_DATA const uint16_t s_condition_lut[16] = {
	0xF0F0, // EQ
	0x0F0F, // NE
	0xCCCC, // CS
	0x3333, // CC
	0xFF00, // MI
	0x00FF, // PL
	0xAAAA, // VS
	0x5555, // VC
	0x0C0C, // HI
	0xF3F3, // LS
	0xAA55, // GE
	0x55AA, // LT
	0x0A05, // GT
	0xF5FA, // LE
	0xFFFF, // AL
	0x0000  // NV
};

static inline BC_HOT bool bc_check_cond(const struct ARMCore* cpu, uint8_t cond) {
	unsigned flags = cpu->cpsr.flags >> 4;
	return (s_condition_lut[cond] & (1u << flags)) != 0;
}

// --- Stage 2 IRAM-resident specialized Thumb handlers (8-byte direct-threaded) ---

// arg = target (28-bit halfword-aligned)
static BC_HOT void bc_thumb_b(struct ARMCore* cpu, unsigned arg) {
	uint32_t target = arg;
	cpu->gprs[ARM_PC] = target; // the idle loop detection looks at it
	cpu->memory.setActiveRegion(cpu, target, false);
	cpu->gprs[ARM_PC] = target + WORD_SIZE_THUMB;
	cpu->cycles += 3 + 2 * (int32_t)cpu->memory.activeSeqCycles16 + (int32_t)cpu->memory.activeNonseqCycles16;
}

// arg = (target & 0x0FFFFFFEu) | (cond << 28)
static BC_HOT void bc_thumb_bcc(struct ARMCore* cpu, unsigned arg) {
	uint8_t cond = (uint8_t)(arg >> 28);
	if (bc_check_cond(cpu, cond)) {
		uint32_t target = arg & 0x0FFFFFFEu;
		cpu->gprs[ARM_PC] = target;
		cpu->memory.setActiveRegion(cpu, target, false);
		cpu->gprs[ARM_PC] = target + WORD_SIZE_THUMB;
		cpu->cycles += 3 + 2 * (int32_t)cpu->memory.activeSeqCycles16 + (int32_t)cpu->memory.activeNonseqCycles16;
	} else {
		cpu->cycles += 1 + (int32_t)cpu->memory.activeSeqCycles16;
	}
}

#ifndef MGBA_JIT
// Two instructions in one handler. An event between them comes one instruction
// late then, so what the guest sees depends on where blocks begin. Not worth it
// where hot blocks are translated.
#define BC_FUSE 1
// arg = rd[2:0] | cond[6:3] | imm8[14:7] | simm8[22:15]
static BC_HOT void bc_thumb_cmp_imm_bcc(struct ARMCore* cpu, unsigned arg) {
	uint8_t rd = arg & 7u;
	uint8_t cond = (arg >> 3) & 0xFu;
	int32_t n = (int32_t)((arg >> 7) & 0xFFu);
	int32_t m = cpu->gprs[rd];
	int32_t d = (int32_t)((uint32_t)m - (uint32_t)n);
	cpu->cpsr.flags = 0;
	cpu->cpsr.n = ARM_SIGN(d);
	cpu->cpsr.z = !d;
	cpu->cpsr.c = ARM_BORROW_FROM(m, n, d);
	cpu->cpsr.v = ARM_V_SUBTRACTION(m, n, d);
	if (bc_check_cond(cpu, cond)) {
		int8_t simm8 = (int8_t)((arg >> 15) & 0xFFu);
		uint32_t target = (cpu->gprs[ARM_PC] + WORD_SIZE_THUMB) + (uint32_t)((int32_t)simm8 << 1);
		cpu->memory.setActiveRegion(cpu, target, false);
		cpu->gprs[ARM_PC] = target + WORD_SIZE_THUMB;
		cpu->cycles += 4 + 3 * (int32_t)cpu->memory.activeSeqCycles16 + (int32_t)cpu->memory.activeNonseqCycles16;
	} else {
		cpu->gprs[ARM_PC] += WORD_SIZE_THUMB;
		cpu->cycles += 2 * (1 + (int32_t)cpu->memory.activeSeqCycles16);
	}
}

// arg = rd[2:0] | rm[5:3] | cond[9:6] | simm8[17:10]
static BC_HOT void bc_thumb_cmp_reg_bcc(struct ARMCore* cpu, unsigned arg) {
	uint8_t rd = arg & 7u;
	uint8_t rm = (arg >> 3) & 7u;
	uint8_t cond = (arg >> 6) & 0xFu;
	int32_t m = cpu->gprs[rd];
	int32_t n = cpu->gprs[rm];
	int32_t d = (int32_t)((uint32_t)m - (uint32_t)n);
	cpu->cpsr.flags = 0;
	cpu->cpsr.n = ARM_SIGN(d);
	cpu->cpsr.z = !d;
	cpu->cpsr.c = ARM_BORROW_FROM(m, n, d);
	cpu->cpsr.v = ARM_V_SUBTRACTION(m, n, d);
	if (bc_check_cond(cpu, cond)) {
		int8_t simm8 = (int8_t)((arg >> 10) & 0xFFu);
		uint32_t target = (cpu->gprs[ARM_PC] + WORD_SIZE_THUMB) + (uint32_t)((int32_t)simm8 << 1);
		cpu->memory.setActiveRegion(cpu, target, false);
		cpu->gprs[ARM_PC] = target + WORD_SIZE_THUMB;
		cpu->cycles += 4 + 3 * (int32_t)cpu->memory.activeSeqCycles16 + (int32_t)cpu->memory.activeNonseqCycles16;
	} else {
		cpu->gprs[ARM_PC] += WORD_SIZE_THUMB;
		cpu->cycles += 2 * (1 + (int32_t)cpu->memory.activeSeqCycles16);
	}
}

// arg = rd[2:0] | rm_src[5:3] | is_signed[6] | is_byte[7]
static BC_HOT void bc_thumb_extend(struct ARMCore* cpu, unsigned arg) {
	cpu->gprs[ARM_PC] += WORD_SIZE_THUMB;
	uint8_t rd = arg & 7u;
	uint8_t rm = (arg >> 3) & 7u;
	int32_t src = cpu->gprs[rm];
	int32_t d;
	if (arg & 0x80u) {
		cpu->cpsr.c = 0;
		d = (arg & 0x40u) ? (int32_t)(int8_t)src : (int32_t)(uint8_t)src;
	} else {
		cpu->cpsr.c = 0;
		d = (arg & 0x40u) ? (int32_t)(int16_t)src : (int32_t)(uint16_t)src;
	}
	cpu->gprs[rd] = d;
	cpu->cpsr.n = ARM_SIGN(d);
	cpu->cpsr.z = !d;
	cpu->cycles += 2 * (1 + (int32_t)cpu->memory.activeSeqCycles16);
}
#endif

// arg = (literal_addr & 0x0FFFFFFCu) | (rd[2:0] << 28)
static BC_HOT void bc_thumb_ldr_pc(struct ARMCore* cpu, unsigned arg) {
	int cur = 1 + (int)cpu->memory.activeSeqCycles16;
	uint8_t rd = (uint8_t)(arg >> 28);
	uint32_t addr = arg & 0x0FFFFFFCu;
	cpu->gprs[rd] = (int32_t)cpu->memory.load32(cpu, addr, &cur);
	cur += (int)cpu->memory.activeNonseqCycles16 - (int)cpu->memory.activeSeqCycles16;
	cpu->cycles += cur;
}

static inline uint32_t bc_tag_pc(uint32_t tag) {
	return tag & (tag & 1u ? ~1u : ~3u);
}

static inline uint32_t bc_hash(uint32_t pc, enum ExecutionMode mode) {
	uint32_t x = (pc >> 1) ^ (pc >> 10) ^ ((uint32_t)mode << 7);
	return x & BC_SET_MASK;
}

#ifdef MGBA_JIT
// Where a block starts to count its runs. Much of a game runs once per frame: if
// all of it started at 0, all of it would be translated in the same frame.
static inline uint32_t bc_cold(uint32_t tag) {
	return (tag * 0x9E3779B1u) >> 29;
}
#endif

static inline bool bc_is_cacheable_region(uint32_t region) {
	return region == GBA_REGION_BIOS || region == GBA_REGION_EWRAM || region == GBA_REGION_IWRAM ||
	       (region >= GBA_REGION_ROM0 && region <= GBA_REGION_ROM2_EX);
}

// The GPIO port is in the ROM and changes all the time, with every bit that a game
// gets from the cartridge's clock. Too often to drop blocks for it: instructions
// from there are never kept, the interpreter runs them.
static inline bool bc_is_gpio(uint32_t pc, uint32_t step) {
	uint32_t offset = pc & (GBA_SIZE_ROM0 - 1);
	return pc >> 24 >= GBA_REGION_ROM0 && offset + step > GPIO_REG_DATA && offset < GPIO_REG_CONTROL + 2u;
}

static inline bool bc_is_wram_region(uint32_t region) {
	return region == GBA_REGION_EWRAM || region == GBA_REGION_IWRAM;
}

static inline bool bc_thumb_ends_block(uint16_t op) {
	if ((op & 0xF000u) == 0xD000u) {
		return true;
	}
	if ((op & 0xF800u) == 0xE000u) {
		return true;
	}
	if ((op & 0xF800u) == 0xF800u) {
		return true;
	}
	if ((op & 0xFF00u) == 0x4700u) {
		return true;
	}
	if ((op & 0xFC00u) == 0x4400u && (op & 0x0087u) == 0x0087u) {
		return true;
	}
	if ((op & 0xFF00u) == 0xBD00u) {
		return true;
	}
	if ((op & 0xFF00u) == 0xBE00u) {
		return true;
	}
	return false;
}

static inline bool bc_arm_ends_block(uint32_t op) {
	if ((op & 0x0E000000u) == 0x0A000000u) {
		return true;
	}
	if ((op & 0x0FFFFFD0u) == 0x012FFF10u) {
		return true;
	}
	if ((op & 0x0F000000u) == 0x0F000000u) {
		return true;
	}
	if ((op & 0x0E108000u) == 0x08108000u) {
		return true;
	}
	if ((op & 0x0C10F000u) == 0x0410F000u) {
		return true;
	}
	if ((op & 0x0C00F000u) == 0x0000F000u) {
		return true;
	}
	if ((op & 0x0FB00000u) == 0x01200000u || (op & 0x0FB00000u) == 0x03200000u) {
		return true;
	}
	if ((op & 0x0E10F090u) == 0x0010F090u) {
		return true;
	}
	return false;
}

static inline uint32_t bc_wram_page(uint32_t address) {
	return (address >> 24) == 2 ? ((address & 0x3FFFFu) >> 6) : (4096u + ((address & 0x7FFFu) >> 6));
}

// The epoch of a WRAM block that starts at `address`.
static inline uint32_t bc_wram_epoch(uint32_t address) {
	uint32_t page = bc_wram_page(address);
	return page << 16 | s_page_gen[page];
}

static inline void bc_mark_wram_pages(uint32_t start_pc, uint32_t bytes) {
	uint32_t region = start_pc >> 24;
	uint32_t end = start_pc + bytes - 1u;
	for (uint32_t a = start_pc & ~63u; a <= (end & ~63u); a += 64u) {
		uint32_t bit = (region == 2) ? ((a & 0x3FFFFu) >> 6) : (4096u + ((a & 0x7FFFu) >> 6));
		g_arm_bc_wram_pages[bit >> 5] |= (1u << (bit & 31u));
	}
}

void ARMBlockCacheReset(struct ARMCore* cpu) {
	s_bc.cpu = cpu;
	ARMBlockCacheFlush();
}

void ARMBlockCacheFlush(void) {
	memset(s_table, 0, sizeof(s_table));
	memset(g_arm_bc_wram_pages, 0, sizeof(g_arm_bc_wram_pages));
	s_bc.pool_used = 0;
	ARMJitInvalidate();
}

// The instruction pool is full. Translated blocks stay; they rarely need theirs.
static void bc_empty_pool(void) {
#ifdef MGBA_JIT
	for (uint32_t i = 0; i < BC_SETS * BC_WAYS; ++i) {
		if (s_table[i].code >= ARM_JIT_CODE_MIN) {
			s_table[i].gone = 1u;
		} else {
			memset(&s_table[i], 0, sizeof(s_table[i]));
		}
	}
	// g_arm_bc_wram_pages stays: too many marks only cost a check
#else
	memset(s_table, 0, sizeof(s_table));
	memset(g_arm_bc_wram_pages, 0, sizeof(g_arm_bc_wram_pages));
#endif
	s_bc.pool_used = 0;
}

void ARMBlockCacheInvalidateWRAM(uint32_t bit) {
	BP_COUNT(wram_flushes);
	// The blocks that start on this page or on one of the two before it (in
	// the same RAM, which wraps). All of the blocks over this page are gone,
	// so it needs no watching until one is built again.
	uint32_t base = bit < 4096u ? 0u : 4096u;
	uint32_t mask = bit < 4096u ? 4095u : 511u;
	g_arm_bc_wram_pages[bit >> 5] &= ~(1u << (bit & 31u));
	for (uint32_t k = 0; k < BC_WRAM_SPAN_PAGES; ++k) {
		uint32_t page = base + ((bit - base - k) & mask);
		if (__builtin_expect(++s_page_gen[page] == 0, 0)) {
			// A generation came round again: an old block could match it.
			ARMBlockCacheFlush();
			break;
		}
	}
	// The running block may have rewritten itself, or code later in it: end it
	// after this instruction, so the dispatch checks the epoch before the next.
	// No event is due then; the event check only rebases the cycle count.
	// During the event check (DMA) it sets nextEvent anew after each event.
	if (s_bc.cpu) {
		s_bc.cpu->nextEvent = s_bc.cpu->cycles;
	}
}

void ARMBlockCacheReplaceWRAM(const void* ewram, const void* newEwram, const void* iwram, const void* newIwram) {
	// No guest code is running: the next event is the state's
	int32_t next_event = s_bc.cpu ? s_bc.cpu->nextEvent : 0;
	for (uint32_t bit = 0; bit < 4608u; ++bit) {
		if (!(g_arm_bc_wram_pages[bit >> 5] >> (bit & 31u) & 1u)) {
			continue;
		}
		size_t at = (bit < 4096u ? bit : bit - 4096u) * 64u;
		const uint8_t* from = bit < 4096u ? ewram : iwram;
		const uint8_t* to = bit < 4096u ? newEwram : newIwram;
		if (memcmp(from + at, to + at, 64u)) {
			ARMBlockCacheInvalidateWRAM(bit);
		}
	}
	if (s_bc.cpu) {
		s_bc.cpu->nextEvent = next_event;
	}
	s_bc.event_tag = 0;
}

static inline void bc_encode_thumb(ARMBlockInsn* out, uint16_t op, uint32_t cur_pc) {
	if ((op & 0xF800u) == 0xE000u) {
		int16_t simm = (int16_t)((op & 0x07FFu) << 5);
		uint32_t target = (cur_pc + 4u) + (uint32_t)((int32_t)simm >> 4);
		out->fn = (void*)bc_thumb_b;
		out->arg = target & 0x0FFFFFFEu;
		return;
	}
	if ((op & 0xF000u) == 0xD000u) {
		uint8_t cond = (op >> 8) & 0xFu;
		if (cond < 14u) {
			int8_t simm = (int8_t)(op & 0xFFu);
			uint32_t target = (cur_pc + 4u) + (uint32_t)((int32_t)simm << 1);
			out->fn = (void*)bc_thumb_bcc;
			out->arg = (target & 0x0FFFFFFEu) | ((uint32_t)cond << 28);
			return;
		}
	}
	if ((op & 0xF800u) == 0x4800u) {
		uint32_t addr = ((cur_pc + 4u) & ~3u) + ((uint32_t)(op & 0xFFu) << 2);
		out->fn = (void*)bc_thumb_ldr_pc;
		out->arg = (addr & 0x0FFFFFFCu) | (((uint32_t)((op >> 8) & 7u)) << 28);
		return;
	}
	out->fn = (void*)_thumbTable[op >> 6];
	out->arg = op;
}

#ifdef BC_FUSE
static inline bool bc_try_fuse_thumb(ARMBlockInsn* prev, uint16_t prev_op, uint16_t curr_op) {
	// Superinstruction 1: CMP Rd, #imm8 + B<cond>
	if ((prev_op & 0xF800u) == 0x2800u && (curr_op & 0xF000u) == 0xD000u) {
		uint8_t cond = (curr_op >> 8) & 0xFu;
		if (cond < 14u) {
			uint32_t rd = (prev_op >> 8) & 7u;
			uint32_t imm8 = prev_op & 0xFFu;
			uint32_t simm8 = curr_op & 0xFFu;
			prev->fn = (void*)bc_thumb_cmp_imm_bcc;
			prev->arg = rd | ((uint32_t)cond << 3) | (imm8 << 7) | (simm8 << 15);
			return true;
		}
	}
	// Superinstruction 2: CMP Rn, Rm + B<cond>
	if ((prev_op & 0xFFC0u) == 0x4280u && (curr_op & 0xF000u) == 0xD000u) {
		uint8_t cond = (curr_op >> 8) & 0xFu;
		if (cond < 14u) {
			uint32_t rd = prev_op & 7u;
			uint32_t rm = (prev_op >> 3) & 7u;
			uint32_t simm8 = curr_op & 0xFFu;
			prev->fn = (void*)bc_thumb_cmp_reg_bcc;
			prev->arg = rd | (rm << 3) | ((uint32_t)cond << 6) | (simm8 << 10);
			return true;
		}
	}
	// Superinstruction 3: LSL Rd, Rm, #16/#24 + ASR/LSR Rd, Rd, #16/#24
	if ((prev_op & 0xF800u) == 0x0000u && ((curr_op & 0xF800u) == 0x0800u || (curr_op & 0xF800u) == 0x1000u)) {
		uint32_t imm1 = (prev_op >> 6) & 0x1Fu;
		uint32_t imm2 = (curr_op >> 6) & 0x1Fu;
		uint32_t rd1 = prev_op & 7u;
		uint32_t rd2 = curr_op & 7u;
		uint32_t rn2 = (curr_op >> 3) & 7u;
		if (rd1 == rd2 && rd1 == rn2 && imm1 == imm2 && (imm1 == 16u || imm1 == 24u)) {
			uint32_t rm_src = (prev_op >> 3) & 7u;
			uint32_t is_signed = ((curr_op & 0xF800u) == 0x1000u) ? 1u : 0u;
			uint32_t is_byte = (imm1 == 24u) ? 1u : 0u;
			prev->fn = (void*)bc_thumb_extend;
			prev->arg = rd1 | (rm_src << 3) | (is_signed << 6) | (is_byte << 7);
			return true;
		}
	}
	return false;
}
#endif

// Makes the memory at pc the active region, if it isn't. setActiveRegion() is
// the branch bookkeeping as well (idle loop detection and halt, the ROM
// prefetch buffer): called where the interpreter has no branch, it would make
// the guest's timing depend on when blocks are built or left.
static inline BC_HOT void bc_activate(struct ARMCore* cpu, uint32_t pc) {
	const struct GBAMemory* memory = &((const struct GBA*)cpu->master)->memory;
	uint32_t region = pc >> 24;
	bool active = (int)region == memory->activeRegion &&
	              (region < GBA_REGION_ROM0 || (pc & (GBA_SIZE_ROM0 - 1)) < memory->romSize);
#ifdef MGBA_ROM_CACHE
	if (pc >= 0x08000000u && g_rom_cache_check_mask && (pc < g_rom_cache_pc_lo || pc >= g_rom_cache_pc_hi)) {
		active = false;
	}
#endif
	if (!active) {
		cpu->memory.setActiveRegion(cpu, pc, false);
	}
}

// The branch at the end of a block in the BIOS. If it leaves the BIOS, the second
// prefetched word is what the game reads there from then on, so it has to be the
// one that the interpreter would have now.
static void bc_bios_arm_branch(struct ARMCore* cpu, uint32_t op) {
	LOAD_32(cpu->prefetch[1], cpu->gprs[ARM_PC] & cpu->memory.activeMask, cpu->memory.activeRegion);
	_armTable[((op >> 16) & 0xFF0u) | ((op >> 4) & 0x00Fu)](cpu, op);
}
static void bc_bios_thumb_branch(struct ARMCore* cpu, unsigned op) {
	LOAD_16(cpu->prefetch[1], cpu->gprs[ARM_PC] & cpu->memory.activeMask, cpu->memory.activeRegion);
	_thumbTable[op >> 6](cpu, op);
}

// Not inlined into the run loop: IRAM is full, and this is the rare path.
#ifdef MGBA_JIT
#define BC_BUILD // internal RAM is for the translated code
#else
#define BC_BUILD MGBA_HOT_HIGH
#endif
static BC_BUILD __attribute__((noinline)) const ARMBlockHeader* bc_build_block(struct ARMCore* cpu,
                                                                                    uint32_t start_pc,
                                                                                    enum ExecutionMode mode, uint32_t plain) {
	uint32_t region = start_pc >> 24;
	uint32_t step = (mode == MODE_THUMB) ? WORD_SIZE_THUMB : WORD_SIZE_ARM;
	if (!bc_is_cacheable_region(region) || bc_is_gpio(start_pc, step)) {
		return NULL;
	}

	// Only where a hit would switch too, so a miss runs the guest as a hit does.
	bc_activate(cpu, start_pc);
	if (!cpu->memory.activeMask) {
		return NULL;
	}

	// A block that was invalidated (code written to WRAM) takes its old place
	// in the set, and in the pool if it still fits. A new one goes first in
	// its set, and the others move back. The last one is dropped, but rather
	// one that isn't translated.
	uint32_t tag = (start_pc & ~1u) | (uint32_t)mode | plain;
	ARMBlockHeader* ways = &s_table[bc_hash(tag & ~1u, mode) * BC_WAYS];
	ARMBlockHeader* hdr = ways;
	uint32_t way = 0;
	while (way < BC_WAYS && !(ways[way].count && ways[way].tag == tag)) {
		++way;
	}
	if (way < BC_WAYS) {
		hdr = &ways[way];
	} else {
		uint32_t drop = BC_WAYS - 1u;
#ifdef MGBA_JIT
		while (drop && ways[drop].code >= ARM_JIT_CODE_MIN) {
			--drop;
		}
		if (ways[drop].code >= ARM_JIT_CODE_MIN) {
			drop = BC_WAYS - 1u;
		}
#endif
		for (uint32_t i = 0; i < drop; ++i) {
			if (!ways[i].count) {
				drop = i;
			}
		}
		memmove(&ways[1], &ways[0], drop * sizeof(*ways));
	}
	uint32_t code = 0;
#ifdef MGBA_JIT
	code = bc_cold(tag);
	if (hdr->tag == tag && hdr->gone && !(hdr->is_wram && (uint16_t)hdr->epoch != s_page_gen[hdr->epoch >> 16])) {
		code = hdr->code;
	}
#endif
	uint32_t old_count = hdr->tag == tag && !hdr->native && !hdr->gone ? hdr->count : 0;
	uint32_t old_offset = hdr->offset;

	if (s_bc.pool_used + BC_MAX_BLOCK_LEN > BC_POOL_CAP) {
		BP_COUNT(pool_flushes);
		bc_empty_pool();
		old_count = 0;
	}

#ifdef MGBA_NATIVE_BIOS
	if (mode == MODE_ARM && region == GBA_REGION_BIOS) {
		unsigned native = ARMBiosFind(cpu->memory.activeRegion, start_pc & cpu->memory.activeMask);
		if (native) {
			hdr->tag = tag;
			hdr->epoch = 0;
			hdr->offset = 0;
			hdr->count = 1;
			hdr->is_wram = 0u;
			hdr->native = native;
			hdr->gone = 0u;
			hdr->due = 0u;
			hdr->code = 0;
			return hdr;
		}
	}
#endif

#ifdef MGBA_NATIVE_MIXER
	if (mode == MODE_ARM && region == GBA_REGION_IWRAM && !plain) {
		unsigned native = ARMMixerFind(cpu->memory.activeRegion, start_pc & cpu->memory.activeMask);
		if (native) {
			uint32_t loop = start_pc - ARMMixerEntry(native);
			bc_mark_wram_pages(loop, ARM_MIXER_BYTES);
			hdr->tag = tag;
			hdr->epoch = bc_wram_epoch(loop);
			hdr->offset = 0;
			hdr->count = 1;
			hdr->is_wram = 1u;
			hdr->native = native;
			hdr->gone = 0u;
			hdr->due = 0u;
			hdr->code = 0;
			return hdr;
		}
	}
#endif

	uint16_t offset = (uint16_t)s_bc.pool_used;
	uint32_t active_mask = cpu->memory.activeMask;
	uint32_t count = 0;
	uint32_t raw_insns = 0;
#ifdef BC_FUSE
	uint16_t prev_op = 0;
	bool prev_fusible = false;
#endif

	for (uint32_t i = 0; i < BC_MAX_BLOCK_LEN; ++i) {
		uint32_t cur_pc = start_pc + i * step;
		if ((cur_pc >> 24) != region || bc_is_gpio(cur_pc, step)) {
			break;
		}
		if (((cur_pc ^ start_pc) & ~active_mask) != 0) {
			break;
		}
#ifdef MGBA_ROM_CACHE
		if (region >= GBA_REGION_ROM0 && g_rom_cache_check_mask) {
			if (cur_pc < g_rom_cache_pc_lo || cur_pc >= g_rom_cache_pc_hi) {
				break;
			}
		}
#endif
		if (mode == MODE_THUMB) {
			uint16_t op;
			LOAD_16(op, cur_pc & active_mask, cpu->memory.activeRegion);
			++raw_insns;
			BP_BUILD_OP(op);
#ifdef BC_FUSE
			if (prev_fusible && bc_try_fuse_thumb(&s_pool[offset + count - 1u], prev_op, op)) {
				prev_fusible = false;
				if (bc_thumb_ends_block(op)) {
					break;
				}
				continue;
			}
			prev_op = op;
			prev_fusible = true;
#endif
			bc_encode_thumb(&s_pool[offset + count], op, cur_pc);
			++count;
			if (bc_thumb_ends_block(op)) {
				if (region == GBA_REGION_BIOS) {
					s_pool[offset + count - 1u] = (ARMBlockInsn){(void*)bc_bios_thumb_branch, op};
				}
				break;
			}
		} else {
			uint32_t op;
			LOAD_32(op, cur_pc & active_mask, cpu->memory.activeRegion);
			s_pool[offset + count].fn = (void*)_armTable[((op >> 16) & 0xFF0u) | ((op >> 4) & 0x00Fu)];
			s_pool[offset + count].arg = op;
			++count;
			++raw_insns;
			BP_BUILD_OP(op);
			if (bc_arm_ends_block(op)) {
				if (region == GBA_REGION_BIOS) {
					s_pool[offset + count - 1u].fn = (void*)bc_bios_arm_branch;
				}
				break;
			}
		}
	}

	if (count == 0) {
		return NULL;
	}

	if (count <= old_count) {
		memcpy(&s_pool[old_offset], &s_pool[offset], count * sizeof(*s_pool));
		offset = (uint16_t)old_offset;
	} else {
		s_bc.pool_used += count;
	}
	bool is_wram = bc_is_wram_region(region);
	if (is_wram) {
		bc_mark_wram_pages(start_pc, raw_insns * step);
	}

	hdr->tag = tag;
	hdr->epoch = is_wram ? bc_wram_epoch(start_pc) : 0u;
	hdr->offset = offset;
	hdr->count = (uint8_t)count;
	hdr->is_wram = is_wram ? 1u : 0u;
	hdr->native = 0u;
	hdr->gone = 0u;
	hdr->due = 0u;
	hdr->code = code;
	return hdr;
}

static inline BC_HOT void bc_sync_prefetch(struct ARMCore* cpu) {
	if (cpu->executionMode == MODE_THUMB) {
		uint32_t pc = (cpu->gprs[ARM_PC] - WORD_SIZE_THUMB) & ~1u;
		bc_activate(cpu, pc);
		LOAD_16(cpu->prefetch[0], pc & cpu->memory.activeMask, cpu->memory.activeRegion);
		LOAD_16(cpu->prefetch[1], (pc + WORD_SIZE_THUMB) & cpu->memory.activeMask, cpu->memory.activeRegion);
	} else {
		uint32_t pc = (cpu->gprs[ARM_PC] - WORD_SIZE_ARM) & ~3u;
		bc_activate(cpu, pc);
		LOAD_32(cpu->prefetch[0], pc & cpu->memory.activeMask, cpu->memory.activeRegion);
		LOAD_32(cpu->prefetch[1], (pc + WORD_SIZE_ARM) & cpu->memory.activeMask, cpu->memory.activeRegion);
	}
}

// Blocks don't keep the pipeline words up to date; open bus reads them. In a
// handler the PC is that of the interpreter, so this gives its words.
void ARMBlockCacheSyncPrefetch(struct ARMCore* cpu) {
	if (cpu->memory.accessSource != mACCESS_DMA) {
		bc_sync_prefetch(cpu);
	}
}

static inline bool bc_miss(const ARMBlockHeader* hdr, uint32_t tag) {
	return hdr->count == 0 || hdr->tag != tag || (hdr->is_wram && (uint16_t)hdr->epoch != s_page_gen[hdr->epoch >> 16]);
}

static inline const ARMBlockHeader* bc_find(uint32_t tag) {
	const ARMBlockHeader* hdr = &s_table[bc_hash(tag & ~1u, (enum ExecutionMode)(tag & 1u)) * BC_WAYS];
	for (uint32_t i = 0; i < BC_WAYS; ++i, ++hdr) {
		if (!bc_miss(hdr, tag)) {
			return hdr;
		}
	}
	return NULL;
}

#ifdef MGBA_JIT
uint32_t ARMBlockCacheFindCode(uint32_t tag) {
	const ARMBlockHeader* hdr = bc_find(tag);
	return hdr && hdr->code >= ARM_JIT_CODE_MIN ? hdr->code : 0;
}

// The block loses its place in internal RAM
void ARMBlockCacheSetSlow(uint32_t tag, uint32_t fast, uint32_t slow) {
	ARMBlockHeader* hdr = &s_table[bc_hash(tag & ~1u, (enum ExecutionMode)(tag & 1u)) * BC_WAYS];
	for (uint32_t i = 0; i < BC_WAYS; ++i, ++hdr) {
		if (hdr->tag == tag && hdr->code == fast) {
			hdr->code = slow;
			hdr->due = 0;
		}
	}
}

// Out of the way of the run loop: see bc_build_block()
static __attribute__((noinline)) void bc_drop_code(struct ARMCore* cpu) {
	for (uint32_t i = 0; i < BC_SETS * BC_WAYS; ++i) {
		if (s_table[i].gone) {
			memset(&s_table[i], 0, sizeof(s_table[i]));
		}
		s_table[i].code = s_table[i].native ? 0 : bc_cold(s_table[i].tag);
		s_table[i].due = 0;
	}
	ARMJitRestart(cpu);
}

static __attribute__((noinline)) void bc_translate(struct ARMCore* cpu, ARMBlockHeader* hdr, uint32_t slow) {
	uint32_t start_pc = bc_tag_pc(hdr->tag);
	bool thumb = hdr->tag & 1u;
	struct ARMJitBlock block = {
		.tag = hdr->tag,
		.code = (const uint8_t*)cpu->memory.activeRegion + (start_pc & cpu->memory.activeMask & (thumb ? ~1u : ~3u)),
		.count = hdr->count,
		.gen = hdr->is_wram ? &s_page_gen[hdr->epoch >> 16] : NULL,
		.genValue = (uint16_t)hdr->epoch,
	};
	uint32_t code = ARMJitTranslate(cpu, &block, slow);
	hdr->code = code ? code : slow ? slow : BC_NO_CODE;
}

#ifdef MGBA_NATIVE_MIXER
static __attribute__((noinline)) void bc_translate_mixer(ARMBlockHeader* hdr) {
	hdr->code = ARMJitTranslateMixer(hdr->tag, hdr->native, &s_page_gen[hdr->epoch >> 16], (uint16_t)hdr->epoch);
}
#endif

// An event came due in the translated block `tag`. That happens a few hundred
// times per frame, wherever the time goes: the blocks it keeps happening in
// get the internal RAM.
static __attribute__((noinline)) void bc_sample(struct ARMCore* cpu, uint32_t tag) {
	static uint32_t window, missed;
	ARMBlockHeader* hdr = (ARMBlockHeader*)bc_find(tag);
	if (!hdr || hdr->code < ARM_JIT_CODE_MIN || g_arm_jit_stale || !ARMJitHasFast()) {
		return;
	}
	++window;
	++g_arm_jit_stats.samples;
	if (ARMJitIsFast(hdr->code)) {
		++g_arm_jit_stats.fastSamples;
		return;
	}
	++missed;
	if (ARMJitFastFull()) {
		// The game has moved on if much of it runs elsewhere now
		if (window < BC_WINDOW) {
			return;
		}
		bool empty = missed > window / 4;
		window = missed = 0;
		if (!empty) {
			return;
		}
		ARMJitEmptyFast();
		return;
	}
	if (hdr->due < BC_DUE && ++hdr->due == BC_DUE && !hdr->gone && !hdr->native) {
		bc_activate(cpu, bc_tag_pc(tag));
		bc_translate(cpu, hdr, hdr->code);
	}
}
#endif

#ifdef MGBA_JIT
// Goes on after an event in the middle of the block it came in: translated, with
// the cycles of the next instructions added already, or from instruction `first`.
// NULL if the guest is elsewhere now.
struct bc_middle {
	uint32_t tag, first, code, a2;
};
static __attribute__((noinline)) const ARMBlockHeader* bc_resume(struct ARMCore* cpu, struct bc_middle* m) {
	uint32_t tag = s_bc.event_tag;
	s_bc.event_tag = 0;
	enum ExecutionMode mode = cpu->executionMode;
	uint32_t step = mode == MODE_THUMB ? WORD_SIZE_THUMB : WORD_SIZE_ARM;
	uint32_t pc = (cpu->gprs[ARM_PC] - step) & ~(step - 1u);
	uint32_t insn = (pc - bc_tag_pc(tag)) / step;
	if ((tag & 1u) != (uint32_t)mode || !insn || insn >= BC_MAX_BLOCK_LEN || g_arm_jit_stale) {
		return NULL;
	}
	const ARMBlockHeader* hdr = bc_find(tag);
	if (!hdr || hdr->native) {
		return NULL;
	}
	m->tag = tag;
	struct ARMJitMiddle middle;
	if (hdr->code >= ARM_JIT_CODE_MIN && !(cpu->cpsr.n && cpu->cpsr.z) &&
	    ARMJitFindMiddle(tag, hdr->code, insn, &middle) && cpu->cycles + middle.cost < cpu->nextEvent) {
		bc_activate(cpu, pc);
		cpu->cycles += middle.cost;
		m->code = middle.code;
		m->a2 = middle.a2;
		return hdr;
	}
	if (hdr->gone || insn >= hdr->count) {
		return NULL;
	}
	bc_activate(cpu, pc);
	m->first = insn;
	return hdr;
}
#endif

BC_HOT void ARMBlockCacheRunLoop(struct ARMCore* cpu) {
	BP_ENTER(cpu);
	while (cpu->cycles < cpu->nextEvent) {
		enum ExecutionMode mode = cpu->executionMode;
		uint32_t step = (mode == MODE_THUMB) ? WORD_SIZE_THUMB : WORD_SIZE_ARM;
		uint32_t start_pc = (cpu->gprs[ARM_PC] - step) & ~(step - 1u);
		uint32_t tag = start_pc | (uint32_t)mode;

#ifdef MGBA_BLOCK_PROFILE
		uint32_t set = bc_hash(start_pc, mode);
#endif
		uint32_t first = 0;
#ifdef MGBA_JIT
		struct bc_middle middle = {0};
		const ARMBlockHeader* hdr;
		if (__builtin_expect(s_bc.event_tag, 0) && (hdr = bc_resume(cpu, &middle))) {
			tag = middle.tag;
			first = middle.first;
			goto found;
		}
		hdr = bc_find(tag);
#else
		const ARMBlockHeader* hdr = bc_find(tag);
#endif
		if (__builtin_expect(!hdr, 0)) {
#ifdef MGBA_BLOCK_PROFILE
			uint32_t used = 0, same = 0;
			for (uint32_t i = 0; i < BC_WAYS; ++i) {
				const ARMBlockHeader* way = &s_table[set * BC_WAYS + i];
				used += way->count != 0;
				same += way->count && way->tag == tag;
			}
			if (same) {
				BP_COUNT(miss_stale);
			} else if (used == BC_WAYS) {
				BP_COUNT(miss_conflict);
			} else {
				BP_COUNT(miss_cold);
			}
#endif
			BP_BUILD_BEGIN();
			hdr = bc_build_block(cpu, start_pc, mode, 0);
			if (__builtin_expect(!hdr, 0)) {
				BP_COUNT(fallbacks);
				bc_sync_prefetch(cpu);
				ARMRun(cpu);
				return;
			}
			BP_BUILD_END(tag, set);
		} else {
#ifdef MGBA_ROM_CACHE
			if (__builtin_expect(start_pc >= 0x08000000u && g_rom_cache_check_mask &&
			                         (start_pc < g_rom_cache_pc_lo || start_pc >= g_rom_cache_pc_hi),
			                     0)) {
				cpu->memory.setActiveRegion(cpu, start_pc, false);
			}
#endif
		}

#ifdef MGBA_NATIVE_MIXER
		if (__builtin_expect(hdr->native && (int)start_pc >> 24 == GBA_REGION_IWRAM, 0)) {
#ifdef MGBA_JIT
			if (__builtin_expect(!hdr->code && !g_arm_jit_stale, 0)) {
				bc_translate_mixer((ARMBlockHeader*)hdr);
			}
#endif
			if (ARMMixerRun(cpu, hdr->native)) {
				BP_BLOCK_BEGIN(tag, set);
				BP_BLOCK_END(cpu, 1);
				continue;
			}
			tag |= BC_PLAIN;
			hdr = bc_find(tag);
			if (!hdr) {
				hdr = bc_build_block(cpu, start_pc, mode, BC_PLAIN);
			}
		}
#endif
#ifdef MGBA_JIT
		if (__builtin_expect(g_arm_jit_stale, 0)) {
			bc_drop_code(cpu);
			continue; // the block may be gone with it
		}
		// N and Z at once (only MSR can do that) has no place in the translated code's registers
		if (hdr->code >= ARM_JIT_CODE_MIN && !(cpu->cpsr.n && cpu->cpsr.z)) {
			middle.code = hdr->code;
			middle.a2 = hdr->tag;
		}
	found:
		if (middle.code) {
			const struct ARMJitStop* stop = g_arm_jit_enter(cpu, middle.code, middle.a2);
			if (!stop) {
				continue;
			}
			if (cpu->cycles >= cpu->nextEvent) {
				bc_sample(cpu, stop->tag);
				s_bc.event_tag = stop->tag;
				goto exit_loop;
			}
			mode = (enum ExecutionMode)(stop->tag & 1u);
			first = stop->index;
			tag = stop->tag;
			hdr = bc_find(tag);
			if (__builtin_expect(!hdr, 0)) {
				continue; // a block of its own from here
			}
		}
		if (__builtin_expect(hdr->gone, 0)) {
			hdr = bc_build_block(cpu, bc_tag_pc(tag), mode, tag & 1u ? 0 : tag & BC_PLAIN);
			if (__builtin_expect(!hdr, 0)) {
				bc_sync_prefetch(cpu);
				ARMRun(cpu);
				return;
			}
		}
		if (hdr->code < BC_HEAT && !hdr->native) {
			ARMBlockHeader* heat = (ARMBlockHeader*)hdr;
			if (++heat->code == BC_HEAT) {
				bc_translate(cpu, heat, 0);
			}
		}
#endif
		const ARMBlockInsn* insns = &s_pool[hdr->offset];
		uint32_t count = hdr->count;
		BP_BLOCK_BEGIN(tag, set);

		if (mode == MODE_THUMB) {
			for (uint32_t i = first; i < count; ++i) {
				cpu->gprs[ARM_PC] += WORD_SIZE_THUMB;
				((ThumbInstruction)insns[i].fn)(cpu, insns[i].arg);
				if (cpu->cycles >= cpu->nextEvent) {
					BP_BLOCK_END(cpu, i + 1u);
					s_bc.event_tag = tag;
					goto exit_loop;
				}
			}
		} else {
#ifdef MGBA_NATIVE_BIOS
			if (__builtin_expect(hdr->native, 0)) {
				ARMBiosRun(cpu, hdr->native);
				BP_BLOCK_END(cpu, count);
				continue;
			}
#endif
			for (uint32_t i = first; i < count; ++i) {
				uint32_t op = insns[i].arg;
				cpu->gprs[ARM_PC] += WORD_SIZE_ARM;
				unsigned cond = op >> 28;
				if (cond != 0xEu) {
					if (!bc_check_cond(cpu, (uint8_t)cond)) {
						cpu->cycles += ARM_PREFETCH_CYCLES;
						BP_SKIPPED();
						if (cpu->cycles >= cpu->nextEvent) {
							BP_BLOCK_END(cpu, i + 1u);
							s_bc.event_tag = tag;
							goto exit_loop;
						}
						continue;
					}
				}
				((ARMInstruction)insns[i].fn)(cpu, op);
				if (cpu->cycles >= cpu->nextEvent) {
					BP_BLOCK_END(cpu, i + 1u);
					s_bc.event_tag = tag;
					goto exit_loop;
				}
			}
		}
		BP_BLOCK_END(cpu, count);
	}

exit_loop:
	BP_EVENTS_BEGIN();
	bc_sync_prefetch(cpu);
	cpu->irqh.processEvents(cpu);
	BP_EVENTS_END();
}

#endif
