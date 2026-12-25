/* Copyright (c) 2026
 * Finds the blocks of the guest's code, has them translated by arm_jit.c the first
 * time they run, and enters them. What is left to do one instruction at a time is
 * in bc_step(), and in ARMRun() for code that can't be kept.
 */
#include "arm_blockcache.h"

#ifndef MGBA_DISABLE_BLOCKCACHE

#include "arm_bios.h"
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
#define BC_HOT IRAM_ATTR
#define BC_LARGE EXT_RAM_BSS_ATTR __attribute__((aligned(128)))
#else
#define BC_HOT
#define BC_LARGE
#endif

#ifdef MGBA_ROM_CACHE
extern uint32_t g_rom_cache_pc_lo;
extern uint32_t g_rom_cache_pc_hi;
extern uint32_t g_rom_cache_check_mask;
#endif

#define BC_MAX_BLOCK_LEN 16u

// For the simulator: cycles that passed outside of translated code
#ifdef MGBA_JIT_SIM
#define BC_STEPPED(CPU, RUN)                                                  \
	do {                                                                      \
		int32_t before = (CPU)->cycles;                                       \
		RUN;                                                                  \
		if ((CPU)->cycles > before) {                                         \
			g_arm_jit_stats.stepped += (uint32_t)((CPU)->cycles - before);    \
		}                                                                     \
	} while (0)
#else
#define BC_STEPPED(CPU, RUN) (void)(RUN)
#endif

#define BC_SETS 8192u
// The newest block of a set first. Games use up to 12000 blocks within seconds;
// with two ways, blocks that ran in every frame pushed each other out.
#define BC_WAYS 4u
#define BC_SET_MASK (BC_SETS - 1u)

typedef struct {
	uint32_t tag;     // start_pc | mode (bit 0 = MODE_THUMB) | BC_PLAIN
	uint32_t epoch;   // WRAM blocks: page << 16 | s_page_gen[page]; 0 for ROM/BIOS
	uint8_t count;    // number of instructions in block (0 = empty)
	uint8_t is_wram : 1; // EWRAM/IWRAM
	uint8_t native : 4;  // ARMMixerFind(), ARMBiosFind()
	uint8_t due : 2;     // events that came due in it, see bc_sample()
	uint32_t code;       // the translated block; smaller than ARM_JIT_CODE_MIN: none yet
} ARMBlockHeader;

#ifndef BC_WINDOW
#define BC_WINDOW 100000u // events; some seconds
#endif
#define BC_DUE 3u       // events in a block before it moves to internal RAM
_Static_assert(sizeof(ARMBlockHeader) == ARM_JIT_HEADER_BYTES, "header layout");
_Static_assert(offsetof(ARMBlockHeader, code) == ARM_JIT_HEADER_CODE, "header layout");
_Static_assert(BC_SETS == ARM_JIT_SETS && BC_WAYS == ARM_JIT_WAYS, "table layout");

// 4096 EWRAM 64B pages + 512 IWRAM 64B pages = 4608 bits = 144 uint32_t words (576 bytes).
// Kept in internal DRAM so GBAStore* never touches PSRAM on normal data writes.
uint32_t g_arm_bc_wram_pages[144];

// In PSRAM (512 KiB): a game runs through thousands of blocks every second.
static BC_LARGE ARMBlockHeader s_table[BC_SETS * BC_WAYS];
// A generation per WRAM page (the bits of g_arm_bc_wram_pages): a store of
// code to a page ends the blocks over it, and only those.
static BC_LARGE uint16_t s_page_gen[4608];
const void* const g_arm_bc_table = s_table;
// A block covers its first page and at most the two after it (the native
// mixer loops, up to 112 bytes; other blocks 64 at most).
#define BC_WRAM_SPAN_PAGES 3u

static struct {
	struct ARMCore* cpu;  // since ARMBlockCacheReset
	uint32_t event_tag;   // the block that the last event came in, or 0
} s_bc;

static const uint16_t s_condition_lut[16] = {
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

static inline bool bc_check_cond(const struct ARMCore* cpu, uint32_t cond) {
	unsigned flags = cpu->cpsr.flags >> 4;
	return (s_condition_lut[cond] & (1u << flags)) != 0;
}

static inline uint32_t bc_tag_pc(uint32_t tag) {
	return tag & (tag & 1u ? ~1u : ~3u);
}

static inline uint32_t bc_hash(uint32_t pc, enum ExecutionMode mode) {
	uint32_t x = (pc >> 1) ^ (pc >> 10) ^ ((uint32_t)mode << 7);
	return x & BC_SET_MASK;
}


static inline bool bc_is_cacheable_region(uint32_t region) {
	return region == GBA_REGION_BIOS || region == GBA_REGION_EWRAM || region == GBA_REGION_IWRAM ||
	       (region >= GBA_REGION_ROM0 && region <= GBA_REGION_ROM2_EX);
}

// The GPIO port is in the ROM and changes all the time, with every bit that a game
// gets from the cartridge's clock. Too often to drop blocks for it: instructions
// from there are never kept, ARMRun() takes them one by one.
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
	ARMJitInvalidate();
}

void ARMBlockCacheInvalidateWRAM(uint32_t bit) {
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

// Not inlined into the run loop: this is the rare path, and internal RAM is for
// the translated code. NULL if no code can be kept from there: the GPIO port, and
// memory where nobody would notice a change.
static __attribute__((noinline)) const ARMBlockHeader* bc_build_block(struct ARMCore* cpu, uint32_t start_pc,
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

	// A block that was invalidated (code written to WRAM) takes its old place in
	// the set. A new one goes first in its set, and the others move back. The last
	// one is dropped.
	uint32_t tag = (start_pc & ~1u) | (uint32_t)mode | plain;
	ARMBlockHeader* ways = &s_table[bc_hash(tag & ~1u, mode) * BC_WAYS];
	ARMBlockHeader* hdr = ways;
	uint32_t way = 0;
	while (way < BC_WAYS && !(ways[way].count && ways[way].tag == tag)) {
		++way;
	}
	ARMBlockHeader old = {0};
	if (way < BC_WAYS) {
		hdr = &ways[way];
		if (hdr->is_wram && hdr->code >= ARM_JIT_CODE_MIN && !g_arm_jit_stale) {
			old = *hdr;
		}
	} else {
		uint32_t drop = BC_WAYS - 1u;
		for (uint32_t i = 0; i < drop; ++i) {
			if (!ways[i].count) {
				drop = i;
			}
		}
		memmove(&ways[1], &ways[0], drop * sizeof(*ways));
	}
	memset(hdr, 0, sizeof(*hdr));

#ifdef MGBA_NATIVE_BIOS
	if (mode == MODE_ARM && region == GBA_REGION_BIOS) {
		unsigned native = ARMBiosFind(cpu->memory.activeRegion, start_pc & cpu->memory.activeMask);
		if (native) {
			hdr->tag = tag;
			hdr->count = 1;
			hdr->native = native;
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
			hdr->count = 1;
			hdr->is_wram = 1u;
			hdr->native = native;
			if (old.native == native && ARMJitRenew(old.code, tag, NULL, (uint16_t)hdr->epoch)) {
				hdr->code = old.code;
			}
			return hdr;
		}
	}
#endif

	uint32_t active_mask = cpu->memory.activeMask;
	uint32_t count = 0;
	while (count < BC_MAX_BLOCK_LEN) {
		uint32_t cur_pc = start_pc + count * step;
		if ((cur_pc >> 24) != region || bc_is_gpio(cur_pc, step) || ((cur_pc ^ start_pc) & ~active_mask)) {
			break;
		}
#ifdef MGBA_ROM_CACHE
		if (region >= GBA_REGION_ROM0 && g_rom_cache_check_mask &&
		    (cur_pc < g_rom_cache_pc_lo || cur_pc >= g_rom_cache_pc_hi)) {
			break;
		}
#endif
		++count;
		if (mode == MODE_THUMB) {
			uint16_t op;
			LOAD_16(op, cur_pc & active_mask, cpu->memory.activeRegion);
			if (bc_thumb_ends_block(op)) {
				break;
			}
		} else {
			uint32_t op;
			LOAD_32(op, cur_pc & active_mask, cpu->memory.activeRegion);
			if (bc_arm_ends_block(op)) {
				break;
			}
		}
	}
	if (count == 0) {
		return NULL;
	}

	hdr->tag = tag;
	hdr->count = (uint8_t)count;
	if (bc_is_wram_region(region)) {
		bc_mark_wram_pages(start_pc, count * step);
		hdr->epoch = bc_wram_epoch(start_pc);
		hdr->is_wram = 1u;
		// Mostly it is the same code: games copy routines to RAM again and again,
		// or have data next to them.
		if (old.code && !old.native && old.count == count &&
		    ARMJitRenew(old.code, tag, (const uint8_t*)cpu->memory.activeRegion + (start_pc & active_mask),
		                (uint16_t)hdr->epoch)) {
			hdr->code = old.code;
			hdr->due = old.due;
		}
	}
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
		s_table[i].code = 0;
		s_table[i].due = 0;
	}
	ARMJitRestart(cpu);
}

// No code only if there was no room: g_arm_jit_stale is set then, and the next
// time there is. `slow`: the block has code in PSRAM and moves to internal RAM.
static __attribute__((noinline)) void bc_translate(struct ARMCore* cpu, ARMBlockHeader* hdr, uint32_t slow) {
	uint32_t start_pc = bc_tag_pc(hdr->tag);
	struct ARMJitBlock block = {
		.tag = hdr->tag,
		.code = (const uint8_t*)cpu->memory.activeRegion + (start_pc & cpu->memory.activeMask),
		.count = hdr->count,
		.gen = hdr->is_wram ? &s_page_gen[hdr->epoch >> 16] : NULL,
		.genValue = (uint16_t)hdr->epoch,
	};
	uint32_t code = ARMJitTranslate(cpu, &block, slow);
	hdr->code = code ? code : slow;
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
	if (!hdr || hdr->code < ARM_JIT_CODE_MIN || g_arm_jit_stale) {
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
	if (hdr->due < BC_DUE && ++hdr->due == BC_DUE && !hdr->native) {
		bc_activate(cpu, bc_tag_pc(tag));
		bc_translate(cpu, hdr, hdr->code);
	}
}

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
	if (insn >= hdr->count) {
		return NULL;
	}
	bc_activate(cpu, pc);
	m->first = insn;
	return hdr;
}

// Instructions of a block one by one, each by its handler: up to a due event that
// is closer than what the translated code pays for at once, on from there to where
// that can be entered again, and while N and Z are both set. False once an event
// is due.
static __attribute__((noinline)) bool bc_step(struct ARMCore* cpu, uint32_t tag, uint32_t first, uint32_t count) {
	bool thumb = tag & 1u;
	uint32_t step = thumb ? WORD_SIZE_THUMB : WORD_SIZE_ARM;
	uint32_t start_pc = bc_tag_pc(tag);
	bool bios = start_pc >> 24 == GBA_REGION_BIOS;
	for (uint32_t i = first; i < count; ++i) {
		uint32_t at = start_pc + i * step;
		uint32_t pc = at + 2 * step;
		cpu->gprs[ARM_PC] = (int32_t)pc;
		if (thumb) {
			uint32_t op;
			LOAD_16(op, at & cpu->memory.activeMask, cpu->memory.activeRegion);
			if (bios) {
				LOAD_16(cpu->prefetch[1], pc & cpu->memory.activeMask, cpu->memory.activeRegion);
			}
			_thumbTable[op >> 6](cpu, op);
		} else {
			uint32_t op;
			LOAD_32(op, at & cpu->memory.activeMask, cpu->memory.activeRegion);
			if (bios) {
				LOAD_32(cpu->prefetch[1], pc & cpu->memory.activeMask, cpu->memory.activeRegion);
			}
			if (bc_check_cond(cpu, op >> 28)) {
				_armTable[((op >> 16) & 0xFF0u) | ((op >> 4) & 0x00Fu)](cpu, op);
			} else {
				cpu->cycles += ARM_PREFETCH_CYCLES;
			}
		}
		if (cpu->cycles >= cpu->nextEvent) {
			s_bc.event_tag = tag;
			return false;
		}
		if ((uint32_t)cpu->gprs[ARM_PC] != pc) {
			break; // it has branched
		}
	}
	return true;
}

BC_HOT void ARMBlockCacheRunLoop(struct ARMCore* cpu) {
	while (cpu->cycles < cpu->nextEvent) {
		if (__builtin_expect(g_arm_jit_stale, 0)) {
			bc_drop_code(cpu);
		}
		enum ExecutionMode mode = cpu->executionMode;
		uint32_t step = (mode == MODE_THUMB) ? WORD_SIZE_THUMB : WORD_SIZE_ARM;
		uint32_t start_pc = (cpu->gprs[ARM_PC] - step) & ~(step - 1u);
		uint32_t tag = start_pc | (uint32_t)mode;
		struct bc_middle middle = {0};
		const ARMBlockHeader* hdr;

		if (s_bc.event_tag && (hdr = bc_resume(cpu, &middle))) {
			if (!middle.code) {
				BC_STEPPED(cpu, bc_step(cpu, middle.tag, middle.first, hdr->count));
				continue;
			}
		} else {
			hdr = bc_find(tag);
			if (__builtin_expect(!hdr, 0)) {
				hdr = bc_build_block(cpu, start_pc, mode, 0);
				if (__builtin_expect(!hdr, 0)) {
					cpu->gprs[ARM_PC] = (int32_t)(start_pc + step); // aligned
					bc_sync_prefetch(cpu);
					ARMRun(cpu); // counts for itself
					return;
				}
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
				if (__builtin_expect(!hdr->code, 0)) {
					bc_translate_mixer((ARMBlockHeader*)hdr);
				}
				if (ARMMixerRun(cpu, hdr->native)) {
					continue;
				}
				tag |= BC_PLAIN;
				hdr = bc_find(tag);
				if (!hdr) {
					hdr = bc_build_block(cpu, start_pc, mode, BC_PLAIN);
				}
			}
#endif
#ifdef MGBA_NATIVE_BIOS
			if (__builtin_expect(hdr->native, 0)) {
				ARMBiosRun(cpu, hdr->native);
				continue;
			}
#endif
			if (__builtin_expect(hdr->code < ARM_JIT_CODE_MIN, 0)) {
				bc_translate(cpu, (ARMBlockHeader*)hdr, 0);
				if (hdr->code < ARM_JIT_CODE_MIN) {
					if (!g_arm_jit_stale) { // can't happen: arm_jit.c has room for any block
						bc_step(cpu, tag, 0, hdr->count);
					}
					continue; // no room: all code is dropped now
				}
			}
			// N and Z at once (only MSR can do that) has no place in the translated code's registers
			if (__builtin_expect(cpu->cpsr.n && cpu->cpsr.z, 0)) {
				BC_STEPPED(cpu, bc_step(cpu, tag, 0, hdr->count));
				continue;
			}
			middle.code = hdr->code;
			middle.a2 = hdr->tag;
		}

		const struct ARMJitStop* stop = g_arm_jit_enter(cpu, middle.code, middle.a2);
		if (!stop) {
			continue;
		}
		if (cpu->cycles >= cpu->nextEvent) {
			bc_sample(cpu, stop->tag);
			s_bc.event_tag = stop->tag;
			break;
		}
		hdr = bc_find(stop->tag);
		if (hdr) { // else a block of its own from here
			BC_STEPPED(cpu, bc_step(cpu, stop->tag, stop->index, hdr->count));
		}
	}

	bc_sync_prefetch(cpu);
	cpu->irqh.processEvents(cpu);
}

#endif
