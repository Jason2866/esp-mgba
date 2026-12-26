// Random ARM and Thumb programs, and the sound mixer's loops with random
// values. Each runs twice: in the interpreter, then translated or natively.
// Registers, flags and time have to be the same at every event, and the RAM at
// the end.
// Arguments: cpu first count | jumps first count | mixer first count | gpio first count
#include <malloc.h>
#include <mgba-util/vfs.h>
#include <mgba/core/core.h>
#include <mgba/core/log.h>
#include <mgba/gba/core.h>
#include <mgba/internal/arm/arm.h>
#include <mgba/internal/arm/isa-inlines.h>
#include <mgba/internal/gba/gba.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "arm/arm_blockcache.h"
#include "arm/arm_jit.h"
#include "arm/arm_mixer.h"

#define IWRAM_WORDS (GBA_SIZE_IWRAM / 4)
#define EWRAM_WORDS 16384 // the part that is used and compared
#define ROM_BYTES (2u << 20)
#define MAX_FAILURES 5

static struct ARMCore* cpu;
static struct GBA* gba;
static uint32_t* rom;

// ---- random numbers ----

static uint32_t next(uint32_t* state) {
	*state ^= *state << 13;
	*state ^= *state >> 17;
	*state ^= *state << 5;
	return *state;
}
static uint32_t s_random;
static uint32_t any32(void) {
	return next(&s_random);
}
static uint32_t below(uint32_t n) {
	return any32() % n;
}
static bool one_in(uint32_t n) {
	return below(n) == 0;
}
static void seed(uint32_t test, uint32_t salt) {
	s_random = test * 2654435761u + salt;
	if (!s_random) s_random = 1;
}

// ---- events: here the state is noted ----

#define MAX_EVENTS 4000
#define NOTED 21
static uint32_t s_log[MAX_EVENTS][NOTED], s_ref[MAX_EVENTS][NOTED];
static unsigned s_events;
static struct {
	uint32_t random;    // for the time to the next event...
	uint32_t longest;   // up to this (0: 300)...
	int32_t interval;   // ...unless this is set
	int32_t due;        // when, in cycles
	int32_t before;     // cycles since the last event, up to a stop without one
	int32_t time_left;
	uint32_t program;   // address; it ends when the PC gets out of there
	uint32_t bytes;
	bool stopped;
} s_run;

static bool s_jumps, s_translated;
static void rewrite_code(void);

static void on_event(struct ARMCore* c) {
	if (s_run.stopped) {
		c->nextEvent = INT32_MAX; // ARMRun() waits for that
		return;
	}
	if (c->cycles < s_run.due && !c->halted) {
		// Only a store to a page that is marked as code. Which ones are depends on
		// the blocks from before, and the guest can't tell.
		s_run.due -= c->cycles;
		s_run.time_left -= c->cycles;
		s_run.before += c->cycles;
		c->cycles = 0;
		c->nextEvent = s_run.due;
		return;
	}
	if (s_events < MAX_EVENTS) {
		uint32_t* l = s_log[s_events++];
		memcpy(l, c->gprs, 16 * 4);
		if (c->executionMode == MODE_ARM) l[ARM_PC] &= ~3u;
		l[16] = c->cpsr.packed;
		l[17] = (uint32_t)(s_run.before + c->cycles);
		l[18] = gba->memory.lastPrefetchedPc;
		l[19] = gba->lastJump & (c->executionMode == MODE_ARM ? ~3u : ~0u);
		l[20] = gba->memory.activeRegion == GBA_REGION_BIOS ? 0 : gba->memory.biosPrefetch;
	}
	s_run.time_left -= c->cycles;
	if (c->halted) { // by an idle loop: here every event wakes it up
		c->halted = 0;
		s_run.time_left -= 100;
	}
	c->cycles = 0; // as the core does
	if (s_translated && s_jumps && s_events % 5 == 0) {
		rewrite_code();
	}
	if (s_run.interval) {
		c->nextEvent = s_run.interval;
	} else {
		uint32_t longest = next(&s_run.random) & 7 ? (s_run.longest ? s_run.longest : 300) : 12;
		c->nextEvent = 1 + (int32_t)(next(&s_run.random) % longest);
	}
	s_run.due = c->nextEvent;
	s_run.before = 0;
	if (s_run.time_left < 0 || (uint32_t)c->gprs[ARM_PC] - s_run.program >= s_run.bytes) s_run.stopped = true;
}

// Programs that overwrite themselves get to the BIOS with any numbers, and it may
// be busy for hours with them
static void on_swi(struct ARMCore* c, int immediate) {}

static void on_breakpoint(struct ARMCore* c, int immediate) {
	s_run.stopped = true;
	c->nextEvent = c->cycles;
}

// Translated, or instruction by instruction. The interpreter gets the next two
// instructions anew each time: a program that overwrites them runs the old ones
// otherwise, as on the GBA. Translated code runs the new ones. And after a jump
// to an ARM address that isn't aligned it keeps the lowest bits, unlike the GBA.
static void run(void) {
	while (!s_run.stopped) {
		if (s_translated) {
			ARMRunLoop(cpu);
		} else {
			if (cpu->executionMode == MODE_ARM) cpu->gprs[ARM_PC] &= ~3;
			ARMBlockCacheSyncPrefetch(cpu);
			ARMRun(cpu);
		}
	}
}

static void start_cpu(uint32_t pc) {
	cpu->cpsr.packed = 0x1F;
	cpu->spsr.packed = 0;
	cpu->privilegeMode = MODE_SYSTEM;
	cpu->executionMode = MODE_ARM;
	cpu->shifterCarryOut = 0;
	cpu->shifterOperand = 0;
	cpu->halted = 0;
	memset(cpu->bankedRegisters, 0, sizeof(cpu->bankedRegisters));
	gba->hardCrash = false;
	gba->haltPending = false;
	gba->idleDetectionStep = 0;
	gba->idleDetectionFailures = 0;
	gba->idleOptimization = IDLE_LOOP_DETECT;
	gba->idleLoop = GBA_IDLE_LOOP_NONE;
	gba->memory.lastPrefetchedPc = 0;
	gba->lastJump = 0;
	cpu->gprs[ARM_PC] = (int32_t)pc;
	ARMWritePC(cpu);
	gba->memory.biosPrefetch = 0;
	cpu->cycles = 0;
	s_run.stopped = false;
	s_run.before = 0;
	s_events = 0;
}

static void print_differences(const uint32_t* ref, const uint32_t* now, unsigned n) {
	for (unsigned i = 0; i < n; i++) {
		if (ref[i] == now[i]) continue;
		printf("  %s%u: interpreter %08lx, translated %08lx\n", i < 16 ? "r" : "value ", i, (unsigned long)ref[i],
		       (unsigned long)now[i]);
	}
}

// ---- random programs ----

// r6, r7, r10, r11 and sp point to memory and stay as they are; code may change
// the others.
static const uint8_t s_free[] = {0, 1, 2, 3, 4, 5, 8, 9, 12, 14};
static uint32_t free_reg(void) {
	return s_free[below(sizeof(s_free))];
}
static uint32_t any_reg(void) {
	return below(15);
}
static uint32_t reg_or_pc(void) {
	return one_in(20) ? ARM_PC : any_reg();
}

static uint32_t alu_op(void) { // operation and S; compares always set the flags
	uint32_t op = below(16);
	return op << 21 | (op >= 8 && op < 12 ? 1 : below(2)) << 20;
}

static uint32_t base_reg(uint32_t* load) { // r7 may point to ROM: only loads
	uint32_t base = !one_in(3) ? 10 : one_in(2) ? 7 : 11;
	if (base == 7) *load = 1;
	return base;
}

static uint32_t random_arm(void) {
	uint32_t cond = (one_in(3) ? below(15) : 14) << 28;
	uint32_t rd = free_reg(), up = below(2) << 23, load = below(2);
	switch (below(15)) {
		case 0:
		case 1:
		case 2: // immediate
			return cond | 1 << 25 | alu_op() | reg_or_pc() << 16 | rd << 12 | (one_in(3) ? below(16) : 0) << 8 |
			       below(256);
		case 3:
		case 4: // shifted by a constant
			return cond | alu_op() | reg_or_pc() << 16 | rd << 12 | (one_in(3) ? 0 : below(32)) << 7 | below(4) << 5 |
			       reg_or_pc();
		case 5: // shifted by a register
			return cond | alu_op() | any_reg() << 16 | rd << 12 | any_reg() << 8 | below(4) << 5 | 0x10 | any_reg();
		case 6: { // MUL, MLA
			uint32_t accumulate = below(2);
			return cond | accumulate << 21 | below(2) << 20 | rd << 16 | (accumulate ? any_reg() : 0) << 12 |
			       any_reg() << 8 | 0x90 | any_reg();
		}
		case 7: { // UMULL and the like
			uint32_t high = free_reg();
			while (high == rd) high = free_reg();
			return cond | 1 << 23 | below(8) << 20 | high << 16 | rd << 12 | any_reg() << 8 | 0x90 | any_reg();
		}
		case 8:
		case 9: { // LDR, STR
			uint32_t base = base_reg(&load);
			uint32_t pre = base == 10 ? below(2) : 1;
			uint32_t writeback = base == 10 && pre ? below(2) : 0;
			uint32_t offset = pre && !writeback ? below(256) : below(8) * 4;
			return cond | 1 << 26 | pre << 24 | up | below(2) << 22 | writeback << 21 | load << 20 | base << 16 |
			       rd << 12 | offset;
		}
		case 10: // register offset, r6 is small
			return cond | 3 << 25 | 1 << 24 | up | below(2) << 22 | load << 20 | (10 + below(2)) << 16 | rd << 12 |
			       below(4) << 7 | 6;
		case 11: { // halfwords and signed bytes
			uint32_t base = base_reg(&load), immediate = below(2), offset = below(200);
			return cond | 1 << 24 | up | immediate << 22 | load << 20 | base << 16 | rd << 12 |
			       (immediate ? (offset >> 4) << 8 | (offset & 15) : 6) | 1 << 7 | (load ? 1 + below(3) : 1) << 5 |
			       1 << 4;
		}
		case 12: { // LDM, STM
			uint32_t base = one_in(4) ? 11 : 10, list = 0;
			for (unsigned i = 0; i < sizeof(s_free); i++) {
				if (one_in(3)) list |= 1u << s_free[i];
			}
			if (!list) list = 1;
			if (!load && one_in(4)) list |= 1u << base;
			return cond | 1 << 27 | below(4) << 23 | below(2) << 21 | load << 20 | base << 16 | list;
		}
		case 13: // MSR CPSR_f, #flags: the only one that can set N and Z at once
			return cond | 0x0328F200 | (one_in(2) ? 12 + below(4) : below(16));
		default: // MRS, SWP
			return one_in(2) ? cond | 0x010F0000 | rd << 12
			                 : cond | 0x01000090 | below(2) << 22 | 10 << 16 | rd << 12 | free_reg();
	}
}

static uint32_t random_thumb(void) {
	uint32_t rd = below(6);
	switch (below(13)) {
		case 0: return below(3) << 11 | below(32) << 6 | below(8) << 3 | rd;
		case 1: return 3 << 11 | below(4) << 9 | below(8) << 6 | below(8) << 3 | rd;
		case 2: return 1 << 13 | below(4) << 11 | rd << 8 | below(256);
		case 3:
		case 4: return 0x4000 | below(16) << 6 | below(8) << 3 | rd;
		case 5: { // high registers: r8, r9, r11, r12
			uint32_t to = one_in(3) ? 8 + below(2) + (one_in(4) ? 3 : 0) : rd;
			return 0x4400 | below(3) << 8 | (to & 8) << 4 | below(14) << 3 | (to & 7);
		}
		case 6: {
			static const uint16_t ops[6] = {0x6000, 0x6800, 0x7000, 0x7800, 0x8000, 0x8800};
			return ops[below(6)] | below(32) << 6 | 7 << 3 | rd;
		}
		case 7: return 0x5000 | below(8) << 9 | 6 << 6 | 7 << 3 | rd;
		case 8: return 0x9000 | below(2) << 11 | rd << 8 | below(64);
		case 9: return one_in(2) ? 0xA000 | below(2) << 11 | rd << 8 | below(256) : 0x4800 | rd << 8 | below(100);
		case 10: return 0xB400 | (one_in(2) ? 0x800 : below(2) << 8) | (1 + below(63)); // POP, PUSH
		case 11: return 0xC000 | below(2) << 11 | 7 << 8 | (1 + below(63));
		default: return 0xB000 | below(2) << 7 | below(8);
	}
}

static uint32_t s_program[64];
static unsigned s_words;

static uint32_t branch_to_start(unsigned from) {
	return 0xEA000000 | ((0u - from - 2) & 0xFFFFFF);
}

static void make_program(bool thumb) {
	memset(s_program, 0, sizeof(s_program));
	uint32_t* p = s_program;
	*p++ = 0xE3A0C403; // mov r12, #0x03000000
	*p++ = 0xE28CCA07; // add r12, r12, #0x7000
	*p++ = 0xE89C2CC0; // ldmia r12, {r6, r7, r10, r11, sp}
	unsigned n = 6 + below(20);
	if (!thumb) {
		for (unsigned i = 0; i < n; i++) {
			bool skip = i < n - 1 && one_in(9); // a conditional branch forward
			*p++ = skip ? below(14) << 28 | 0x0A000000 | below(n - i - 1) : random_arm();
		}
	} else {
		*p++ = 0xE28FC001; // add r12, pc, #1
		*p++ = 0xE12FFF1C; // bx r12
		uint16_t* start = (uint16_t*)p;
		uint16_t* t = start;
		n *= 2;
		for (unsigned i = 0; i < n; i++) {
			if (i < n - 1 && one_in(9)) {
				uint32_t skip = below(n - i - 1);
				*t++ = skip ? 0xD000 | below(14) << 8 | (skip - 1) : 0x46C0;
			} else if (i < n - 1 && one_in(12)) { // a pair the block cache runs as one
				uint32_t rd = below(6), by = one_in(2) ? 24 : 16;
				*t++ = by << 6 | below(6) << 3 | rd;
				*t++ = (one_in(2) ? 0x1000 : 0x0800) | by << 6 | rd << 3 | rd;
				i++;
			} else {
				*t++ = random_thumb();
			}
		}
		*t = 0xD000 | below(14) << 8 | ((0u - (unsigned)(t - start) - 2) & 255); // loop
		t++;
		if ((t - start) & 1) *t++ = 0x46C0;
		*t++ = 0x4778; // bx pc: back to ARM
		*t++ = 0x46C0;
		p += (t - start) / 2;
	}
	*p = branch_to_start((unsigned)(p - s_program));
	s_words = (unsigned)(p - s_program) + 1;
}

// Pieces of code in several ROM pages and in both RAMs that branch to each other
#define PIECES 9
#define PIECE_WORDS 24
static const uint32_t s_places[PIECES] = {0x08002000, 0x08012100, 0x0801FF90, 0x08150200,
                                          0x03001000, 0x03001200, 0x02008000, 0x0A132000, 0x00002000};
static uint32_t s_pieces[PIECES][PIECE_WORDS];

// As if the game stored the same code again: its translation stays in use
static void rewrite_code(void) {
	for (unsigned i = 0; i < PIECES; i++) {
		ARMBlockCacheNotifyWRAMRange(s_places[i], sizeof(s_pieces[i])); // only does something for RAM
	}
}

static void make_pieces(void) {
	bool thumb[PIECES];
	for (unsigned i = 0; i < PIECES; i++) thumb[i] = i && one_in(2); // the first one sets the registers
	memset(s_pieces, 0, sizeof(s_pieces));
	for (unsigned i = 0; i < PIECES; i++) {
		uint32_t* p = s_pieces[i];
		unsigned n = 1 + below(6), to = below(PIECES), maybe = below(PIECES);
		uint32_t target = s_places[to] + (to ? thumb[to] : 12), there = s_places[maybe] + (maybe ? 0 : 12);
		bool near = thumb[maybe] == thumb[i] && s_places[maybe] >> 24 == s_places[i] >> 24;
		if (!i) {
			*p++ = 0xE3A0C403; // as in make_program()
			*p++ = 0xE28CCA07;
			*p++ = 0xE89C2CC0;
		}
		if (thumb[i]) {
			uint16_t* start = (uint16_t*)p;
			uint16_t* t = start;
			for (unsigned k = 0; k < n; k++) *t++ = (uint16_t)random_thumb();
			if (near && one_in(2)) { // over a BL, which reaches other pages
				*t++ = (uint16_t)(0xD000 | below(14) << 8 | 1);
				uint32_t offset = there - (s_places[i] + (uint32_t)((uint8_t*)t - (uint8_t*)s_pieces[i])) - 4;
				*t++ = (uint16_t)(0xF000 | (offset >> 12 & 0x7FF));
				*t++ = (uint16_t)(0xF800 | (offset >> 1 & 0x7FF));
			}
			if ((t - start) & 1) *t++ = 0x46C0;
			uint32_t r = below(6);
			*t++ = (uint16_t)(0x4800 | r << 8); // ldr r, [pc]; bx r
			*t++ = (uint16_t)(0x4700 | r << 3);
			p += (t - start) / 2;
		} else {
			for (unsigned k = 0; k < n; k++) *p++ = random_arm();
			if (near) { // B or BL
				uint32_t offset = there - (s_places[i] + (uint32_t)((uint8_t*)p - (uint8_t*)s_pieces[i])) - 8;
				*p++ = below(14) << 28 | 0x0A000000 | below(2) << 24 | (offset >> 2 & 0xFFFFFF);
			}
			if (one_in(2) && !(target & 1)) {
				*p++ = 0xE51FF004; // ldr pc, [pc, #-4]
			} else {
				uint32_t r = free_reg();
				*p++ = 0xE59F0000 | r << 12; // ldr r, [pc]; bx r
				*p++ = 0xE12FFF10 | r;
			}
		}
		*p = target;
	}
}

static uint32_t s_iwram[IWRAM_WORDS], s_ewram[EWRAM_WORDS]; // at the start
static uint32_t s_ref_iwram[IWRAM_WORDS], s_ref_ewram[EWRAM_WORDS];

static uint32_t* host(uint32_t address) {
	switch (address >> 24) {
		case 0: return &gba->memory.bios[address / 4];
		case 2: return &gba->memory.wram[(address & (GBA_SIZE_EWRAM - 1)) / 4];
		case 3: return &gba->memory.iwram[(address & (GBA_SIZE_IWRAM - 1)) / 4];
		default: return &rom[(address & 0xFFFFFF) / 4];
	}
}

// `loaded`: the RAM comes as from a saved state, and blocks from before may stay
static void run_program(uint32_t test, uint32_t address, uint16_t waitcnt, bool loaded) {
	static uint8_t before_iwram[GBA_SIZE_IWRAM], before_ewram[GBA_SIZE_EWRAM];
	memcpy(before_iwram, gba->memory.iwram, sizeof(before_iwram));
	memcpy(before_ewram, gba->memory.wram, sizeof(before_ewram));
	GBAAdjustWaitstates(gba, waitcnt);
	memcpy(gba->memory.iwram, s_iwram, sizeof(s_iwram));
	memset(gba->memory.wram, 0, GBA_SIZE_EWRAM);
	memcpy(gba->memory.wram, s_ewram, sizeof(s_ewram));
	memset(gba->video.vram, 0, GBA_SIZE_VRAM);
	memset(gba->video.palette, 0, GBA_SIZE_PALETTE_RAM);
	memset(&gba->video.oam, 0, GBA_SIZE_OAM);
	memset(gba->memory.io, 0, 512);
	if (gba->memory.savedata.data && gba->memory.savedata.type == GBA_SAVEDATA_SRAM) {
		memset(gba->memory.savedata.data, 0xFF, GBA_SIZE_SRAM);
	}
	if (s_jumps) {
		for (unsigned i = 0; i < PIECES; i++) memcpy(host(s_places[i]), s_pieces[i], sizeof(s_pieces[i]));
	} else {
		memcpy(host(address), s_program, sizeof(s_program));
	}
	if (loaded) {
		ARMBlockCacheReplaceWRAM(before_ewram, gba->memory.wram, before_iwram, gba->memory.iwram);
	} else {
		ARMBlockCacheFlush();
	}

	seed(test, 0x5BD1E995);
	for (int i = 0; i < 15; i++) cpu->gprs[i] = (int32_t)(one_in(3) ? below(300) : any32());
	uint32_t flags = any32() & 15;
	start_cpu(address);
	cpu->cpsr.flags = flags << 4;
	cpu->nextEvent = s_run.due = 37;
	s_run.random = s_random | 1;
	s_run.interval = 0;
	s_run.time_left = 40000;
	s_run.program = s_jumps ? 0 : address;
	s_run.bytes = s_jumps ? 0x0C000000 : 400;
	run();
}

static int test_cpu(uint32_t first, uint32_t count) {
	int failures = 0;
	unsigned long events = 0;
	for (uint32_t test = first; test < first + count && failures < MAX_FAILURES; test++) {
		seed(test, 1);
		bool thumb = below(2);
		// IWRAM, ROM (sometimes across the end of a 64 KB page) or EWRAM
		uint32_t address = one_in(3) ? 0x03001000 : one_in(4) ? 0x02008000 : 0x08002000 + (one_in(40) ? 0xDF80 : 0);
		if (one_in(5)) address = one_in(2) ? 0x00002000 : 0x0A002000 + below(2) * 0x02000000; // BIOS, the ROM's mirrors
		uint16_t waitcnt = (uint16_t)((one_in(4) ? any32() : 0x4317) & 0x67FF);
		if (s_jumps) {
			address = s_places[0];
			make_pieces();
		} else {
			make_program(thumb);
		}
		for (unsigned i = 0; i < IWRAM_WORDS; i++) s_iwram[i] = any32();
		for (unsigned i = 0; i < EWRAM_WORDS; i++) s_ewram[i] = any32();
		uint32_t* bases = &s_iwram[0x7000 / 4]; // r6, r7, r10, r11, sp
		bases[0] = below(64);
		bases[1] = 0x08004100 + (thumb ? 0 : below(4));
		if (thumb && !one_in(3)) bases[1] = 0x03004000 + below(2) * 2;
		else if (thumb && one_in(2)) bases[1] = 0x02004000;
		bases[2] = (one_in(5) ? 0x02005000 : 0x03005000) + (one_in(9) ? below(4) : 0);
		bases[3] = 0x02006000;
		bases[4] = one_in(6) ? 0x02007800 : 0x03006800;

		// For jumps the second pass goes on with other code in some of the RAM, as
		// after loading a state
		for (int pass = 0; pass <= s_jumps; pass++) {
			static uint32_t first_pieces[PIECES][PIECE_WORDS], new_pieces[PIECES][PIECE_WORDS];
			if (pass) {
				memcpy(first_pieces, s_pieces, sizeof(s_pieces));
				seed(test, 3);
				make_pieces();
				for (unsigned i = 0; i < PIECES; i++) {
					if (s_places[i] >> 25 != 1 || one_in(2)) // not RAM
						memcpy(s_pieces[i], first_pieces[i], sizeof(s_pieces[i]));
				}
				memcpy(new_pieces, s_pieces, sizeof(s_pieces));
			}
			s_translated = false;
			run_program(test, address, waitcnt, false);
			unsigned ref_events = s_events;
			memcpy(s_ref, s_log, sizeof(s_ref));
			memcpy(s_ref_iwram, gba->memory.iwram, sizeof(s_ref_iwram));
			memcpy(s_ref_ewram, gba->memory.wram, sizeof(s_ref_ewram));
			s_translated = true;
			if (pass) {
				memcpy(s_pieces, first_pieces, sizeof(s_pieces));
				run_program(test, address, waitcnt, false);
				memcpy(s_pieces, new_pieces, sizeof(s_pieces));
			}
			run_program(test, address, waitcnt, pass);
			events += s_events;

			unsigned same = 0;
			while (same < s_events && same < ref_events && !memcmp(s_log[same], s_ref[same], sizeof(s_ref[0]))) same++;
			bool ram = !memcmp(s_ref_iwram, gba->memory.iwram, sizeof(s_ref_iwram)) &&
			           !memcmp(s_ref_ewram, gba->memory.wram, sizeof(s_ref_ewram));
			if (same == s_events && same == ref_events && ram) continue;
			failures++;
			printf("%s %lu: %s at %08lx, WAITCNT %04x: event %u of %u (interpreter: %u)%s%s\n",
			       s_jumps ? "jumps" : "cpu", (unsigned long)test, thumb ? "Thumb" : "ARM", (unsigned long)address,
			       waitcnt, same, s_events, ref_events, ram ? "" : ", RAM differs",
			       pass ? ", after loading other code" : "");
			if (same < s_events && same < ref_events) print_differences(s_ref[same], s_log[same], NOTED);
			if (same) printf("  the event before was at pc %08lx\n", (unsigned long)s_ref[same - 1][ARM_PC]);
			if (failures == 1) {
				printf("  program:");
				const uint32_t* words = s_jumps ? s_pieces[0] : s_program;
				for (unsigned i = 0; i < (s_jumps ? PIECES * PIECE_WORDS : s_words); i++) {
					printf(" %08lx", (unsigned long)words[i]);
				}
				printf("\n");
			}
			break;
		}
	}
	printf("%s %lu to %lu: %d wrong, %lu events compared\n", s_jumps ? "jumps" : "cpu", (unsigned long)first,
	       (unsigned long)(first + count - 1), failures, events);
	return failures;
}

// ---- the mixer's loops, see arm_mixer.c ----

#define BREAKPOINT 0xE1200070
static const uint32_t s_mono[] = {0xE5956000, 0xE009019E, 0xE0809BC9, 0xE00C099A, 0xE3CCC8FF, 0xE08C6466,
                                  0xE08EE004, 0xE1B09BAE, 0x0A000007, 0xE3CEE5FE, 0xE0522009, 0xDAFFFFD4,
                                  0xE2599001, 0x00800001, 0x11B300D9, 0xE1F310D1, 0xE0411000, 0xE2955101,
                                  0x3AFFFFED, 0xE4856004, 0xE2588004, 0xCAFFFFE9, BREAKPOINT};
static const uint32_t s_stereo[] = {0xE5956000, 0xE5957630, 0xE009019E, 0xE0809BC9, 0xE00C099A, 0xE3CCC8FF, 0xE08C6466,
                                    0xE00C099B, 0xE3CCC8FF, 0xE08C7467, 0xE08EE004, 0xE1B09BAE, 0x0A000007, 0xE3CEE5FE,
                                    0xE0522009, 0xDAFFFFCE, 0xE2599001, 0x00800001, 0x11B300D9, 0xE1F310D1, 0xE0411000,
                                    0xE2955101, 0x3AFFFFEA, 0xE5857630, 0xE4856004, 0xE2588004, 0xCAFFFFE4, BREAKPOINT};
static const uint32_t s_fixed[] = {0xE5956000, 0xE5957630, 0xE0D300D1, 0xE001009A, 0xE3C118FF, 0xE0816466,
                                   0xE001009B, 0xE3C118FF, 0xE0817467, 0xE2955101, 0x3AFFFFF6, 0xE5857630,
                                   0xE4856004, 0xE2588004, 0xCAFFFFF0, BREAKPOINT};
static const struct {
	const char* name;
	const uint32_t* code;
	unsigned words;
	unsigned ble;    // word of the branch at the sample's end, 0: none
	unsigned store2; // word of the store to the second buffer, 0: none; the load is word 1
} s_loops[] = {{"mono", s_mono, sizeof(s_mono) / 4, 11, 0},
               {"stereo", s_stereo, sizeof(s_stereo) / 4, 15, 23},
               {"stereo, fixed rate", s_fixed, sizeof(s_fixed) / 4, 0, 11}};

static uint32_t hash_words(uint32_t h, const uint32_t* p, size_t words) {
	for (size_t i = 0; i < words; i++) h = (h ^ p[i]) * 16777619u;
	return h;
}

static void place_loop(unsigned kind, uint32_t code, uint32_t distance, const uint32_t end[2]) {
	uint32_t* loop = host(code);
	memcpy(loop, s_loops[kind].code, s_loops[kind].words * 4);
	if (s_loops[kind].store2) {
		loop[1] = (loop[1] & ~0xFFFu) | distance;
		loop[s_loops[kind].store2] = (loop[s_loops[kind].store2] & ~0xFFFu) | distance;
	}
	// What comes behind it, and at the sample's end: a breakpoint or a branch
	uint32_t at[2] = {code + (s_loops[kind].words - 1) * 4, 0};
	if (s_loops[kind].ble) {
		unsigned ble = s_loops[kind].ble;
		at[1] = code + ble * 4 + 8 + (uint32_t)((int32_t)(loop[ble] << 8) >> 6);
	}
	for (int i = 0; i < 2; i++) {
		if (at[i])
			*host(at[i]) = end[i] == BREAKPOINT ? BREAKPOINT : 0xEA000000 | ((end[i] - at[i] - 8) >> 2 & 0xFFFFFF);
	}
}

// The loop as a part of other code: called again and again, so that everything
// around it is translated, with events at random times.
static bool test_called(uint32_t test, unsigned kind, uint32_t code, uint32_t distance, const uint32_t* start) {
	enum { CALLER = 0x03006000, DATA = 0x03006100, CALLS = 30 };
	static const uint32_t caller[] = {
		0xE59DC000, // ldr r12, [sp]
		0xE25CC001, // subs r12, r12, #1
		0xE58DC000, // str r12, [sp]
		0x0A000002, // beq to the breakpoint
		0xE28DC004, // add r12, sp, #4
		0xE89C4D3F, // ldmia r12, {r0-r5, r8, r10, r11, lr}
		0,          // b to the loop
		BREAKPOINT,
	};
	static const uint8_t regs[] = {0, 1, 2, 3, 4, 5, 8, 10, 11, 14};
	uint32_t result[2][3];
	for (int native = 0; native < 2; native++) {
		g_arm_mixer_native = native;
		s_translated = native;
		for (unsigned i = 0; i < IWRAM_WORDS; i++) gba->memory.iwram[i] = i * 0x01030507;
		for (unsigned i = 0; i < GBA_SIZE_EWRAM / 4; i++) gba->memory.wram[i] = i * 0x91030507;
		place_loop(kind, code, distance, (const uint32_t[]){CALLER, CALLER});
		memcpy(host(CALLER), caller, sizeof(caller));
		*host(CALLER + 24) = 0xEA000000 | ((code - (CALLER + 24) - 8) >> 2 & 0xFFFFFF);
		*host(DATA) = CALLS;
		for (unsigned i = 0; i < sizeof(regs); i++) *host(DATA + 4 + i * 4) = start[regs[i]];
		ARMBlockCacheFlush();
		memcpy(cpu->gprs, start, 15 * 4);
		cpu->gprs[ARM_SP] = DATA;
		start_cpu(CALLER);
		cpu->nextEvent = s_run.due = 100;
		s_run.random = test * 2 + 1;
		s_run.longest = test & 8 ? 3000 : 600;
		s_run.interval = 0;
		s_run.time_left = 0x7FFFFFF;
		s_run.program = 0x03000000;
		s_run.bytes = 0x9000;
		run();
		uint32_t* r = result[native];
		r[0] = hash_words(hash_words(1, (uint32_t*)cpu->gprs, 16), gba->memory.iwram, IWRAM_WORDS);
		r[0] = hash_words(r[0], gba->memory.wram, GBA_SIZE_EWRAM / 4);
		r[1] = (uint32_t)(0x7FFFFFF - s_run.time_left + cpu->cycles);
		r[2] = s_events;
		if (!native) memcpy(s_ref, s_log, sizeof(s_ref));
	}
	s_run.longest = 0;
	unsigned same = 0;
	while (same < result[0][2] && same < result[1][2] && !memcmp(s_log[same], s_ref[same], 18 * 4)) same++;
	if (same == result[0][2] && !memcmp(result[0], result[1], sizeof(result[0]))) return true;
	printf("mixer %lu, called from translated code: event %u of %lu (interpreter: %lu)\n", (unsigned long)test, same,
	       (unsigned long)result[1][2], (unsigned long)result[0][2]);
	if (same < result[0][2] && same < result[1][2]) print_differences(s_ref[same], s_log[same], 18);
	return false;
}

// Natively only if the sample's end leads to IWRAM too
static int test_mixer_exits(void) {
	int failures = 0;
	g_arm_mixer_native = true;
	for (unsigned kind = 0; kind < 2; kind++) {
		static const uint32_t targets[] = {0x03000000, 0x03007FFC, 0x03008000, 0x02FFFFFC, 0x02000000, 0x04000000};
		for (unsigned i = 0; i < sizeof(targets) / 4; i++) {
			uint32_t code = 0x03002000, at = code + s_loops[kind].ble * 4;
			memcpy(host(code), s_loops[kind].code, s_loops[kind].words * 4);
			*host(at) = 0xDA000000 | ((targets[i] - at - 8) >> 2 & 0xFFFFFF);
			bool found = ARMMixerFind(gba->memory.iwram, code - 0x03000000) != ARM_MIXER_NONE;
			if (found == i < 2) continue;
			failures++;
			printf("mixer: %s, sample's end at %08lx: %s\n", s_loops[kind].name, (unsigned long)targets[i],
			       found ? "native" : "not native");
		}
	}
	return failures;
}

static int test_mixer(uint32_t first, uint32_t count) {
	int failures = test_mixer_exits();
	unsigned long events = 0;
	GBAAdjustWaitstates(gba, 0x4317);
	for (uint32_t test = first; test < first + count && failures < MAX_FAILURES; test++) {
		seed(test, 7);
		unsigned kind = test % 3;
		uint32_t code = 0x03002000 + (one_in(9) ? 0 : below(8) * 4);
		uint32_t distance = one_in(3) ? 4 * below(1000) : 0x630; // between the two buffers
		uint32_t start[15];
		for (int i = 0; i < 15; i++) start[i] = any32();
		start[0] = (uint32_t)(int8_t)any32();
		start[1] = (uint32_t)(int8_t)any32();
		start[2] = one_in(3) ? below(300) : 100000; // samples left
		// The last one goes on into a region with more wait states
		static const uint32_t samples[7] = {0x08012345, 0x08012345, 0x08012345, 0x0801FF80,
		                                    0x02012345, 0x03004001, 0x0BFFFFF0};
		start[3] = samples[below(7)] + below(5);
		start[4] = one_in(5) ? below(0x400000) : below(0x1800000); // pitch
		start[5] = !one_in(20) ? 0x03003000 : one_in(2) ? 0x03007F00 : 0x02003000;
		start[8] = 4 * (1 + below(60));
		start[10] = below(256) | below(256) << 16; // volumes
		start[11] = below(256) | below(256) << 16;
		start[14] = below(0x800000);
		int32_t interval = one_in(2) ? 20 + (int32_t)below(500) : 0x7FFFFF;

		uint32_t result[2][20];
		for (int native = 0; native < 2; native++) {
			g_arm_mixer_native = s_translated = native;
			for (unsigned i = 0; i < IWRAM_WORDS; i++) gba->memory.iwram[i] = i * 0x01030507;
			for (unsigned i = 0; i < GBA_SIZE_EWRAM / 4; i++) gba->memory.wram[i] = i * 0x91030507;
			place_loop(kind, code, distance, (const uint32_t[]){BREAKPOINT, BREAKPOINT});
			ARMBlockCacheFlush();
			memcpy(cpu->gprs, start, sizeof(start));
			start_cpu(code);
			cpu->nextEvent = s_run.due = interval;
			s_run.interval = interval;
			s_run.time_left = 0x7FFFFFF;
			s_run.program = 0x03001F00;
			s_run.bytes = 400;
			run();
			uint32_t* r = result[native];
			memcpy(r, cpu->gprs, 16 * 4);
			r[16] = cpu->cpsr.packed;
			r[17] = (uint32_t)(0x7FFFFFF - s_run.time_left + cpu->cycles);
			r[18] = hash_words(hash_words(1, gba->memory.iwram, IWRAM_WORDS), gba->memory.wram, GBA_SIZE_EWRAM / 4);
			r[19] = s_events;
			for (unsigned i = 0; i < s_events; i++) r[19] = hash_words(r[19], s_log[i], 18);
		}
		events += s_events;
		if (!memcmp(result[0], result[1], sizeof(result[0]))) {
			failures += !test_called(test, kind, code, distance, start);
			events += s_events;
			continue;
		}
		failures++;
		printf("mixer %lu: %s, sample at %08lx, buffer at %08lx, events every %ld\n", (unsigned long)test,
		       s_loops[kind].name, (unsigned long)start[3], (unsigned long)start[5], (long)interval);
		print_differences(result[0], result[1], 20);
	}
	printf("mixer %lu to %lu: %d wrong, %lu events compared\n", (unsigned long)first,
	       (unsigned long)(first + count - 1), failures, events);
	return failures;
}

static void no_log(struct mLogger* logger, int category, enum mLogLevel level, const char* format, va_list args) {}

// ---- code in the GPIO port ----

// The port's three registers are readable in the ROM, and small numbers are Thumb
// instructions: this loop runs through them and changes the first one each time.
// Against single steps, as the interpreter with blocks could be wrong as well.
static int test_gpio(uint32_t first, uint32_t count) {
	static const uint16_t loop[] = {
		0x3001, // 080000be: add r0, #1
		0x3103, // add r1, #3
		0x3205, // add r2, #5
		0,      // 080000c4, data: mov r0-r3, r0 or r1
		0,      // direction: mov r7, r1
		0,      // control: mov r1, r0
		0x1880, // add r0, r0, r2
		0x4059, // eor r1, r3
		0x1864, // add r4, r4, r1
		0x260B, // mov r6, #11
		0x4026, // and r6, r4
		0x802E, // strh r6, [r5]
		0xE7F2, // b 080000be
	};
	enum { LOOP = 0x080000BE };
	int failures = 0;
	unsigned long events = 0;
	uint16_t before[sizeof(loop) / 2];
	uint16_t* at = (uint16_t*)rom + (LOOP & 0xFFFFFF) / 2;
	struct GBACartridgeHardware* hw = &gba->memory.hw;
	uint32_t devices = hw->devices;
	memcpy(before, at, sizeof(before));
	for (uint32_t test = first; test < first + count && failures < MAX_FAILURES; test++) {
		seed(test, 9);
		uint32_t start[8];
		for (int i = 0; i < 8; i++) start[i] = any32();
		start[5] = 0x080000C4;
		unsigned ref_events = 0;
		for (int translated = 0; translated < 2; translated++) {
			s_translated = translated;
			GBAAdjustWaitstates(gba, 0x4317);
			memcpy(at, loop, sizeof(loop));
			GBAHardwareClear(hw);
			hw->devices = HW_LIGHT_SENSOR;
			GBAHardwareGPIOWrite(hw, GPIO_REG_DIRECTION, 15);
			GBAHardwareGPIOWrite(hw, GPIO_REG_CONTROL, 1);
			ARMBlockCacheFlush();
			memset(cpu->gprs, 0, sizeof(cpu->gprs));
			memcpy(cpu->gprs, start, sizeof(start));
			start_cpu(LOOP);
			cpu->cpsr.t = 1;
			cpu->executionMode = MODE_THUMB;
			cpu->gprs[ARM_PC] = LOOP;
			ThumbWritePC(cpu);
			cpu->cycles = 0;
			cpu->nextEvent = s_run.due = 37;
			s_run.random = test * 2 + 1;
			s_run.interval = 0;
			s_run.time_left = 40000;
			s_run.program = LOOP;
			s_run.bytes = sizeof(loop) + 4;
			run();
			if (!translated) {
				ref_events = s_events;
				memcpy(s_ref, s_log, sizeof(s_ref));
			}
		}
		events += s_events;
		unsigned same = 0;
		while (same < s_events && same < ref_events && !memcmp(s_log[same], s_ref[same], 18 * 4)) same++;
		if (same == s_events && same == ref_events && same > 50) continue;
		failures++;
		printf("gpio %lu: event %u of %u (interpreter: %u)\n", (unsigned long)test, same, s_events, ref_events);
		if (same < s_events && same < ref_events) print_differences(s_ref[same], s_log[same], 18);
	}
	memcpy(at, before, sizeof(before));
	hw->devices = devices;
	printf("gpio %lu to %lu: %d wrong, %lu events compared\n", (unsigned long)first, (unsigned long)(first + count - 1),
	       failures, events);
	return failures;
}

int main(int argc, char** argv) {
	if (argc < 3) {
		puts("arguments: cpu first count | jumps first count | mixer first count | gpio first count");
		return 2;
	}
	static struct mLogger logger = {.log = no_log};
	mLogSetDefaultLogger(&logger);
	setvbuf(stdout, NULL, _IOLBF, 1024);
	struct mCore* core = GBACoreCreate();
	mCoreConfigSetDefaultValue(&core->config, "idleOptimization", "detect");
	core->init(core);
	static uint16_t picture[GBA_VIDEO_HORIZONTAL_PIXELS * GBA_VIDEO_VERTICAL_PIXELS];
	core->setVideoBuffer(core, picture, GBA_VIDEO_HORIZONTAL_PIXELS);
	rom = memalign(64, ROM_BYTES);
	for (unsigned i = 0; i < ROM_BYTES / 4; i++) rom[i] = i * 2654435761u;
	rom[0] = 0xEA00002E;           // what makes it a cartridge: the first branch
	((uint8_t*)rom)[0xB2] = 0x96;  // and this
	if (!core->loadROM(core, VFileFromMemory(rom, ROM_BYTES))) {
		puts("the core rejects the test's ROM");
		return 2;
	}
	core->reset(core);
	cpu = core->cpu;
	gba = core->board;
	rom = gba->memory.rom;
	uint32_t* bios = memalign(64, GBA_SIZE_BIOS); // one that can be written
	memcpy(bios, gba->memory.bios, GBA_SIZE_BIOS);
	gba->memory.bios = bios;
	if (gba->memory.activeRegion == GBA_REGION_BIOS) cpu->memory.activeRegion = bios; // it still runs there
	cpu->irqh.processEvents = on_event;
	cpu->irqh.bkpt32 = on_breakpoint;
	cpu->irqh.swi16 = on_swi;
	cpu->irqh.swi32 = on_swi;
	s_jumps = !strcmp(argv[0], "jumps");
	int (*test)(uint32_t, uint32_t) = test_cpu;
	if (!strcmp(argv[0], "mixer")) test = test_mixer;
	if (!strcmp(argv[0], "gpio")) test = test_gpio;
	return test((uint32_t)atoi(argv[1]), (uint32_t)atoi(argv[2])) ? 1 : 0;
}
