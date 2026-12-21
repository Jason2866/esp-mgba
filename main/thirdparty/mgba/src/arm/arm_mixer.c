/* Copyright (c) 2026
 * Finds the MP2K mixer's sample loop in IWRAM and runs arm_mixer_native.S in
 * its place. From Adafruit Retro Metro, where it is checked against the
 * interpreter; adapted to run from the interpreter instead of a block cache.
 */
#include "arm_mixer.h"

#ifdef MGBA_NATIVE_MIXER

#include <esp_attr.h>
#include <mgba/internal/arm/isa-inlines.h>
#include <mgba/internal/gba/gba.h>
#include <mgba/internal/gba/memory.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#ifdef MGBA_ROM_CACHE
#include "rom_cache.h"
#endif

struct ARMMixerCtx {
	struct ARMCore* cpu;
	uint32_t winLo;  // guest addresses whose bytes can be read directly
	uint32_t winLen;
	uint32_t winAdj; // host address - guest address in there
	uint32_t cost8;  // guest cycles of a byte load
	uint8_t* iwram;
	uint32_t* pages; // block cache: IWRAM pages that hold code
	uint32_t cost;   // guest cycles of the last load32 / store32
	uint32_t (*load8)(struct ARMMixerCtx*, uint32_t);
	uint32_t (*load32)(struct ARMMixerCtx*, uint32_t);
	void (*store32)(struct ARMMixerCtx*, uint32_t, uint32_t);
};

_Static_assert(offsetof(struct ARMMixerCtx, winLo) == CTX_WINLO, "ctx layout");
_Static_assert(offsetof(struct ARMMixerCtx, cost8) == CTX_COST8, "ctx layout");
_Static_assert(offsetof(struct ARMMixerCtx, pages) == CTX_PAGES, "ctx layout");
_Static_assert(offsetof(struct ARMMixerCtx, store32) == CTX_STORE32, "ctx layout");
_Static_assert(offsetof(struct ARMCore, cycles) == CPU_CYCLES, "cpu layout");
_Static_assert(offsetof(struct ARMCore, nextEvent) == CPU_NEXT_EVENT, "cpu layout");

extern uint32_t ARMMixerNative(struct ARMMixerCtx* ctx, uint32_t enterAt38);

bool g_arm_mixer_native = true;
uint8_t g_arm_mixer_hint;

// The assembly skips its fast IWRAM store where a block cache marked a page
// as holding code (one bit per 64 bytes). Without a block cache no page is.
static uint32_t s_no_code_pages[GBA_SIZE_IWRAM / 64 / 32];

static const uint32_t s_loop[ARM_MIXER_BYTES / 4] = {
	0xE5956000, // 34: ldr r6, [r5]
	0xE009019E, // 38: mul r9, lr, r1
	0xE0809BC9, // add r9, r0, r9, asr #23
	0xE00C099A, // mul r12, r10, r9
	0xE3CCC8FF, // bic r12, r12, #0xFF0000
	0xE08C6466, // add r6, r12, r6, ror #8
	0xE08EE004, // add lr, lr, r4
	0xE1B09BAE, // movs r9, lr, lsr #23
	0x0A000007, // beq 78
	0xE3CEE5FE, // bic lr, lr, #0x3F800000
	0xE0522009, // subs r2, r2, r9
	0xDAFFFFD4, // ble eb8
	0xE2599001, // subs r9, r9, #1
	0x00800001, // addeq r0, r0, r1
	0x11B300D9, // ldrsbne r0, [r3, r9]!
	0xE1F310D1, // ldrsb r1, [r3, #1]!
	0xE0411000, // sub r1, r1, r0
	0xE2955101, // 78: adds r5, r5, #0x40000000
	0x3AFFFFED, // bcc 38
	0xE4856004, // str r6, [r5], #4
	0xE2588004, // subs r8, r8, #4
	0xCAFFFFE9, // bgt 34
};

#define AFTER_LOOP 0x58 // from the start of the loop
#define SAMPLE_END (-0x7C)

unsigned ARMMixerFind(const uint32_t* iwram, uint32_t offset) {
	if (!g_arm_mixer_native) {
		return ARM_MIXER_NONE;
	}
	unsigned at;
	uint32_t word = iwram[offset >> 2];
	if (word == s_loop[0]) {
		at = ARM_MIXER_AT_34;
	} else if (word == s_loop[1] && offset >= 4) {
		at = ARM_MIXER_AT_38;
		offset -= 4;
	} else {
		return ARM_MIXER_NONE;
	}
	if (offset + ARM_MIXER_BYTES > GBA_SIZE_IWRAM || memcmp(&iwram[offset >> 2], s_loop, ARM_MIXER_BYTES)) {
		return ARM_MIXER_NONE;
	}
	static uint32_t s_reported;
	if (s_reported != offset) {
		s_reported = offset;
		printf("gba: native sound mixer for the loop at %08lx\n", (unsigned long)(0x03000000u + offset));
	}
	return at;
}

// The memory around a guest address, if it is plain bytes. The ROM cache may
// reuse a page at its next miss; nothing in the loop can cause one without
// coming through mix_load8() or mix_load32(), which renew or drop the window.
static IRAM_ATTR void mix_open_window(struct ARMMixerCtx* c, uint32_t addr) {
	struct GBAMemory* memory = &((struct GBA*)c->cpu->master)->memory;
	const uint8_t* host;
	uint32_t size;
	uint32_t region = addr >> 24;
	c->winLen = 0;
	if (region == GBA_REGION_EWRAM) {
		host = (const uint8_t*)memory->wram;
		size = GBA_SIZE_EWRAM;
	} else if (region == GBA_REGION_IWRAM) {
		host = (const uint8_t*)memory->iwram;
		size = GBA_SIZE_IWRAM;
	} else if (region >= GBA_REGION_ROM0 && region <= GBA_REGION_ROM2_EX &&
	           (addr & (GBA_SIZE_ROM0 - 1)) < memory->romSize) {
		uint32_t offset = addr & (GBA_SIZE_ROM0 - 1);
		size = 0x10000;
#ifdef MGBA_ROM_CACHE
		if (rom_cache_active()) {
			host = rom_cache_page_for_addr(offset);
		} else
#endif
		{
			if ((offset | (size - 1)) >= memory->romSize) {
				return;
			}
			host = (const uint8_t*)memory->rom + (offset & ~(size - 1));
		}
	} else {
		return;
	}
	c->winLo = addr & ~(size - 1);
	c->winAdj = (uint32_t)(uintptr_t)host - c->winLo;
	c->winLen = size;
}

static IRAM_ATTR uint32_t mix_load8(struct ARMMixerCtx* c, uint32_t addr) {
	int cost = 1;
	uint32_t value = c->cpu->memory.load8(c->cpu, addr, &cost);
	c->cost8 = (uint32_t)cost;
	mix_open_window(c, addr);
	return (uint32_t)(int32_t)(int8_t)value;
}

static IRAM_ATTR uint32_t mix_load32(struct ARMMixerCtx* c, uint32_t addr) {
	int cost = 1;
	uint32_t value = c->cpu->memory.load32(c->cpu, addr, &cost);
	c->cost = (uint32_t)cost;
	c->winLen = 0;
	return value;
}

static IRAM_ATTR void mix_store32(struct ARMMixerCtx* c, uint32_t addr, uint32_t value) {
	int cost = 1;
	c->cpu->memory.store32(c->cpu, addr, (int32_t)value, &cost);
	c->cost = (uint32_t)cost;
	c->winLen = 0; // the store may have changed the wait states
}

static inline void mix_flags_sub(struct ARMCore* cpu, int32_t m, int32_t n) {
	int32_t d = (int32_t)((uint32_t)m - (uint32_t)n);
	cpu->cpsr.flags = 0;
	cpu->cpsr.n = ARM_SIGN(d);
	cpu->cpsr.z = !d;
	cpu->cpsr.c = ARM_BORROW_FROM(m, n, d);
	cpu->cpsr.v = ARM_V_SUBTRACTION(m, n, d);
}

static inline void mix_flags_add(struct ARMCore* cpu, int32_t m, int32_t n) {
	int32_t d = (int32_t)((uint32_t)m + (uint32_t)n);
	cpu->cpsr.flags = 0;
	cpu->cpsr.n = ARM_SIGN(d);
	cpu->cpsr.z = !d;
	cpu->cpsr.c = ARM_CARRY_FROM(m, n, d);
	cpu->cpsr.v = ARM_V_ADDITION(m, n, d);
}

IRAM_ATTR void ARMMixerRun(struct ARMCore* cpu, unsigned at) {
	struct GBA* gba = (struct GBA*)cpu->master;
	struct ARMMixerCtx c = {
		.cpu = cpu,
		.iwram = (uint8_t*)gba->memory.iwram,
		.pages = s_no_code_pages,
		.load8 = mix_load8,
		.load32 = mix_load32,
		.store32 = mix_store32,
	};
	uint32_t loop = (uint32_t)cpu->gprs[ARM_PC] - WORD_SIZE_ARM;
	if (at == ARM_MIXER_AT_38) {
		loop -= WORD_SIZE_ARM;
	}

	// The loop does not read flags it has not set itself, so they are only
	// made here, from the instruction that set them last.
	uint32_t pc;
	switch (ARMMixerNative(&c, at == ARM_MIXER_AT_38)) {
		case MIXER_EXIT_38:
			mix_flags_add(cpu, (int32_t)((uint32_t)cpu->gprs[5] - 0x40000000u), 0x40000000);
			pc = loop + WORD_SIZE_ARM;
			break;
		case MIXER_EXIT_EB8:
			mix_flags_sub(cpu, (int32_t)((uint32_t)cpu->gprs[2] + (uint32_t)cpu->gprs[9]), cpu->gprs[9]);
			pc = loop + SAMPLE_END;
			break;
		case MIXER_EXIT_34:
			mix_flags_sub(cpu, (int32_t)((uint32_t)cpu->gprs[8] + 4u), 4);
			pc = loop;
			break;
		default:
			mix_flags_sub(cpu, (int32_t)((uint32_t)cpu->gprs[8] + 4u), 4);
			pc = loop + AFTER_LOOP;
			break;
	}
	// Same region and mode as before, so the fetch mapping still holds. The
	// interpreter expects the next two words prefetched, PC one word ahead.
	cpu->gprs[ARM_PC] = (int32_t)(pc + WORD_SIZE_ARM);
	LOAD_32(cpu->prefetch[0], pc & cpu->memory.activeMask, cpu->memory.activeRegion);
	LOAD_32(cpu->prefetch[1], (pc + WORD_SIZE_ARM) & cpu->memory.activeMask, cpu->memory.activeRegion);
}

IRAM_ATTR void ARMMixerTryRun(struct ARMCore* cpu) {
	if (cpu->executionMode != MODE_ARM || cpu->cycles >= cpu->nextEvent) {
		return;
	}
	uint32_t addr = (uint32_t)cpu->gprs[ARM_PC] - WORD_SIZE_ARM;
	if ((addr >> 24) != GBA_REGION_IWRAM) {
		return;
	}
	struct GBA* gba = (struct GBA*)cpu->master;
	unsigned at = ARMMixerFind(gba->memory.iwram, addr & (GBA_SIZE_IWRAM - 1));
	if (at != ARM_MIXER_NONE) {
		ARMMixerRun(cpu, at);
	}
}

#endif
