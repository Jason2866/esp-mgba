/* Copyright (c) 2026
 * Finds the MP2K mixer's sample loops in IWRAM and runs arm_mixer_native.S or
 * arm_mixer_stereo.S in their place. From Adafruit Retro Metro; also runs
 * from the interpreter (arm_native.c) in builds without the block cache.
 */
#include "arm_mixer.h"
#include "arm_blockcache.h"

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
	uint32_t offset2; // stereo: from one mixing buffer to the other
	uint32_t margin;  // guest cycles one round can take
};

_Static_assert(offsetof(struct ARMMixerCtx, winLo) == CTX_WINLO, "ctx layout");
_Static_assert(offsetof(struct ARMMixerCtx, cost8) == CTX_COST8, "ctx layout");
_Static_assert(offsetof(struct ARMMixerCtx, pages) == CTX_PAGES, "ctx layout");
_Static_assert(offsetof(struct ARMMixerCtx, store32) == CTX_STORE32, "ctx layout");
_Static_assert(offsetof(struct ARMMixerCtx, offset2) == CTX_OFFSET2, "ctx layout");
_Static_assert(offsetof(struct ARMMixerCtx, margin) == CTX_MARGIN, "ctx layout");
_Static_assert(offsetof(struct ARMCore, cycles) == CPU_CYCLES, "cpu layout");
_Static_assert(offsetof(struct ARMCore, nextEvent) == CPU_NEXT_EVENT, "cpu layout");

extern uint32_t ARMMixerNative(struct ARMMixerCtx* ctx, uint32_t enterAt38);
extern uint32_t ARMMixerStereoNative(struct ARMMixerCtx* ctx, uint32_t inner);
extern uint32_t ARMMixerFixedNative(struct ARMMixerCtx* ctx, uint32_t inner);

bool g_arm_mixer_native = true;

// The assembly skips its fast IWRAM store where the block cache marked a page
// as holding code (one bit per 64 bytes). Without the block cache no page is.
#ifndef MGBA_DISABLE_BLOCKCACHE
#define CODE_PAGES (g_arm_bc_wram_pages + 4096 / 32)
#else
static uint32_t s_no_code_pages[GBA_SIZE_IWRAM / 64 / 32];
#define CODE_PAGES s_no_code_pages
#endif

static const uint32_t s_mono[] = {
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
	0xDA000000, // ble (sample ended): anywhere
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

static const uint32_t s_stereo[] = {
	0xE5956000, // start: ldr r6, [r5]
	0xE5957000, // ldr r7, [r5, #offset2]
	0xE009019E, // inner: mul r9, lr, r1
	0xE0809BC9, // add r9, r0, r9, asr #23
	0xE00C099A, // mul r12, r10, r9
	0xE3CCC8FF, // bic r12, r12, #0xFF0000
	0xE08C6466, // add r6, r12, r6, ror #8
	0xE00C099B, // mul r12, r11, r9
	0xE3CCC8FF, // bic r12, r12, #0xFF0000
	0xE08C7467, // add r7, r12, r7, ror #8
	0xE08EE004, // add lr, lr, r4
	0xE1B09BAE, // movs r9, lr, lsr #23
	0x0A000007, // beq (adds r5)
	0xE3CEE5FE, // bic lr, lr, #0x3F800000
	0xE0522009, // subs r2, r2, r9
	0xDA000000, // ble (sample ended): anywhere in IWRAM
	0xE2599001, // subs r9, r9, #1
	0x00800001, // addeq r0, r0, r1
	0x11B300D9, // ldrsbne r0, [r3, r9]!
	0xE1F310D1, // ldrsb r1, [r3, #1]!
	0xE0411000, // sub r1, r1, r0
	0xE2955101, // adds r5, r5, #0x40000000
	0x3AFFFFEA, // bcc inner
	0xE5857000, // str r7, [r5, #offset2]
	0xE4856004, // str r6, [r5], #4
	0xE2588004, // subs r8, r8, #4
	0xCAFFFFE4, // bgt start
};

static const uint32_t s_fixed[] = {
	0xE5956000, // start: ldr r6, [r5]
	0xE5957000, // ldr r7, [r5, #offset2]
	0xE0D300D1, // inner: ldrsb r0, [r3], #1
	0xE001009A, // mul r1, r10, r0
	0xE3C118FF, // bic r1, r1, #0xFF0000
	0xE0816466, // add r6, r1, r6, ror #8
	0xE001009B, // mul r1, r11, r0
	0xE3C118FF, // bic r1, r1, #0xFF0000
	0xE0817467, // add r7, r1, r7, ror #8
	0xE2955101, // adds r5, r5, #0x40000000
	0x3AFFFFF6, // bcc inner
	0xE5857000, // str r7, [r5, #offset2]
	0xE4856004, // str r6, [r5], #4
	0xE2588004, // subs r8, r8, #4
	0xCAFFFFF0, // bgt start
};

#define COUNT(A) (sizeof(A) / sizeof(*(A)))
static const struct {
	const uint32_t* code;
	uint8_t words;
	uint8_t inner;   // word that the inner branch goes to
	uint8_t ble;     // word of the branch at the sample's end, 0: none
	uint8_t store2;  // word of the store with offset2, 0: none (the load is word 1)
	uint8_t cycles;  // most that one round takes, without the wait of its two byte loads
	const char* name;
} s_loops[] = {
	{s_mono, COUNT(s_mono), 1, 11, 0, 40, "mono"},
	{s_stereo, COUNT(s_stereo), 2, 15, 23, 52, "stereo"},
	{s_fixed, COUNT(s_fixed), 2, 0, 11, 40, "stereo, fixed rate"},
};
_Static_assert(sizeof(s_mono) <= ARM_MIXER_BYTES && sizeof(s_stereo) <= ARM_MIXER_BYTES, "length");
_Static_assert(ARM_MIXER_AT_34 == 1 && ARM_MIXER_STEREO == 3 && ARM_MIXER_FIXED == 5, "ids go in pairs");

static IRAM_ATTR bool mix_matches(const uint32_t* guest, unsigned loop) {
	for (unsigned i = 0; i < s_loops[loop].words; ++i) {
		uint32_t mask = 0xFFFFFFFFu;
		if (s_loops[loop].ble && i == s_loops[loop].ble) {
			mask = 0xFF000000u;
		} else if (s_loops[loop].store2 && (i == 1 || i == s_loops[loop].store2)) {
			mask = 0xFFFFF000u;
		}
		if ((guest[i] ^ s_loops[loop].code[i]) & mask) {
			return false;
		}
	}
	unsigned store2 = s_loops[loop].store2;
	return !store2 || !((guest[1] ^ guest[store2]) & 0xFFFu);
}

// Where the loop goes at the sample's end, as an offset in IWRAM like `loop`
static uint32_t mix_ble_target(uint32_t loop, unsigned kind, uint32_t ble) {
	return loop + (s_loops[kind].ble + 2) * WORD_SIZE_ARM + (uint32_t)((int32_t)(ble << 8) >> 6);
}

IRAM_ATTR unsigned ARMMixerEntry(unsigned at) {
	return at & 1 ? 0 : s_loops[(at - 1) / 2].inner * 4u;
}

unsigned ARMMixerCycles(unsigned at) {
	return s_loops[(at - 1) / 2].cycles;
}

IRAM_ATTR unsigned ARMMixerFind(const uint32_t* iwram, uint32_t offset) {
	if (!g_arm_mixer_native) {
		return ARM_MIXER_NONE;
	}
	for (unsigned at = ARM_MIXER_AT_34; at < ARM_MIXER_END; ++at) {
		unsigned loop = (at - 1) / 2;
		uint32_t entry = ARMMixerEntry(at);
		if (iwram[offset >> 2] != s_loops[loop].code[entry / 4] || offset < entry ||
		    offset - entry + s_loops[loop].words * 4u > GBA_SIZE_IWRAM ||
		    !mix_matches(&iwram[(offset - entry) >> 2], loop)) {
			continue;
		}
		// ARMMixerRun() doesn't change the region that code comes from
		if (s_loops[loop].ble &&
		    mix_ble_target(offset - entry, loop, iwram[((offset - entry) >> 2) + s_loops[loop].ble]) >=
		        GBA_SIZE_IWRAM) {
			continue;
		}
		static uint32_t s_reported[COUNT(s_loops)];
		if (s_reported[loop] != offset - entry) {
			s_reported[loop] = offset - entry;
			printf("gba: native sound mixer (%s) for the loop at %08lx\n", s_loops[loop].name,
			       (unsigned long)(0x03000000u + offset - entry));
		}
		return at;
	}
	return ARM_MIXER_NONE;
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

IRAM_ATTR bool ARMMixerRun(struct ARMCore* cpu, unsigned at) {
	struct GBA* gba = (struct GBA*)cpu->master;
	struct ARMMixerCtx c = {
		.cpu = cpu,
		.iwram = (uint8_t*)gba->memory.iwram,
		.pages = CODE_PAGES,
		.load8 = mix_load8,
		.load32 = mix_load32,
		.store32 = mix_store32,
	};
	unsigned kind = (at - 1) / 2;
	// The samples may go on into the next region, where a load can take longer
	unsigned region = (uint32_t)cpu->gprs[3] >> 24;
	uint8_t wait = (uint8_t)gba->memory.waitstatesNonseq16[region & 15];
	uint8_t nextWait = (uint8_t)gba->memory.waitstatesNonseq16[(region + 1) & 15];
	c.margin = s_loops[kind].cycles + 2u * (wait > nextWait ? wait : nextWait);
	if ((uint32_t)cpu->gprs[5] >> 24 != GBA_REGION_IWRAM) {
		c.margin += 4u * (uint8_t)gba->memory.waitstatesNonseq32[(uint32_t)cpu->gprs[5] >> 24 & 15];
	}
	if (cpu->cycles + (int32_t)c.margin >= cpu->nextEvent) {
		return false;
	}
	uint32_t entry = ARMMixerEntry(at);
	uint32_t loop = (uint32_t)cpu->gprs[ARM_PC] - WORD_SIZE_ARM - entry;
	const uint32_t* code = &gba->memory.iwram[(loop & (GBA_SIZE_IWRAM - 1)) >> 2];
	uint32_t ble = code[s_loops[kind].ble];
	uint32_t result;
	if (at <= ARM_MIXER_AT_38) {
		result = ARMMixerNative(&c, entry);
	} else {
		c.offset2 = code[1] & 0xFFFu;
		result = at <= ARM_MIXER_STEREO_INNER ? ARMMixerStereoNative(&c, entry) : ARMMixerFixedNative(&c, entry);
	}

	// The loop does not read flags it has not set itself, so they are only
	// made here, from the instruction that set them last.
	uint32_t pc;
	switch (result) {
		case MIXER_EXIT_38:
			mix_flags_add(cpu, (int32_t)((uint32_t)cpu->gprs[5] - 0x40000000u), 0x40000000);
			pc = loop + s_loops[kind].inner * WORD_SIZE_ARM;
			break;
		case MIXER_EXIT_EB8:
			mix_flags_sub(cpu, (int32_t)((uint32_t)cpu->gprs[2] + (uint32_t)cpu->gprs[9]), cpu->gprs[9]);
			pc = mix_ble_target(loop, kind, ble);
			break;
		case MIXER_EXIT_34:
			mix_flags_sub(cpu, (int32_t)((uint32_t)cpu->gprs[8] + 4u), 4);
			pc = loop;
			break;
		default:
			mix_flags_sub(cpu, (int32_t)((uint32_t)cpu->gprs[8] + 4u), 4);
			pc = loop + s_loops[kind].words * WORD_SIZE_ARM;
			break;
	}
	// Same region and mode as before, so the fetch mapping still holds;
	// ARMNativeTryRun() refills the prefetch.
	cpu->gprs[ARM_PC] = (int32_t)(pc + WORD_SIZE_ARM);
	return true;
}

#endif
