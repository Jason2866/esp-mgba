/* Copyright (c) 2026
 * Enters the native loops from the interpreter, see arm_native.h.
 */
#include "arm_native.h"

#ifdef MGBA_NATIVE_LOOPS

#include <mgba/internal/arm/arm.h>
#include <mgba/internal/arm/isa-inlines.h>
#include <mgba/internal/gba/gba.h>
#include <mgba/internal/gba/memory.h>

#ifdef MGBA_STANDALONE
#include <esp_attr.h>
#define NATIVE_HOT IRAM_ATTR
#else
#define NATIVE_HOT
#endif

uint8_t g_arm_native_hint;

NATIVE_HOT void ARMNativeTryRun(struct ARMCore* cpu) {
	if (cpu->executionMode != MODE_ARM || cpu->cycles >= cpu->nextEvent) {
		return;
	}
	struct GBA* gba = (struct GBA*)cpu->master;
	uint32_t addr = (uint32_t)cpu->gprs[ARM_PC] - WORD_SIZE_ARM;
	switch (addr >> 24) {
#ifdef MGBA_NATIVE_BIOS
		case GBA_REGION_BIOS: {
			unsigned loop = ARMBiosFind(gba->memory.bios, addr);
			if (loop == ARM_BIOS_NONE) {
				return;
			}
			ARMBiosRun(cpu, loop);
			break;
		}
#endif
#ifdef MGBA_NATIVE_MIXER
		case GBA_REGION_IWRAM: {
			unsigned at = ARMMixerFind(gba->memory.iwram, addr & (GBA_SIZE_IWRAM - 1));
			if (at == ARM_MIXER_NONE) {
				return;
			}
			if (!ARMMixerRun(cpu, at)) {
				return; // an event is too close: it has to come at its exact instruction
			}
			break;
		}
#endif
		default: return;
	}
	// Both leave PC one word ahead of the next instruction, as the interpreter
	// does; it also expects that instruction and the one after it prefetched.
	// Neither changes region or mode.
	uint32_t pc = (uint32_t)cpu->gprs[ARM_PC] - WORD_SIZE_ARM;
	LOAD_32(cpu->prefetch[0], pc & cpu->memory.activeMask, cpu->memory.activeRegion);
	LOAD_32(cpu->prefetch[1], (pc + WORD_SIZE_ARM) & cpu->memory.activeMask, cpu->memory.activeRegion);
}

#endif
