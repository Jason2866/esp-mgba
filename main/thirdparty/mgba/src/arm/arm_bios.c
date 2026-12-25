/* Copyright (c) 2026
 * Native versions of hot loops in the GBA BIOS, see arm_bios.h.
 *
 * Each instruction does what its handler in isa-arm.c does, in the same order:
 * the shifter, the operation, the flags, then the cycles; then it checks for
 * a due event, as ARMRunLoop does after every instruction. Instructions whose
 * condition fails cost ARM_PREFETCH_CYCLES there, as here. A taken branch goes
 * through ARMWritePC like _ARMInstructionB. So whenever an event is due, the
 * machine is in the state the interpreter would have left it in.
 */
#include "arm_bios.h"

#ifdef MGBA_NATIVE_BIOS

#include <mgba/internal/arm/arm.h>
#include <mgba/internal/arm/isa-arm.h>
#include <mgba/internal/arm/isa-inlines.h>
#include <string.h>

#ifdef MGBA_STANDALONE
#include <esp_attr.h>
#define BIOS_HOT IRAM_ATTR
#else
#define BIOS_HOT
#endif

bool g_arm_bios_native = true;

// Div (SWI 6): r0 / r1. r2 starts as the divisor.
#define DIV_SHIFT_AT 0x3C8u
static const uint32_t s_divShift[] = {
	0xE15200A0, // 3c8: cmp r2, r0, lsr #1
	0x91A02082, // 3cc: movls r2, r2, lsl #1
	0x3AFFFFFC, // 3d0: bcc 3c8
};

#define DIV_LOOP_AT 0x3D4u
static const uint32_t s_divLoop[] = {
	0xE1500002, // 3d4: cmp r0, r2
	0xE0A33003, // 3d8: adc r3, r3, r3
	0x20400002, // 3dc: subcs r0, r0, r2
	0xE1320001, // 3e0: teq r2, r1
	0x11A020A2, // 3e4: movne r2, r2, lsr #1
	0x1AFFFFF9, // 3e8: bne 3d4
};

BIOS_HOT unsigned ARMBiosFind(const uint32_t* bios, uint32_t offset) {
	if (!g_arm_bios_native) {
		return ARM_BIOS_NONE;
	}
	if (offset == DIV_SHIFT_AT && !memcmp(&bios[offset >> 2], s_divShift, sizeof(s_divShift))) {
		return ARM_BIOS_DIV_SHIFT;
	}
	if (offset == DIV_LOOP_AT && !memcmp(&bios[offset >> 2], s_divLoop, sizeof(s_divLoop))) {
		return ARM_BIOS_DIV_LOOP;
	}
	return ARM_BIOS_NONE;
}

// CMP: _subtractionS()
static inline void _cmp(struct ARMCore* cpu, int32_t m, int32_t n) {
	int32_t d = (int32_t)((uint32_t)m - (uint32_t)n);
	cpu->cpsr.flags = 0;
	cpu->cpsr.n = ARM_SIGN(d);
	cpu->cpsr.z = !d;
	cpu->cpsr.c = ARM_BORROW_FROM(m, n, d);
	cpu->cpsr.v = ARM_V_SUBTRACTION(m, n, d);
}

// The instruction at AT is done: PC is AT + 8 while it runs.
#define AT(ADDR) cpu->gprs[ARM_PC] = (ADDR) + 2 * WORD_SIZE_ARM
#define DONE(CYCLES)                         \
	do {                                     \
		cpu->cycles += (CYCLES);             \
		if (cpu->cycles >= cpu->nextEvent) { \
			return;                          \
		}                                    \
	} while (0)

static BIOS_HOT void _divShift(struct ARMCore* cpu) {
	for (;;) {
		int32_t s = ARM_PREFETCH_CYCLES;
		AT(0x3C8); // cmp r2, r0, lsr #1
		cpu->shifterOperand = ((uint32_t)cpu->gprs[0]) >> 1;
		cpu->shifterCarryOut = (cpu->gprs[0] >> 0) & 1;
		_cmp(cpu, cpu->gprs[2], cpu->shifterOperand);
		DONE(s);
		AT(0x3CC); // movls r2, r2, lsl #1
		if (!cpu->cpsr.c || cpu->cpsr.z) {
			cpu->shifterOperand = cpu->gprs[2] << 1;
			cpu->shifterCarryOut = (cpu->gprs[2] >> 31) & 1;
			cpu->gprs[2] = cpu->shifterOperand;
		}
		DONE(s);
		AT(0x3D0); // bcc 3c8
		if (cpu->cpsr.c) {
			cpu->cycles += s; // on to 3d4, interpreted until its back branch
			return;
		}
		cpu->gprs[ARM_PC] = 0x3C8;
		DONE(s + ARMWritePC(cpu));
	}
}

static BIOS_HOT void _divLoop(struct ARMCore* cpu) {
	for (;;) {
		int32_t s = ARM_PREFETCH_CYCLES;
		AT(0x3D4); // cmp r0, r2
		cpu->shifterOperand = cpu->gprs[2];
		cpu->shifterCarryOut = cpu->cpsr.c;
		_cmp(cpu, cpu->gprs[0], cpu->shifterOperand);
		DONE(s);
		AT(0x3D8); // adc r3, r3, r3
		cpu->shifterOperand = cpu->gprs[3];
		cpu->shifterCarryOut = cpu->cpsr.c;
		cpu->gprs[3] = cpu->gprs[3] + cpu->shifterOperand + cpu->cpsr.c;
		DONE(s);
		AT(0x3DC); // subcs r0, r0, r2
		if (cpu->cpsr.c) {
			cpu->shifterOperand = cpu->gprs[2];
			cpu->shifterCarryOut = cpu->cpsr.c;
			cpu->gprs[0] = cpu->gprs[0] - cpu->shifterOperand;
		}
		DONE(s);
		AT(0x3E0); // teq r2, r1: _neutralS()
		{
			cpu->shifterOperand = cpu->gprs[1];
			cpu->shifterCarryOut = cpu->cpsr.c;
			int32_t d = cpu->gprs[2] ^ cpu->shifterOperand;
			cpu->cpsr.n = ARM_SIGN(d);
			cpu->cpsr.z = !d;
			cpu->cpsr.c = cpu->shifterCarryOut;
		}
		DONE(s);
		AT(0x3E4); // movne r2, r2, lsr #1
		if (!cpu->cpsr.z) {
			cpu->shifterOperand = ((uint32_t)cpu->gprs[2]) >> 1;
			cpu->shifterCarryOut = (cpu->gprs[2] >> 0) & 1;
			cpu->gprs[2] = cpu->shifterOperand;
		}
		DONE(s);
		AT(0x3E8); // bne 3d4
		if (cpu->cpsr.z) {
			cpu->cycles += s; // on to 3ec
			return;
		}
		cpu->gprs[ARM_PC] = 0x3D4;
		DONE(s + ARMWritePC(cpu));
	}
}

BIOS_HOT void ARMBiosRun(struct ARMCore* cpu, unsigned loop) {
	if (loop == ARM_BIOS_DIV_SHIFT) {
		_divShift(cpu);
	} else {
		_divLoop(cpu);
	}
}

#endif
