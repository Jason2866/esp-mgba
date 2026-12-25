/* Copyright (c) 2026
 * The sample loop of the MP2K sound mixer ("SoundMainRAM"), which most GBA
 * games copy to IWRAM, translated to RISC-V by hand: one guest instruction
 * after the other, guest registers in host registers, guest cycles counted
 * exactly. On every backward branch it leaves if an event could come due in the
 * next round. Memory goes through inline
 * fast paths with a check, and through the core otherwise. arm_mixer.c calls
 * it; labels and comments use the addresses it has in Spyro (03000f34...).
 *
 * uint32_t ARMMixerNative(struct ARMMixerCtx* ctx, uint32_t enter_at_38);
 * returns MIXER_EXIT_*
 */
#ifdef __riscv
#include "arm_mixer.h"

// guest registers: all callee-saved, so calls into C keep them
#define R0  s0
#define R1  s1
#define R2  s2
#define R3  s3
#define R4  s4
#define R5  s5
#define R6  s6
#define R8  s7
#define R9  s8
#define R10 s9
#define R12 s10
#define LR  s11
// host state
#define CTX    a0
#define CPU    a1
#define CYC    a2
#define NEXT   a3
#define WINADJ a4  // host address = guest address + WINADJ, inside the window
#define WINLO  a5
#define WINLEN a6
#define IWRAM  a7
#define COST8  t3  // guest cycles of a byte load from the window
#define MASK12 t4  // ~0x00FF0000
#define PAGES  t5  // block cache: IWRAM pages that hold code
#define MASKLR t6  // ~0x3F800000
// t0-t2: scratch, t2 is also the link register of the slow paths

#define FRAME 112

  .section .iram1.arm_mixer, "ax"
  .balign 4
  .globl ARMMixerNative
  .type ARMMixerNative, @function

// 1 + the multiplier's 1..4 cycles, which depend on the operand
.macro MUL_CYCLES rs
  srai t0, \rs, 31
  xor t0, t0, \rs
  addi CYC, CYC, 2
  sltiu t1, t0, 256
  bnez t1, 9f
  addi CYC, CYC, 1
  srli t1, t0, 16
  beqz t1, 9f
  addi CYC, CYC, 1
  srli t1, t0, 24
  beqz t1, 9f
  addi CYC, CYC, 1
9:
.endm

// ldrsb rd, [R3]
.macro LDRSB rd
  sub t0, R3, WINLO
  bgeu t0, WINLEN, 8f
  add t0, R3, WINADJ
  lb \rd, 0(t0)
  j 9f
8:
  jal t2, slow_load8
  mv \rd, t0
9:
  add CYC, CYC, COST8
.endm

// branches to \slow unless R5 is a word address in IWRAM; t0 = its offset
.macro IWRAM_OFFSET slow
  srli t0, R5, 24
  addi t0, t0, -3
  andi t1, R5, 3
  or t0, t0, t1
  bnez t0, \slow
  slli t0, R5, 17
  srli t0, t0, 17
.endm

ARMMixerNative:
  addi sp, sp, -FRAME
  sw ra, 0(sp)
  sw s0, 4(sp)
  sw s1, 8(sp)
  sw s2, 12(sp)
  sw s3, 16(sp)
  sw s4, 20(sp)
  sw s5, 24(sp)
  sw s6, 28(sp)
  sw s7, 32(sp)
  sw s8, 36(sp)
  sw s9, 40(sp)
  sw s10, 44(sp)
  sw s11, 48(sp)
  mv t2, a1
  lw CPU, CTX_CPU(CTX)
  lw R0, 0(CPU)
  lw R1, 4(CPU)
  lw R2, 8(CPU)
  lw R3, 12(CPU)
  lw R4, 16(CPU)
  lw R5, 20(CPU)
  lw R6, 24(CPU)
  lw R8, 32(CPU)
  lw R9, 36(CPU)
  lw R10, 40(CPU)
  lw R12, 48(CPU)
  lw LR, 56(CPU)
  lw CYC, CPU_CYCLES(CPU)
  lw NEXT, CPU_NEXT_EVENT(CPU)
  lw t1, CTX_MARGIN(CTX)
  sub NEXT, NEXT, t1
  lw WINLO, CTX_WINLO(CTX)
  lw WINLEN, CTX_WINLEN(CTX)
  lw WINADJ, CTX_WINADJ(CTX)
  lw COST8, CTX_COST8(CTX)
  lw IWRAM, CTX_IWRAM(CTX)
  lw PAGES, CTX_PAGES(CTX)
  li MASK12, 0xFF00FFFF
  li MASKLR, 0xC07FFFFF
  bnez t2, g38

g34:                        // ldr r6, [r5]
  IWRAM_OFFSET g34_slow
  add t0, t0, IWRAM
  lw R6, 0(t0)
  addi CYC, CYC, 3
g38:                        // mul r9, lr, r1
  MUL_CYCLES R1
  mul R9, LR, R1
  srai t0, R9, 23           // add r9, r0, r9, asr #23
  add R9, R0, t0
  addi CYC, CYC, 1
  MUL_CYCLES R9             // mul r12, r10, r9
  mul R12, R10, R9
  and R12, R12, MASK12      // bic r12, r12, #0xFF0000
  srli t0, R6, 8            // add r6, r12, r6, ror #8
  slli t1, R6, 24
  or t0, t0, t1
  add R6, R12, t0
  add LR, LR, R4            // add lr, lr, r4
  srli R9, LR, 23           // movs r9, lr, lsr #23
  addi CYC, CYC, 5          // these four and the branch, not taken
  beqz R9, g54_taken        // beq 78
  and LR, LR, MASKLR        // bic lr, lr, #0x3F800000
  mv t0, R2                 // subs r2, r2, r9
  sub R2, R2, R9
  addi CYC, CYC, 3
  ble t0, R9, exit_eb8      // ble eb8
  addi R9, R9, -1           // subs r9, r9, #1
  addi CYC, CYC, 2
  bnez R9, 1f
  add R0, R0, R1            // addeq r0, r0, r1
  addi CYC, CYC, 1          // ldrsbne, not executed
  j 2f
1:
  add R3, R3, R9            // ldrsbne r0, [r3, r9]!
  LDRSB R0
2:
  addi R3, R3, 1            // ldrsb r1, [r3, #1]!
  LDRSB R1
  sub R1, R1, R0            // sub r1, r1, r0
  addi CYC, CYC, 1
g78:                        // adds r5, r5, #0x40000000
  mv t0, R5
  lui t1, 0x40000
  add R5, R5, t1
  addi CYC, CYC, 2
  bltu R5, t0, g80          // bcc 38
  addi CYC, CYC, 2
  blt CYC, NEXT, g38
  li t0, MIXER_EXIT_38
  j leave
g80:                        // str r6, [r5], #4
  IWRAM_OFFSET g80_slow
  srli t1, t0, 6
  srli t2, t1, 5
  slli t2, t2, 2
  add t2, t2, PAGES
  lw t2, 0(t2)
  srl t2, t2, t1
  andi t2, t2, 1
  bnez t2, g80_slow
  add t0, t0, IWRAM
  sw R6, 0(t0)
  addi CYC, CYC, 2
g80_done:
  addi R5, R5, 4
  mv t0, R8                 // subs r8, r8, #4
  addi R8, R8, -4
  li t1, 4
  addi CYC, CYC, 2
  ble t0, t1, exit_8c       // bgt 34
  addi CYC, CYC, 2
  blt CYC, NEXT, g34
  li t0, MIXER_EXIT_34
  j leave

g54_taken:
  addi CYC, CYC, 2
  j g78
exit_eb8:
  addi CYC, CYC, 2
  li t0, MIXER_EXIT_EB8
  j leave
exit_8c:
  li t0, MIXER_EXIT_8C

leave:
  sw R0, 0(CPU)
  sw R1, 4(CPU)
  sw R2, 8(CPU)
  sw R3, 12(CPU)
  sw R4, 16(CPU)
  sw R5, 20(CPU)
  sw R6, 24(CPU)
  sw R8, 32(CPU)
  sw R9, 36(CPU)
  sw R10, 40(CPU)
  sw R12, 48(CPU)
  sw LR, 56(CPU)
  sw CYC, CPU_CYCLES(CPU)
  mv a0, t0
  lw ra, 0(sp)
  lw s0, 4(sp)
  lw s1, 8(sp)
  lw s2, 12(sp)
  lw s3, 16(sp)
  lw s4, 20(sp)
  lw s5, 24(sp)
  lw s6, 28(sp)
  lw s7, 32(sp)
  lw s8, 36(sp)
  lw s9, 40(sp)
  lw s10, 44(sp)
  lw s11, 48(sp)
  addi sp, sp, FRAME
  ret

// ---- calls into the core ----

// The core sees the guest time of the access (a timer started by it counts
// from there), and may move the next event: an earlier one, or "now" after a
// store that rewrote code (the block cache), which leaves at the back edge.
.macro SAVE_HOST
  sw CYC, CPU_CYCLES(CPU)
  sw t2, 52(sp)
  sw a0, 56(sp)
  sw a1, 60(sp)
  sw a7, 72(sp)
  sw t4, 76(sp)
  sw t5, 80(sp)
  sw t6, 84(sp)
.endm
.macro RESTORE_HOST         // and takes up a window that has moved
  mv t0, a0
  lw t2, 52(sp)
  lw a0, 56(sp)
  lw a1, 60(sp)
  lw CYC, CPU_CYCLES(CPU)
  lw NEXT, CPU_NEXT_EVENT(CPU)
  lw t1, CTX_MARGIN(CTX)
  sub NEXT, NEXT, t1
  lw a7, 72(sp)
  lw t4, 76(sp)
  lw t5, 80(sp)
  lw t6, 84(sp)
  lw WINLO, CTX_WINLO(CTX)
  lw WINLEN, CTX_WINLEN(CTX)
  lw WINADJ, CTX_WINADJ(CTX)
  lw COST8, CTX_COST8(CTX)
.endm

slow_load8:                 // t0 = the sign-extended byte at R3
  SAVE_HOST
  lw t1, CTX_LOAD8(CTX)
  mv a1, R3
  jalr t1
  RESTORE_HOST
  jr t2
g34_slow:
  SAVE_HOST
  lw t1, CTX_LOAD32(CTX)
  mv a1, R5
  jalr t1
  RESTORE_HOST
  mv R6, t0
  lw t1, CTX_COST(CTX)
  add CYC, CYC, t1
  j g38
g80_slow:
  SAVE_HOST
  lw t1, CTX_STORE32(CTX)
  mv a1, R5
  mv a2, R6
  jalr t1
  RESTORE_HOST
  lw t1, CTX_COST(CTX)
  add CYC, CYC, t1
  j g80_done
  .size ARMMixerNative, . - ARMMixerNative
#endif
