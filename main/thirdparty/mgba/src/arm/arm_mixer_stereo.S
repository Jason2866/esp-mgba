/* Copyright (c) 2026
 * The two sample loops of the stereo build of the MP2K sound mixer: the
 * resampling one, and the plain one for samples played at their own rate. Same
 * rules as arm_mixer_native.S (mono): guest cycles counted exactly, a check
 * for the next event on every backward branch, memory inline where it is plain bytes and
 * through the core otherwise. The left/right buffers are CTX_OFFSET2 apart.
 *
 * uint32_t ARMMixerStereoNative(struct ARMMixerCtx* ctx, uint32_t enter_at_mul);
 * uint32_t ARMMixerFixedNative(struct ARMMixerCtx* ctx, uint32_t enter_at_load);
 * return MIXER_EXIT_*
 */
#ifdef __riscv
#include "arm_mixer.h"

#define R0  s0
#define R1  s1
#define R2  s2
#define R3  s3
#define R4  s4
#define R5  s5
#define R6  s6
#define R7  s7
#define R8  s8
#define R10 s9
#define R11 s10
#define LR  s11
#define R12 a0
#define R9  ra
#define CPU    a1
#define CYC    a2
#define NEXT   a3
#define WINADJ a4
#define WINLO  a5
#define WINLEN a6
#define IWRAM  a7
#define COST8  t3
#define MASK12 t4
#define PAGES  t5
#define MASKLR t6
// t0-t2: scratch, t2 is also the link register of the slow paths

#define FRAME 112
#define F_CTX 52

  .section .iram1.arm_mixer_stereo, "ax"
  .balign 16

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

// \rd = the word at address \ra (not t0-t2)
.macro LDR rd, ra
  srli t0, \ra, 24
  addi t0, t0, -3
  andi t1, \ra, 3
  or t0, t0, t1
  bnez t0, 8f
  slli t0, \ra, 17
  srli t0, t0, 17
  add t0, t0, IWRAM
  lw \rd, 0(t0)
  addi CYC, CYC, 3
  j 9f
8:
  mv t0, \ra
  jal t2, slow_load32
  mv \rd, t0
9:
.endm

.macro STR rs, off
  .if \off
  lw t2, F_CTX(sp)
  lw t2, CTX_OFFSET2(t2)
  add t2, R5, t2
  .else
  mv t2, R5
  .endif
  srli t0, t2, 24
  addi t0, t0, -3
  andi t1, t2, 3
  or t0, t0, t1
  bnez t0, 8f
  slli t0, t2, 17
  srli t0, t0, 17
  srli t1, t0, 11
  slli t1, t1, 2
  add t1, t1, PAGES
  lw t1, 0(t1)
  srli t2, t0, 6
  srl t1, t1, t2
  andi t1, t1, 1
  bnez t1, 7f
  add t0, t0, IWRAM
  sw \rs, 0(t0)
  addi CYC, CYC, 2
  j 9f
7:                          // the address again: t2 was needed
  .if \off
  lw t2, F_CTX(sp)
  lw t2, CTX_OFFSET2(t2)
  add t2, R5, t2
  .else
  mv t2, R5
  .endif
8:
  mv t0, t2
  mv t1, \rs
  jal t2, slow_store32
9:
.endm

// acc = (sample * volume & ~0xFF0000) + (acc ror 8), sample in \rs
.macro MIX vol, acc, rs
  MUL_CYCLES \rs
  mul R12, \vol, \rs
  and R12, R12, MASK12
  srli t0, \acc, 8
  slli t1, \acc, 24
  or t0, t0, t1
  add \acc, R12, t0
  addi CYC, CYC, 2
.endm

.macro ENTER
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
  sw a0, F_CTX(sp)
  mv t2, a1
  mv t0, a0
  lw CPU, CTX_CPU(t0)
  lw WINLO, CTX_WINLO(t0)
  lw WINLEN, CTX_WINLEN(t0)
  lw WINADJ, CTX_WINADJ(t0)
  lw COST8, CTX_COST8(t0)
  lw IWRAM, CTX_IWRAM(t0)
  lw PAGES, CTX_PAGES(t0)
  lw R0, 0(CPU)
  lw R1, 4(CPU)
  lw R2, 8(CPU)
  lw R3, 12(CPU)
  lw R4, 16(CPU)
  lw R5, 20(CPU)
  lw R6, 24(CPU)
  lw R7, 28(CPU)
  lw R8, 32(CPU)
  lw R9, 36(CPU)
  lw R10, 40(CPU)
  lw R11, 44(CPU)
  lw R12, 48(CPU)
  lw LR, 56(CPU)
  lw CYC, CPU_CYCLES(CPU)
  lw NEXT, CPU_NEXT_EVENT(CPU)
  lw t1, F_CTX(sp)
  lw t1, CTX_MARGIN(t1)
  sub NEXT, NEXT, t1
  li MASK12, 0xFF00FFFF
  li MASKLR, 0xC07FFFFF
.endm

// adds r5, r5, #0x40000000 / bcc \again
.macro NEXT_SAMPLE again
  mv t0, R5
  lui t1, 0x40000
  add R5, R5, t1
  addi CYC, CYC, 2
  bltu R5, t0, 1f
  addi CYC, CYC, 2
  blt CYC, NEXT, \again
  li t0, MIXER_EXIT_38
  j leave
1:
.endm

// str r7, [r5, #off] / str r6, [r5], #4 / subs r8, r8, #4 / bgt \again
.macro NEXT_WORD again
  STR R7, 1
  STR R6, 0
  addi R5, R5, 4
  mv t0, R8
  addi R8, R8, -4
  li t1, 4
  addi CYC, CYC, 2
  ble t0, t1, exit_after
  addi CYC, CYC, 2
  blt CYC, NEXT, \again
  li t0, MIXER_EXIT_34
  j leave
.endm

.macro LDR_BOTH
  LDR R6, R5                // ldr r6, [r5]
  lw t2, F_CTX(sp)
  lw t2, CTX_OFFSET2(t2)
  add R7, R5, t2            // ldr r7, [r5, #off]: overwritten anyway
  LDR R7, R7
.endm

  .globl ARMMixerStereoNative
  .type ARMMixerStereoNative, @function
ARMMixerStereoNative:
  ENTER
  bnez t2, s_mul
s_start:
  LDR_BOTH
s_mul:
  MUL_CYCLES R1             // mul r9, lr, r1
  mul R9, LR, R1
  srai t0, R9, 23           // add r9, r0, r9, asr #23
  add R9, R0, t0
  addi CYC, CYC, 1
  MIX R10, R6, R9           // mul, bic, add r6
  MIX R11, R7, R9           // mul, bic, add r7
  add LR, LR, R4            // add lr, lr, r4
  srli R9, LR, 23           // movs r9, lr, lsr #23
  addi CYC, CYC, 3          // these two and the branch, not taken
  beqz R9, s_same           // beq (same source sample)
  and LR, LR, MASKLR        // bic lr, lr, #0x3F800000
  mv t0, R2                 // subs r2, r2, r9
  sub R2, R2, R9
  addi CYC, CYC, 3
  ble t0, R9, exit_end      // ble (sample ended)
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
s_next:
  NEXT_SAMPLE s_mul
  NEXT_WORD s_start
s_same:
  addi CYC, CYC, 2
  j s_next
  .size ARMMixerStereoNative, . - ARMMixerStereoNative

exit_end:
  addi CYC, CYC, 2
  li t0, MIXER_EXIT_EB8
  j leave
exit_after:
  li t0, MIXER_EXIT_8C
leave:
  sw R0, 0(CPU)
  sw R1, 4(CPU)
  sw R2, 8(CPU)
  sw R3, 12(CPU)
  sw R4, 16(CPU)
  sw R5, 20(CPU)
  sw R6, 24(CPU)
  sw R7, 28(CPU)
  sw R8, 32(CPU)
  sw R9, 36(CPU)
  sw R10, 40(CPU)
  sw R11, 44(CPU)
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

  .globl ARMMixerFixedNative
  .type ARMMixerFixedNative, @function
ARMMixerFixedNative:
  ENTER
  bnez t2, f_load
f_start:
  LDR_BOTH
f_load:
  LDRSB R0                  // ldrsb r0, [r3], #1
  addi R3, R3, 1
  // mul r1, volume, r0 / bic r1, r1, #0xFF0000 / add acc, r1, acc, ror #8
.macro MIX1 vol, acc
  MUL_CYCLES R0
  mul R1, \vol, R0
  and R1, R1, MASK12
  srli t0, \acc, 8
  slli t1, \acc, 24
  or t0, t0, t1
  add \acc, R1, t0
  addi CYC, CYC, 2
.endm
  MIX1 R10, R6
  MIX1 R11, R7
  NEXT_SAMPLE f_load
  NEXT_WORD f_start
  .size ARMMixerFixedNative, . - ARMMixerFixedNative

// ---- calls into the core, see arm_mixer_native.S ----

.macro SAVE_HOST
  sw CYC, CPU_CYCLES(CPU)
  sw t2, 56(sp)
  sw CPU, 60(sp)
  sw R9, 64(sp)
  sw R12, 68(sp)
  sw IWRAM, 72(sp)
  sw MASK12, 76(sp)
  sw PAGES, 80(sp)
  sw MASKLR, 84(sp)
  lw a0, F_CTX(sp)
.endm
.macro RESTORE_HOST         // result to t0, cost to t1
  mv t0, a0
  lw a0, F_CTX(sp)
  lw t1, CTX_COST(a0)
  lw WINLO, CTX_WINLO(a0)
  lw WINLEN, CTX_WINLEN(a0)
  lw WINADJ, CTX_WINADJ(a0)
  lw t3, CTX_MARGIN(a0)
  lw t2, 56(sp)
  lw CPU, 60(sp)
  lw R9, 64(sp)
  lw R12, 68(sp)
  lw CYC, CPU_CYCLES(CPU)
  lw NEXT, CPU_NEXT_EVENT(CPU)
  sub NEXT, NEXT, t3
  lw t3, F_CTX(sp)
  lw COST8, CTX_COST8(t3)
  lw IWRAM, 72(sp)
  lw MASK12, 76(sp)
  lw PAGES, 80(sp)
  lw MASKLR, 84(sp)
.endm

slow_load8:                 // t0 = the sign-extended byte at R3
  SAVE_HOST
  lw t1, CTX_LOAD8(a0)
  mv a1, R3
  jalr t1
  RESTORE_HOST
  jr t2
slow_load32:                // t0 = the word at t0
  SAVE_HOST
  lw t1, CTX_LOAD32(a0)
  mv a1, t0
  jalr t1
  RESTORE_HOST
  add CYC, CYC, t1
  jr t2
slow_store32:               // t1 to t0
  SAVE_HOST
  mv a1, t0
  mv a2, t1
  lw t1, CTX_STORE32(a0)
  jalr t1
  RESTORE_HOST
  add CYC, CYC, t1
  jr t2
#endif
