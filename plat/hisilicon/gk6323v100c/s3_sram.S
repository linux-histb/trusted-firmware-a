/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * GK6323V100C Suspend-to-RAM (S3) AArch32 wake trampoline and position-
 * independent on-chip SRAM helper for LPDDR4/DDR self-refresh entry.
 */
#include <arch.h>
#include <asm_macros.S>
#include <platform_def.h>

	.globl	gk6323_a32_wake_stub
	.globl	gk6323_s3_jump_sram
	.globl	gk6323_s3_sram_start
	.globl	gk6323_s3_sram_end

/*
 * Executed in AArch32 by masked BootROM after LPDDR4 self-refresh exit.
 * BootROM copies *(0xf840ec34) (bl31_warm_entrypoint) to 0xf8a80100 and
 * branches here. Program RVBAR, select AArch64 reset mode, and issue RMR
 * warm reset into BL31.
 */
	.balign 16
gk6323_a32_wake_stub:
	.word	0xe59f3038	/* ldr  r3, [pc, #0x38] ; =0xf8a80100 */
	.word	0xe5932000	/* ldr  r2, [r3] */
	.word	0xe3a03000	/* mov  r3, #0 */
	.word	0xe34f38a8	/* movt r3, #0xf8a8     ; 0xf8a80000 */
	.word	0xe5832034	/* str  r2, [r3, #0x34] ; RVBAR */
	.word	0xe5932030	/* ldr  r2, [r3, #0x30] ; AARCH_MODE */
	.word	0xe382200f	/* orr  r2, r2, #0xf */
	.word	0xe5832030	/* str  r2, [r3, #0x30] */
	.word	0xf57ff06f	/* isb  sy */
	.word	0xf57ff04f	/* dsb  sy */
	.word	0xee1c3f50	/* mrc  p15, 0, r3, c12, c0, 2 ; RMR */
	.word	0xe3833003	/* orr  r3, r3, #3             ; AA64 | RR */
	.word	0xee0c3f50	/* mcr  p15, 0, r3, c12, c0, 2 */
	.word	0xf57ff06f	/* isb  sy */
	.word	0xe320f003	/* wfi */
	.word	0xeafffffd	/* b    .-4 */
	.word	0xf8a80100	/* BootROM A64 warm-entry mailbox */

/*
 * void __dead2 gk6323_s3_jump_sram(uintptr_t a32_stub, uintptr_t a64_warm,
 *                                  uintptr_t sram_addr)
 *
 * Clean and invalidate all cache levels to DRAM, disable EL3 MMU and D-cache,
 * repeat cache clean/invalidate without stack writes, and branch into the
 * position-independent SRAM helper copied to GK6323_S3_SRAM_ADDR.
 */
func gk6323_s3_jump_sram
	mov	x19, x0
	mov	x20, x1
	mov	x21, x2

	mov	x0, #DCCISW
	bl	dcsw_op_all

	mrs	x0, sctlr_el3
	mov	x1, #(SCTLR_M_BIT | SCTLR_C_BIT)
	bic	x0, x0, x1
	msr	sctlr_el3, x0
	isb
	dsb	sy

	mov	x0, #DCCISW
	bl	dcsw_op_all
	ic	iallu
	dsb	sy
	isb

	mov	x0, x19
	mov	x1, x20
	br	x21
endfunc gk6323_s3_jump_sram

/*
 * Position-independent AArch64 SRAM helper executed at GK6323_S3_SRAM_ADDR
 * with MMU and D-cache disabled and zero DRAM accesses.
 *   w0 = physical address of gk6323_a32_wake_stub
 *   w1 = physical address of bl31_warm_entrypoint
 */
	.balign 16
gk6323_s3_sram_start:
	mov_imm	x2, GK6323_S3_SRAM_STACK
	mov	sp, x2
	mov	w19, w0
	mov	w20, w1

	/* Zero LPDS [0xf840ec00, 0xf840f000) before populating wake records. */
	mov_imm	x0, GK6323_LPDS_BASE
	add	x1, x0, #0x400
1:
	str	wzr, [x0], #4
	cmp	x0, x1
	b.ne	1b

	/* Publish A32 wake stub and A64 warm entry mailboxes for BootROM. */
	mov_imm	x0, GK6323_LPDS_BASE
	str	w19, [x0, #0x20]
	str	w20, [x0, #0x34]

	/*
	 * Save trained LPDDR4 PHY register script to LPDS 0xf840ed00:
	 *   4 lanes at 0xf8a3c210 + 0x80*i, 13 words each -> 0xf840ed00..edef
	 */
	mov_imm	x1, (GK6323_LPDS_BASE + 0x100)
	mov_imm	w0, 0xf8a3c210
	mov_imm	w4, 0xf8a3c410
	mov	w5, #13
2:
	str	w5, [x1]
	str	w0, [x1, #4]
	add	x3, x1, #8
	mov	w2, w0
	add	w6, w0, #0x34
3:
	mov	w7, w2
	ldr	w8, [x7]
	str	w8, [x3], #4
	add	w2, w2, #4
	cmp	w2, w6
	b.ne	3b
	add	w0, w0, #0x80
	add	x1, x1, #0x3c
	cmp	w0, w4
	b.ne	2b

	/*
	 * Save per-lane delay/phase records at 0xf840edf0..eeaf:
	 *   4 lanes b = 0xf8a3c270 + 0x80*i:
	 *     [3, b+0x3ac, *(b+0x3ac..0x3b4)], [1, b+0x3d0, *(b+0x3d0)],
	 *     [2, b, *(b), *(b+4)]
	 */
	mov_imm	x0, (GK6323_LPDS_BASE + 0x1f0)
	mov_imm	x3, (GK6323_LPDS_BASE + 0x2b0)
	mov_imm	x1, 0xf8a3c270
	mov	w2, #1
	mov	w5, #2
	mov	w6, #3
4:
	str	w6, [x0, #0]
	add	w4, w1, #0x3ac
	str	w4, [x0, #4]
	ldr	w4, [x1, #0x3ac]
	str	w4, [x0, #8]
	ldr	w4, [x1, #0x3b0]
	str	w4, [x0, #12]
	ldr	w4, [x1, #0x3b4]
	str	w4, [x0, #16]

	str	w2, [x0, #20]
	add	w4, w1, #0x3d0
	str	w4, [x0, #24]
	ldr	w4, [x1, #0x3d0]
	str	w4, [x0, #28]

	str	w5, [x0, #32]
	str	w1, [x0, #36]
	ldr	w4, [x1, #0]
	str	w4, [x0, #40]
	ldr	w4, [x1, #4]
	str	w4, [x0, #44]

	add	x1, x1, #0x80
	add	x0, x0, #0x30
	cmp	x0, x3
	b.ne	4b

	/*
	 * Tail update pulses at 0xf840eeb0..eee3 + zero terminator:
	 *   0xf8a3c070 BIT(19) pulse, 0xf8a3c004 BIT(15) pulse, 0.
	 */
	mov_imm	x3, 0xf8a3c070
	ldr	w4, [x3]
	orr	w5, w4, #(1 << 19)
	bic	w6, w4, #(1 << 19)
	str	w2, [x0, #0]
	str	w3, [x0, #4]
	str	w5, [x0, #8]
	str	w2, [x0, #12]
	str	w3, [x0, #16]
	str	w6, [x0, #20]

	mov_imm	x3, 0xf8a3c004
	ldr	w4, [x3]
	orr	w5, w4, #(1 << 15)
	bic	w6, w4, #(1 << 15)
	str	w2, [x0, #24]
	str	w3, [x0, #28]
	str	w5, [x0, #32]
	str	w2, [x0, #36]
	str	w3, [x0, #40]
	str	w6, [x0, #44]
	str	wzr, [x0, #48]
	dsb	sy

	/* Snapshot DDR3/4 quirk flags before entering DMC self-refresh. */
	mov_imm	x0, 0xf8000f04
	ldr	w21, [x0]
	mov_imm	x0, 0xf8a38050
	ldr	w22, [x0]

	/* DMC0 self-refresh request + bounded poll. */
	mov_imm	x0, 0xf8a38000
	mov	w1, #1
	str	w1, [x0]
	mov_imm	x0, 0xf8a38294
	mov_imm	w2, 0x100000
5:
	ldr	w1, [x0]
	tbnz	w1, #0, 6f
	subs	w2, w2, #1
	b.ne	5b
	b	s3_dmc_abort
6:
	/* Check DDR PHY type: (0xf8a3c02c & 7) == 6 -> dual-channel LPDDR4. */
	mov_imm	x0, 0xf8a3c02c
	ldr	w1, [x0]
	and	w1, w1, #7
	cmp	w1, #6
	b.ne	8f

	/* DMC1 self-refresh request + bounded poll. */
	mov_imm	x0, 0xf8a39000
	mov	w1, #1
	str	w1, [x0]
	mov_imm	x0, 0xf8a39294
	mov_imm	w2, 0x100000
7:
	ldr	w1, [x0]
	tbnz	w1, #0, 71f
	subs	w2, w2, #1
	b.ne	7b
	b	s3_dmc_abort
71:
	mov_imm	w1, 0x3e80
	b	9f

8:
	/* Non-LPDDR4 (DDR3/4) self-refresh fallback. */
	mov_imm	x0, 0xf8a3c078
	ldr	w1, [x0]
	bic	w1, w1, #0x80
	str	w1, [x0]
	ubfx	w22, w22, #20, #2
	mov_imm	w1, 0x2800
	cbz	w21, 9f
	cmp	w22, #1
	b.ne	9f
	mov_imm	w1, 0x2a00

9:
	mov_imm	x0, 0xf8a3d014
	str	w1, [x0]

	/* Enable DDR IO retention: SC_DDR_RET[1:0] = 2. */
	mov_imm	x0, 0xf8000058
	ldr	w1, [x0]
	bic	w1, w1, #3
	orr	w1, w1, #2
	str	w1, [x0]
	dsb	sy

	/* CRG clock park before handing off core domain to 8051 PMOC. */
	mov_imm	x0, 0xf8a22128
	mov	w1, #0x304
	str	w1, [x0]
	mov	w1, #0x704
	str	w1, [x0]

	mov_imm	x0, 0xf8a22058
	str	wzr, [x0]

	mov_imm	x0, 0xf8a22048
	mov	w1, #0x204
	str	w1, [x0]
	mov	w1, #0x604
	str	w1, [x0]

	mov_imm	x0, 0xf8a22004
	ldr	w1, [x0]
	orr	w1, w1, #(1 << 20)
	str	w1, [x0]

	ldr	w1, [x0, #0x28]
	orr	w1, w1, #(1 << 20)
	str	w1, [x0, #0x28]

	ldr	w1, [x0, #0x40]
	orr	w1, w1, #(1 << 20)
	str	w1, [x0, #0x40]
	dsb	sy

	/* Signal S3 handoff to 8051 and start MCU, then park in WFI. */
	mov_imm	x0, GK6323_SYS_S3_HANDOFF
	mov_imm	w1, GK6323_S3_HANDOFF_MAGIC
	str	w1, [x0]
	dsb	sy

	mov_imm	x0, GK6323_MCU_START
	ldr	w1, [x0]
	orr	w1, w1, #1
	str	w1, [x0]

10:
	dsb	sy
	isb
	wfi
	b	10b

s3_dmc_abort:
	/* Self-refresh entry timed out: clear S3 magic and force WDT0 cold reset. */
	mov_imm	x0, GK6323_SYS_GEN0
	str	wzr, [x0]
	mov_imm	x0, GK6323_WDT_GATE
	ldr	w1, [x0]
	bic	w1, w1, #(1 << 4)
	orr	w1, w1, #1
	str	w1, [x0]
	mov_imm	x0, GK6323_WDT0
	mov_imm	w1, 0x1acce551
	str	w1, [x0, #0xc00]
	str	wzr, [x0, #0x008]
	mov	w1, #0x100
	str	w1, [x0, #0x000]
	mov	w1, #3
	str	w1, [x0, #0x008]
	dsb	sy
11:
	wfi
	b	11b
gk6323_s3_sram_end:
