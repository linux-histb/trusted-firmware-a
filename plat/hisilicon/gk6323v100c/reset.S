/* SPDX-License-Identifier: BSD-3-Clause */
#include <arch.h>
#include <asm_macros.S>
#include <platform_def.h>

	.globl	plat_reset_handler
	.globl	plat_my_core_pos
	.globl	plat_is_my_cpu_primary
	.globl	plat_crash_console_init
	.globl	plat_crash_console_putc
	.globl	platform_mem_init
	.globl	plat_crash_console_flush
	.globl	gk6323_read_handoff_ptr

/*
 * Quiesce inherited timer control state and configure EL2 for AArch64
 * non-secure execution with physical timer access enabled for EL1.
 */
func plat_reset_handler
	mov	x0, #SCR_HCE_BIT
	msr	scr_el3, x0
	isb
	mov_imm	x0, HCR_RW_BIT
	msr	hcr_el2, x0
	mov	x0, #(EL1PCTEN_BIT | EL1PCEN_BIT)
	msr	cnthctl_el2, x0
	msr	cntvoff_el2, xzr
	msr	cntps_ctl_el1, xzr
	msr	cntp_ctl_el0, xzr
	msr	cntv_ctl_el0, xzr
	msr	cnthp_ctl_el2, xzr
	isb
	ret
endfunc plat_reset_handler

/* Fastboot already initialized DDR; preserve live memory configuration. */
func platform_mem_init
	dsb	sy
	ret
endfunc platform_mem_init

/*
 * Cortex-A55 sets MPIDR_EL1.MT=1, placing the core index (0..3) in Aff1
 * while Aff0 is 0 on single-threaded cores.
 */
func plat_my_core_pos
	mrs	x0, mpidr_el1
	and	x1, x0, #MPIDR_AFFLVL_MASK
	ubfx	x0, x0, #MPIDR_AFF1_SHIFT, #MPIDR_AFFINITY_BITS
	add	x0, x1, x0
	ret
endfunc plat_my_core_pos

func plat_is_my_cpu_primary
	mrs	x0, mpidr_el1
	and	x0, x0, #(MPIDR_CLUSTER_MASK | MPIDR_CPU_MASK)
	cmp	x0, #0
	cset	w0, eq
	ret
endfunc plat_is_my_cpu_primary

/* Reuse the Fastboot UART0 baud rate and pinmux configuration. */
func plat_crash_console_init
	mov	x0, #1
	ret
endfunc plat_crash_console_init

func plat_crash_console_putc
	mov_imm	x1, GK6323_UART0
	b	console_pl011_core_putc
endfunc plat_crash_console_putc

func plat_crash_console_flush
	mov_imm	x0, GK6323_UART0
	b	console_pl011_core_flush
endfunc plat_crash_console_flush

/* Read the bl31_params pointer at physical address 0 without C NULL UB. */
func gk6323_read_handoff_ptr
	mov	x0, #GK6323_HANDOFF_PTR
	ldr	x0, [x0]
	ret
endfunc gk6323_read_handoff_ptr
