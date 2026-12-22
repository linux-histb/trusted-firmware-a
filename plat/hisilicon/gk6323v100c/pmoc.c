// SPDX-License-Identifier: BSD-3-Clause
/* GK6323 8051 PMOC controller for cold standby and S3 Suspend-to-RAM. */
#include <stdbool.h>
#include <stdint.h>

#include <arch_helpers.h>
#include <common/debug.h>
#include <drivers/delay_timer.h>
#include <lib/mmio.h>

#include <platform_def.h>
#include "gk6323_private.h"

#define MCU_BASE		UL(0xf8400000)
#define MCU_READY		(MCU_BASE + U(0x7000))
#define MCU_COUNT		(MCU_BASE + U(0x7004))
#define MCU_KEYS		(MCU_BASE + U(0x7008))
#define MCU_WAKE_SEC		(MCU_BASE + U(0x7040))
#define MCU_TRACE		(MCU_BASE + U(0x7044))
#define MCU_WFI_MASK		(MCU_BASE + U(0x7048))
#define MCU_DIAG		(MCU_BASE + U(0x7fec))
#define MCU_WFI_MASK_ALL	U(0xf0)
#define MCU_START		(MCU_BASE + U(0xf000))
#define MCU_ARMED		U(0xa5)
#define MCU_FLAG_S3		(U(1) << 8)
#define MCU_FLAG_DEEP_OFF	(U(2) << 8)
#define MCU_WAKE_SEC_SHIFT	U(16)
#define MCU_WAKE_SEC_MAX	U(255)
#define SYS_GEN0		UL(0xf8000080)
#define DDR_RESUME		U(0x66031013)
#ifndef GK6323_NONSEC_FLAG
#define GK6323_NONSEC_FLAG	UL(0xf8a90174)
#endif
#ifndef GK6323_NONSEC_MAGIC
#define GK6323_NONSEC_MAGIC	U(0x2a13c812)
#endif

/* Keep the MCU count check and the AP key table in one generated file. */
#include "pmoc.inc"

CASSERT(sizeof(standby_code) <= MCU_READY - MCU_BASE, pmoc_code_too_large);
CASSERT(ARRAY_SIZE(power_keys) > 0U, pmoc_keys_empty);
CASSERT(ARRAY_SIZE(power_keys) <= 8U, pmoc_table_size);
CASSERT(MCU_KEYS + 8U * 4U <= MCU_TRACE, pmoc_trace_overlaps_keys);
CASSERT(MCU_WAKE_SEC + 4U <= MCU_TRACE, pmoc_trace_overlaps_wake_sec);
CASSERT(MCU_TRACE + 4U <= MCU_WFI_MASK, pmoc_wfi_mask_overlaps_trace);
CASSERT(MCU_WFI_MASK + 4U <= MCU_DIAG, pmoc_diag_overlaps_wfi_mask);

static bool load_pmoc_image(uint32_t flags)
{
	/* Never replace an active controller or run an unverified image. */
	if (mmio_read_32(MCU_START) != 0U) {
		return false;
	}
	for (size_t i = 0; i < ARRAY_SIZE(standby_code); ++i) {
		mmio_write_32(MCU_BASE + 4U * i, standby_code[i]);
	}
	mmio_write_32(MCU_READY, flags);
	mmio_write_32(MCU_COUNT, ARRAY_SIZE(power_keys));
	for (size_t i = 0; i < ARRAY_SIZE(power_keys); ++i) {
		mmio_write_32(MCU_KEYS + 4U * i, power_keys[i]);
	}
	dsbsy();
	for (size_t i = 0; i < ARRAY_SIZE(standby_code); ++i) {
		if (mmio_read_32(MCU_BASE + 4U * i) != standby_code[i]) {
			return false;
		}
	}
	for (size_t i = 0; i < ARRAY_SIZE(power_keys); ++i) {
		if (mmio_read_32(MCU_KEYS + 4U * i) != power_keys[i]) {
			return false;
		}
	}
	return (mmio_read_32(MCU_COUNT) == ARRAY_SIZE(power_keys)) &&
	       (mmio_read_32(MCU_READY) == flags) &&
	       (mmio_read_32(MCU_START) == 0U);
}

static bool load_standby(void)
{
	return load_pmoc_image(0U);
}

bool gk6323_pmoc_can_suspend(void)
{
	/*
	 * BootROM skips LPDS/DDR hash checks only on non-secure silicon
	 * where 0xf8a90174 == 0x2a13c812. Fail closed on ADVCA chips or
	 * if an 8051 image is already active.
	 */
	if (mmio_read_32(GK6323_NONSEC_FLAG) != GK6323_NONSEC_MAGIC) {
		ERROR("GK6323: S3 refused on secure silicon\n");
		return false;
	}
	if (mmio_read_32(MCU_START) != 0U) {
		ERROR("GK6323: S3 refused while MCU is busy\n");
		return false;
	}
	return true;
}

bool gk6323_pmoc_prepare_s3(void)
{
	uint32_t wake_sec, flags;

	if (!gk6323_pmoc_can_suspend()) {
		return false;
	}

	wake_sec = mmio_read_32(MCU_WAKE_SEC);
	mmio_write_32(MCU_WAKE_SEC, 0U);
	mmio_write_32(MCU_TRACE, 0U);
	mmio_write_32(MCU_WFI_MASK, MCU_WFI_MASK_ALL);
	mmio_write_32(MCU_DIAG, 0U);
	if (wake_sec > MCU_WAKE_SEC_MAX) {
		wake_sec = MCU_WAKE_SEC_MAX;
	}

	flags = MCU_FLAG_S3 | (wake_sec << MCU_WAKE_SEC_SHIFT);
	if (!load_pmoc_image(flags)) {
		ERROR("GK6323: S3 MCU busy or SRAM verification failed\n");
		return false;
	}
	return true;
}

bool gk6323_pmoc_prepare_off(void)
{
	if (!gk6323_pmoc_can_suspend()) {
		return false;
	}

	mmio_write_32(SYS_GEN0, 0U);
	mmio_write_32(MCU_WAKE_SEC, 0U);
	mmio_write_32(MCU_TRACE, 0U);
	mmio_write_32(MCU_WFI_MASK, MCU_WFI_MASK_ALL);
	mmio_write_32(MCU_DIAG, 0U);
	if (!load_pmoc_image(MCU_FLAG_DEEP_OFF)) {
		ERROR("GK6323: deep-off MCU busy or SRAM verification failed\n");
		return false;
	}
	return true;
}

void gk6323_pmoc_set_wfi_mask(uint32_t mask)
{
	mmio_write_32(MCU_WFI_MASK, mask & MCU_WFI_MASK_ALL);
	dsbsy();
}

void gk6323_pmoc_trace(uint32_t marker)
{
	mmio_write_32(MCU_TRACE, marker);
	dsbsy();
}

void gk6323_pmoc_resume(void)
{
	mmio_write_32(MCU_START, 0U);
	mmio_write_32(SYS_GEN0, 0U);
	mmio_write_32(MCU_WAKE_SEC, 0U);
	dsbsy();
}

void __dead2 gk6323_pmoc_cold_standby(void)
{
	write_daifset(DISABLE_ALL_EXCEPTIONS);
	gk6323_gic_cpuif_disable();

	/* Keep the bus and DRAM running. Stop a previous watchdog countdown,
	 * leaving the clock available for the MCU's cold reset.
	 */
	mmio_clrsetbits_32(GK6323_WDT_GATE, BIT_32(4), BIT_32(0));
	mdelay(1);
	mmio_write_32(GK6323_WDT0 + 0xc00U, 0x1acce551U);
	mmio_write_32(GK6323_WDT0 + 0x008U, 0U);
	mmio_write_32(GK6323_WDT0 + 0x00cU, 1U);
	mmio_write_32(GK6323_WDT0 + 0xc00U, 0U);
	dsbsy();

	if (load_standby()) {
		if (mmio_read_32(SYS_GEN0) == DDR_RESUME) {
			mmio_write_32(SYS_GEN0, 0U);
		}
		dsbsy();
		mmio_write_32(MCU_START, 1U);
		dsbsy();
		for (unsigned int i = 0; i < 100U; ++i) {
			if (mmio_read_32(MCU_READY) == MCU_ARMED) {
				goto park;
			}
			mdelay(1);
		}
		ERROR("GK6323: IR not ready, MCU may still retry\n");
	} else {
		ERROR("GK6323: MCU busy or SRAM verification failed\n");
	}
park:
	/* SYSTEM_OFF follows stop IPIs, not PSCI CPU_OFF on each peer. */
	for (;;) {
		dsbsy();
		wfi();
	}
}
