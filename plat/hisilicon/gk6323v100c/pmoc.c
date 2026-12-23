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
#define MCU_WAKE_FLAGS		(MCU_BASE + U(0x704c))
#define MCU_GPIO_WAKE		(MCU_BASE + U(0x7050))
#define MCU_DIAG		(MCU_BASE + U(0x7fec))
#define MCU_WAKE_KEY_LO		(MCU_BASE + U(0x7ff0))
#define MCU_WAKE_KEY_HI		(MCU_BASE + U(0x7ff4))
#define MCU_WAKE_REASON		(MCU_BASE + U(0x7ff8))
#define MCU_STANDBY_SEC		(MCU_BASE + U(0x7ffc))
#define MCU_WFI_MASK_ALL	U(0xf0)
#define MCU_WAKE_FLAG_CEC	BIT_32(0)
#define MCU_WAKE_FLAG_ETH	BIT_32(1)
#define MCU_WAKE_FLAG_USB	BIT_32(2)
#define MCU_WAKE_FLAG_GPIO	BIT_32(3)
#define MCU_WAKE_FLAG_KEYLED	BIT_32(4)
#define MCU_WAKE_FLAGS_MASK	(MCU_WAKE_FLAG_CEC | MCU_WAKE_FLAG_ETH | \
				 MCU_WAKE_FLAG_USB | MCU_WAKE_FLAG_GPIO | \
				 MCU_WAKE_FLAG_KEYLED)
#define MCU_WAKE_FLAGS_COREPWR	(MCU_WAKE_FLAG_ETH | MCU_WAKE_FLAG_USB)
#define MCU_START		(MCU_BASE + U(0xf000))
#define MCU_ARMED		U(0xa5)
#define MCU_FLAG_S3		(U(1) << 8)
#define MCU_FLAG_DEEP_OFF	(U(2) << 8)
#define MCU_FLAG_TIMER_ACTIVE	(U(1) << 16)
#define SYS_GEN0		UL(0xf8000080)
#define DDR_RESUME		U(0x66031013)
#ifndef GK6323_NONSEC_FLAG
#define GK6323_NONSEC_FLAG	UL(0xf8a90174)
#endif
#ifndef GK6323_NONSEC_MAGIC
#define GK6323_NONSEC_MAGIC	U(0x2a13c812)
#endif
#ifndef GK6323_PMOC_HAS_CEC
#define GK6323_PMOC_HAS_CEC	0
#endif

/* Keep the MCU count check and the AP key table in one generated file. */
#include "pmoc.inc"

CASSERT(sizeof(standby_code) <= MCU_READY - MCU_BASE, pmoc_code_too_large);
CASSERT(ARRAY_SIZE(power_keys) > 0U, pmoc_keys_empty);
CASSERT(ARRAY_SIZE(power_keys) <= 8U, pmoc_table_size);
CASSERT(MCU_KEYS + 8U * 4U <= MCU_WAKE_SEC, pmoc_wake_sec_overlaps_keys);
CASSERT(MCU_WAKE_SEC + 4U <= MCU_TRACE, pmoc_trace_overlaps_wake_sec);
CASSERT(MCU_TRACE + 4U <= MCU_WFI_MASK, pmoc_wfi_mask_overlaps_trace);
CASSERT(MCU_WFI_MASK + 4U <= MCU_WAKE_FLAGS, pmoc_wake_flags_overlaps_wfi_mask);
CASSERT(MCU_WAKE_FLAGS + 4U <= MCU_GPIO_WAKE, pmoc_gpio_wake_overlaps_flags);
CASSERT(MCU_GPIO_WAKE + 4U <= MCU_DIAG, pmoc_diag_overlaps_gpio_wake);
CASSERT(MCU_DIAG + 4U <= MCU_WAKE_KEY_LO, pmoc_wake_key_lo_overlaps_diag);
CASSERT(MCU_WAKE_KEY_LO + 4U <= MCU_WAKE_KEY_HI, pmoc_wake_key_hi_overlaps_lo);
CASSERT(MCU_WAKE_KEY_HI + 4U <= MCU_WAKE_REASON, pmoc_wake_reason_overlaps_hi);
CASSERT(MCU_WAKE_REASON + 4U <= MCU_STANDBY_SEC, pmoc_standby_sec_overlaps_reason);
CASSERT(MCU_STANDBY_SEC + 4U <= MCU_BASE + U(0x8000), pmoc_standby_sec_overflow);

static void clear_wake_mailboxes(void)
{
	mmio_write_32(MCU_DIAG, 0U);
	mmio_write_32(MCU_WAKE_KEY_LO, 0U);
	mmio_write_32(MCU_WAKE_KEY_HI, 0U);
	mmio_write_32(MCU_WAKE_REASON, 0U);
	mmio_write_32(MCU_STANDBY_SEC, 0U);
}

static void sanitize_wake_flags(bool clear_corepwr)
{
	uint32_t wake_flags = mmio_read_32(MCU_WAKE_FLAGS);
	bool reset = (wake_flags & ~MCU_WAKE_FLAGS_MASK) != 0U;

	if (reset) {
		wake_flags = (GK6323_PMOC_HAS_CEC != 0) ? MCU_WAKE_FLAG_CEC : 0U;
		mmio_write_32(MCU_GPIO_WAKE, 0U);
	}
	if (clear_corepwr && ((wake_flags & MCU_WAKE_FLAGS_COREPWR) != 0U)) {
		wake_flags &= ~MCU_WAKE_FLAGS_COREPWR;
		reset = true;
	}
	if (reset) {
		mmio_write_32(MCU_WAKE_FLAGS, wake_flags);
	}
}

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

	/* Preserve full 32-bit wake_sec at 0x7040..0x7043 for 8051 Timer0. */
	wake_sec = mmio_read_32(MCU_WAKE_SEC);
	mmio_write_32(MCU_TRACE, 0U);
	mmio_write_32(MCU_WFI_MASK, MCU_WFI_MASK_ALL);
	sanitize_wake_flags(false);
	clear_wake_mailboxes();

	flags = MCU_FLAG_S3 | ((wake_sec != 0U) ? MCU_FLAG_TIMER_ACTIVE : 0U);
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
	sanitize_wake_flags(true);
	clear_wake_mailboxes();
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
	/*
	 * Preserve 0x7ff0..0x7fff (wake key, wake reason, standby seconds) so
	 * Linux can read them on resume; only sanitize power-on SRAM garbage
	 * in MCU_WAKE_FLAGS.
	 */
	sanitize_wake_flags(true);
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

	mmio_write_32(MCU_WAKE_SEC, 0U);
	mmio_write_32(MCU_WAKE_FLAGS, 0U);
	clear_wake_mailboxes();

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
