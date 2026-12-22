/* SPDX-License-Identifier: BSD-3-Clause */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <arch_helpers.h>
#include <common/debug.h>
#include <drivers/console.h>
#include <drivers/delay_timer.h>
#include <lib/mmio.h>
#include <lib/psci/psci.h>
#include <lib/spinlock.h>
#include <plat/common/platform.h>

#include <platform_def.h>
#include "gk6323_private.h"

static uintptr_t secondary_entry;
static spinlock_t cpu_reset_lock;
static bool gk6323_s3_armed;
static bool gk6323_s3_gic_saved;

static int gk6323_cpu_on(u_register_t mpidr)
{
	int core = plat_core_pos_by_mpidr(mpidr);
	uintptr_t ctrl_reg, pwr_reg;
	uint32_t ctrl;

	if (core <= 0) {
		return PSCI_E_INVALID_PARAMS;
	}

	ctrl_reg = GK6323_CPU_CTRL_BASE + (uintptr_t)core * 4U;
	pwr_reg = GK6323_CPU_PWR_BASE + (uintptr_t)core * GK6323_CPU_PWR_STRIDE;

	spin_lock(&cpu_reset_lock);
	mmio_write_32(GK6323_AARCH_MODE, 0xfU);
	mmio_write_32(GK6323_RVBAR, (uint32_t)secondary_entry);
	dsbsy();

	ctrl = mmio_read_32(ctrl_reg);
	if ((ctrl & BIT_32(2)) == 0U) {
		unsigned int tries = 100U;

		while (mmio_read_32(pwr_reg) != GK6323_CPU_PWR_DOWN_STATE &&
		       tries-- > 0U) {
			udelay(10);
		}
		if (mmio_read_32(pwr_reg) == GK6323_CPU_PWR_DOWN_STATE) {
			ctrl |= BIT_32(2);
			mmio_write_32(ctrl_reg, ctrl);
		} else {
			WARN("GK6323: CPU%d not powered down before reset\n", core);
		}
	}

	ctrl = mmio_read_32(ctrl_reg);
	ctrl = (ctrl & ~BIT_32(2)) | BIT_32(0);
	mmio_write_32(ctrl_reg, ctrl);
	dsbsy();
	spin_unlock(&cpu_reset_lock);
	return PSCI_E_SUCCESS;
}

static int gk6323_cpu_off_early(const psci_power_state_t *state)
{
	return (plat_my_core_pos() == 0U) ? PSCI_E_DENIED : PSCI_E_SUCCESS;
}

static void gk6323_cpu_off(const psci_power_state_t *state)
{
	gk6323_gic_cpu_off();
	dsbsy();
}

static void gk6323_cpu_on_finish(const psci_power_state_t *state)
{
	unsigned int core = plat_my_core_pos();

	mmio_clrbits_32(GK6323_CPU_PMC_CTRL_BASE +
			(uintptr_t)core * GK6323_CPU_PWR_STRIDE, BIT_32(0));
	dsbsy();
	gk6323_gic_pcpu_init();
	gk6323_gic_cpuif_enable();
}

static void gk6323_get_sys_suspend_power_state(psci_power_state_t *req_state)
{
	unsigned int state = gk6323_pmoc_can_suspend() ?
			     PLAT_MAX_OFF_STATE : PSCI_LOCAL_STATE_RUN;

	for (unsigned int i = MPIDR_AFFLVL0; i <= PLAT_MAX_PWR_LVL; i++) {
		req_state->pwr_domain_state[i] = state;
	}
}

static void gk6323_pwr_domain_suspend(const psci_power_state_t *target_state)
{
	size_t sram_len;

	if (target_state->pwr_domain_state[MPIDR_AFFLVL1] != PLAT_MAX_OFF_STATE ||
	    plat_my_core_pos() != 0U) {
		return;
	}

	if (!gk6323_pmoc_prepare_s3()) {
		return;
	}

	sram_len = (size_t)(gk6323_s3_sram_end - gk6323_s3_sram_start);
	if (sram_len > (GK6323_S3_SRAM_STACK - GK6323_S3_SRAM_ADDR)) {
		ERROR("GK6323: S3 SRAM helper too large (%zu B)\n", sram_len);
		return;
	}

	memcpy((void *)GK6323_S3_SRAM_ADDR, gk6323_s3_sram_start, sram_len);
	flush_dcache_range(GK6323_S3_SRAM_ADDR, sram_len);

	gk6323_gic_suspend();
	gk6323_s3_gic_saved = true;
	gk6323_s3_armed = true;
	console_flush();
}

static void gk6323_pwr_domain_pwr_down(const psci_power_state_t *target_state)
{
	/*
	 * Park offlined secondary cores in an infinite WFI loop so they never
	 * fall through into TF-A's 32-WFI panic loop; CPU_ON resets them cleanly.
	 */
	if (plat_my_core_pos() != 0U &&
	    target_state->pwr_domain_state[MPIDR_AFFLVL0] == PLAT_MAX_OFF_STATE) {
		unsigned int core = plat_my_core_pos();

		/* Match stock p7.atf 0x6e80: arm PMC per-core power-down before WFI. */
		mmio_setbits_32(GK6323_CPU_PMC_CTRL_BASE +
				(uintptr_t)core * GK6323_CPU_PWR_STRIDE, BIT_32(0));
		dsbsy();
		for (;;) {
			isb();
			dsbsy();
			wfi();
		}
	}

	if (target_state->pwr_domain_state[MPIDR_AFFLVL1] == PLAT_MAX_OFF_STATE &&
	    plat_my_core_pos() == 0U && gk6323_s3_armed) {
		gk6323_s3_jump_sram((uintptr_t)gk6323_a32_wake_stub,
				    secondary_entry,
				    GK6323_S3_SRAM_ADDR);
	}
}

static void gk6323_pwr_domain_suspend_finish(const psci_power_state_t *target_state)
{
	if (target_state->pwr_domain_state[MPIDR_AFFLVL1] != PLAT_MAX_OFF_STATE ||
	    plat_my_core_pos() != 0U) {
		return;
	}

	gk6323_pmoc_trace(0x10U);
	gk6323_s3_armed = false;
	gk6323_sec_init();
	gk6323_pmoc_trace(0x20U);
	gk6323_console_reinit();
	gk6323_pmoc_trace(0x30U);
	if (gk6323_s3_gic_saved) {
		gk6323_gic_resume();
		gk6323_s3_gic_saved = false;
	}
	gk6323_pmoc_trace(0x40U);
	/* Keep the 8051 resume watchdog armed until BL31 warm resume completes. */
	gk6323_pmoc_resume();
	gk6323_pmoc_trace(0x50U);
}

void __dead2 gk6323_system_off(void)
{
	size_t sram_len;

	write_daifset(DISABLE_ALL_EXCEPTIONS);
	gk6323_gic_cpuif_disable();

	/*
	 * Keep WDT0 clock available and disarm any stale countdown so either
	 * the 8051 stage-7 recovery or legacy fallback can reset cleanly.
	 */
	mmio_clrsetbits_32(GK6323_WDT_GATE, BIT_32(4), BIT_32(0));
	mdelay(1);
	mmio_write_32(GK6323_WDT0 + 0xc00U, 0x1acce551U);
	mmio_write_32(GK6323_WDT0 + 0x008U, 0U);
	mmio_write_32(GK6323_WDT0 + 0x00cU, 1U);
	mmio_write_32(GK6323_WDT0 + 0xc00U, 0U);
	dsbsy();

	sram_len = (size_t)(gk6323_s3_sram_end - gk6323_s3_sram_start);
	if (plat_my_core_pos() == 0U &&
	    sram_len <= (GK6323_S3_SRAM_STACK - GK6323_S3_SRAM_ADDR) &&
	    gk6323_pmoc_prepare_off()) {
		gk6323_gic_system_off();
		/*
		 * Linux arm64 smp_send_stop() parks secondary cores in
		 * cpu_park_loop() (wfe(); wfi();). Pulse SEV until secondary
		 * cores advance into WFI (STANDBYWFI bits 7:5 == 0xe0).
		 */
		for (unsigned int i = 0U; i < 100U; ++i) {
			if ((mmio_read_32(GK6323_CPU_WFI_STAT) &
			     GK6323_CPU_WFI_SEC_MASK) ==
			    GK6323_CPU_WFI_SEC_MASK) {
				break;
			}
			dsbsy();
			sev();
			udelay(100);
		}

		memcpy((void *)GK6323_S3_SRAM_ADDR, gk6323_s3_sram_start,
		       sram_len);
		flush_dcache_range(GK6323_S3_SRAM_ADDR, sram_len);
		console_flush();
		gk6323_s3_jump_sram(0U, 0U, GK6323_S3_SRAM_ADDR);
	}

	gk6323_pmoc_cold_standby();
}

static void __dead2 gk6323_system_reset(void)
{
	mmio_clrsetbits_32(GK6323_WDT_GATE, BIT_32(4), BIT_32(0));
	mdelay(1);

	mmio_write_32(GK6323_WDT0 + 0xc00U, 0x1acce551U);
	mmio_write_32(GK6323_WDT0 + 0x008U, 0U);
	mmio_write_32(GK6323_WDT0 + 0x000U, 0x100U);
	mmio_write_32(GK6323_WDT0 + 0x008U, 3U);
	dsbsy();

	for (;;) {
		wfi();
	}
}

static const plat_psci_ops_t gk6323_psci_ops = {
	.pwr_domain_on = gk6323_cpu_on,
	.pwr_domain_off_early = gk6323_cpu_off_early,
	.pwr_domain_off = gk6323_cpu_off,
	.pwr_domain_on_finish = gk6323_cpu_on_finish,
	.pwr_domain_suspend = gk6323_pwr_domain_suspend,
	.pwr_domain_pwr_down = gk6323_pwr_domain_pwr_down,
	.pwr_domain_suspend_finish = gk6323_pwr_domain_suspend_finish,
	.get_sys_suspend_power_state = gk6323_get_sys_suspend_power_state,
	.system_off = gk6323_system_off,
	.system_reset = gk6323_system_reset,
};

int plat_setup_psci_ops(uintptr_t sec_entrypoint,
			const plat_psci_ops_t **psci_ops)
{
	secondary_entry = sec_entrypoint;
	*psci_ops = &gk6323_psci_ops;
	return 0;
}
