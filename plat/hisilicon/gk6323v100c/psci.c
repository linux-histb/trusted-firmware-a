/* SPDX-License-Identifier: BSD-3-Clause */
#include <stdint.h>

#include <arch_helpers.h>
#include <common/debug.h>
#include <drivers/delay_timer.h>
#include <lib/mmio.h>
#include <lib/psci/psci.h>
#include <lib/spinlock.h>
#include <plat/common/platform.h>

#include <platform_def.h>
#include "gk6323_private.h"

static uintptr_t secondary_entry;
static spinlock_t cpu_reset_lock;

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
	gk6323_gic_cpuif_disable();
	dsbsy();
}

static void gk6323_cpu_on_finish(const psci_power_state_t *state)
{
	gk6323_gic_pcpu_init();
	gk6323_gic_cpuif_enable();
}

static int gk6323_validate_ns_entry(uintptr_t entry)
{
	if (entry == 0U || (entry & 3U) != 0U || entry >= GK6323_DDR_LIMIT ||
	    (entry >= BL31_BASE && entry < BL31_LIMIT)) {
		return PSCI_E_INVALID_ADDRESS;
	}
	return PSCI_E_SUCCESS;
}

static void __dead2 gk6323_system_reset(void)
{
	mmio_clrsetbits_32(GK6323_WDT_GATE, BIT_32(4), BIT_32(0));
	mdelay(1);
	mmio_write_32(GK6323_WDT0 + 0xc00U, 0x1acce551U);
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
	.validate_ns_entrypoint = gk6323_validate_ns_entry,
	.system_off = gk6323_system_off,
	.system_reset = gk6323_system_reset,
};

int plat_setup_psci_ops(uintptr_t entry, const plat_psci_ops_t **ops)
{
	secondary_entry = entry;
	flush_dcache_range((uintptr_t)&secondary_entry, sizeof(secondary_entry));
	*ops = &gk6323_psci_ops;
	return 0;
}
