/* SPDX-License-Identifier: BSD-3-Clause */
#include <stdint.h>

#include <arch_helpers.h>
#include <drivers/arm/gicv3.h>
#include <lib/mmio.h>
#include <plat/common/platform.h>

#include <platform_def.h>
#include "gk6323_private.h"

#define GK6323_GICR_CTLR_RWP		BIT_32(3)
#define GK6323_GICR_CTLR_UWP		BIT_32(31)
#define GK6323_GICR_SGI_BASE		U(0x10000)
#define GK6323_GICR_PWRR_RDPD		BIT_32(0)
#define GK6323_GICR_PWRR_RDAG		BIT_32(1)
#define GK6323_GICR_PWRR_RDGPO		BIT_32(3)

struct gk6323_rdist_ctx {
	uint64_t propbaser;
	uint64_t pendbaser;
	uint32_t ctlr;
	uint32_t igroupr0;
	uint32_t isenabler0;
	uint32_t ispendr0;
	uint32_t isactiver0;
	uint32_t ipriorityr[8];
	uint32_t icfgr0;
	uint32_t icfgr1;
	uint32_t igrpmodr0;
	uint32_t nsacr;
};

static uintptr_t gk6323_rdistif_base_addrs[PLATFORM_CORE_COUNT];
static gicv3_dist_ctx_t gk6323_dist_ctx;
static struct gk6323_rdist_ctx gk6323_rdist_ctx;

static unsigned int gk6323_mpidr_to_core_pos(u_register_t mpidr)
{
	return (unsigned int)plat_core_pos_by_mpidr(mpidr);
}

static const gicv3_driver_data_t gk6323_gic_data = {
	.gicd_base = GK6323_GICD,
	.gicr_base = GK6323_GICR,
	.rdistif_num = PLATFORM_CORE_COUNT,
	.rdistif_base_addrs = gk6323_rdistif_base_addrs,
	.mpidr_to_core_pos = gk6323_mpidr_to_core_pos,
};

static void gk6323_gicr_wait_rwp(uintptr_t gicr_base)
{
	while ((mmio_read_32(gicr_base + GICR_CTLR) & GK6323_GICR_CTLR_RWP) != 0U) {
		;
	}
}

/*
 * Save and restore the boot core's GIC-600 redistributor context directly,
 * matching the silicon-verified stock BL31 sequence without calling TF-A's
 * arm_gicv3_distif_pre_save() (which sets GICR_WAKER.Sleep and spins on
 * GICR_WAKER.Quiescent).
 */
static void gk6323_rdistif_save(unsigned int core)
{
	uintptr_t base = gk6323_rdistif_base_addrs[core];
	uintptr_t sgi = base + GK6323_GICR_SGI_BASE;

	gk6323_gicr_wait_rwp(base);
	gk6323_rdist_ctx.ctlr = mmio_read_32(base + GICR_CTLR);
	gk6323_rdist_ctx.propbaser = mmio_read_64(base + GICR_PROPBASER);
	gk6323_rdist_ctx.pendbaser = mmio_read_64(base + GICR_PENDBASER);
	gk6323_rdist_ctx.igroupr0 = mmio_read_32(sgi + U(0x0080));
	gk6323_rdist_ctx.isenabler0 = mmio_read_32(sgi + U(0x0100));
	gk6323_rdist_ctx.ispendr0 = mmio_read_32(sgi + U(0x0200));
	gk6323_rdist_ctx.isactiver0 = mmio_read_32(sgi + U(0x0300));
	gk6323_rdist_ctx.icfgr0 = mmio_read_32(sgi + U(0x0c00));
	gk6323_rdist_ctx.icfgr1 = mmio_read_32(sgi + U(0x0c04));
	gk6323_rdist_ctx.igrpmodr0 = mmio_read_32(sgi + U(0x0d00));
	gk6323_rdist_ctx.nsacr = mmio_read_32(sgi + U(0x0e00));
	for (unsigned int i = 0U; i < 8U; i++) {
		gk6323_rdist_ctx.ipriorityr[i] =
			mmio_read_32(sgi + U(0x0400) + (uintptr_t)i * 4U);
	}
}

static void gk6323_rdistif_restore(unsigned int core)
{
	uintptr_t base = gk6323_rdistif_base_addrs[core];
	uintptr_t sgi = base + GK6323_GICR_SGI_BASE;
	uint32_t waker;

	/* Match stock p7.atf 0x15b8: clear GICR_WAKER.Sleep if asserted. */
	waker = mmio_read_32(base + GICR_WAKER);
	if ((waker & BIT_32(0)) != 0U) {
		mmio_write_32(base + GICR_WAKER, waker & ~BIT_32(0));
		while ((mmio_read_32(base + GICR_WAKER) & BIT_32(31)) != 0U) {
			;
		}
	}
	mmio_write_32(sgi + U(0x0180), U(0xffffffff));
	gk6323_gicr_wait_rwp(base);

	mmio_write_32(base + GICR_CTLR, gk6323_rdist_ctx.ctlr & ~BIT_32(0));
	mmio_write_64(base + GICR_PROPBASER, gk6323_rdist_ctx.propbaser);
	mmio_write_64(base + GICR_PENDBASER, gk6323_rdist_ctx.pendbaser);
	mmio_write_32(sgi + U(0x0080), gk6323_rdist_ctx.igroupr0);
	for (unsigned int i = 0U; i < 8U; i++) {
		mmio_write_32(sgi + U(0x0400) + (uintptr_t)i * 4U,
			      gk6323_rdist_ctx.ipriorityr[i]);
	}
	mmio_write_32(sgi + U(0x0c00), gk6323_rdist_ctx.icfgr0);
	mmio_write_32(sgi + U(0x0c04), gk6323_rdist_ctx.icfgr1);
	mmio_write_32(sgi + U(0x0d00), gk6323_rdist_ctx.igrpmodr0);
	mmio_write_32(sgi + U(0x0e00), gk6323_rdist_ctx.nsacr);
	mmio_write_32(sgi + U(0x0200), gk6323_rdist_ctx.ispendr0);
	mmio_write_32(sgi + U(0x0300), gk6323_rdist_ctx.isactiver0);
	while ((mmio_read_32(base + GICR_CTLR) & GK6323_GICR_CTLR_UWP) != 0U) {
		;
	}
	mmio_write_32(sgi + U(0x0100), gk6323_rdist_ctx.isenabler0);
	mmio_write_32(base + GICR_CTLR, gk6323_rdist_ctx.ctlr);
	gk6323_gicr_wait_rwp(base);
}

void gk6323_gic_driver_init(void)
{
	gicv3_driver_init(&gk6323_gic_data);
}

void gk6323_gic_init(void)
{
	unsigned int core = plat_my_core_pos();

	gicv3_rdistif_on(core);
	gicv3_distif_init();
	gicv3_rdistif_init(core);
	gicv3_cpuif_enable(core);
}

void gk6323_gic_pcpu_init(void)
{
	unsigned int core = plat_my_core_pos();

	gicv3_rdistif_on(core);
	gicv3_rdistif_init(core);
}

void gk6323_gic_cpuif_enable(void)
{
	gicv3_cpuif_enable(plat_my_core_pos());
}

void gk6323_gic_cpuif_disable(void)
{
	gicv3_cpuif_disable(plat_my_core_pos());
}

void gk6323_gic_cpu_off(void)
{
	unsigned int core = plat_my_core_pos();

	gicv3_cpuif_disable(core);
	gicv3_rdistif_off(core);
}

void gk6323_gic_suspend(void)
{
	unsigned int core = plat_my_core_pos();

	gicv3_cpuif_disable(core);
	gk6323_rdistif_save(core);
	gicv3_distif_save(&gk6323_dist_ctx);
	gicv3_rdistif_off(core);
}

void gk6323_gic_resume(void)
{
	unsigned int core = plat_my_core_pos();

	gicv3_rdistif_on(core);
	gicv3_distif_init_restore(&gk6323_dist_ctx);
	gk6323_rdistif_restore(core);
	gicv3_cpuif_enable(core);
}

void gk6323_gic_system_off(void)
{
	/*
	 * Disable distributor forwarding and clear all per-CPU SGI/PPI enables
	 * and pending bits on powered-on redistributors so parked peer cores
	 * cannot be woken out of WFI by a stale interrupt during core-domain
	 * power-down. Skip redistributors already powered down in GICR_PWRR.
	 */
	mmio_write_32(GK6323_GICD + GICD_CTLR, 0U);
	for (unsigned int core = 0U; core < PLATFORM_CORE_COUNT; core++) {
		uintptr_t base = gk6323_rdistif_base_addrs[core];
		uintptr_t sgi;
		uint32_t pwrr;

		if (base == 0U) {
			continue;
		}
		pwrr = mmio_read_32(base + GK6323_GICR_PWRR_OFF);
		if ((pwrr & (GK6323_GICR_PWRR_RDPD | GK6323_GICR_PWRR_RDAG |
			     GK6323_GICR_PWRR_RDGPO)) != 0U) {
			continue;
		}
		sgi = base + GK6323_GICR_SGI_BASE;
		mmio_write_32(sgi + U(0x0180), U(0xffffffff));
		mmio_write_32(sgi + U(0x0280), U(0xffffffff));
		gk6323_gicr_wait_rwp(base);
	}
	dsbsy();
}
