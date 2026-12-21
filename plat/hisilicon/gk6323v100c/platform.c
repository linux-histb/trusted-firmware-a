/* SPDX-License-Identifier: BSD-3-Clause */
#include <stdint.h>

#include <arch_helpers.h>
#include <bl31/bl31.h>
#include <common/debug.h>
#include <drivers/arm/pl011.h>
#include <drivers/generic_delay_timer.h>
#include <lib/mmio.h>
#include <lib/xlat_tables/xlat_tables_v2.h>
#include <plat/common/platform.h>

#include <platform_def.h>
#include "gk6323_private.h"

/* Minimal bl31_params / bl33_ep_info layout published by GK6323 Fastboot. */
struct gk6323_ep_info {
	uint64_t header;
	uint64_t pc;
	uint32_t spsr;
	uint32_t pad;
	uint64_t arg0;
};

struct gk6323_bl31_params {
	uint64_t header;
	uint64_t bl31_image_info;
	uint64_t bl32_ep_info;
	uint64_t bl32_image_info;
	uint64_t bl33_ep_info;
};

static entry_point_info_t linux_ep;
static console_t console;
static const unsigned char topology[] = {
	PLATFORM_CLUSTER_COUNT,
	PLATFORM_CORE_COUNT,
};

const unsigned char *plat_get_power_domain_tree_desc(void)
{
	return topology;
}

int plat_core_pos_by_mpidr(u_register_t mpidr)
{
	unsigned int aff0 = (unsigned int)(mpidr & MPIDR_AFFLVL_MASK);
	unsigned int aff1 = (unsigned int)((mpidr >> MPIDR_AFF1_SHIFT) & MPIDR_AFFLVL_MASK);
	unsigned int aff2 = (unsigned int)((mpidr >> MPIDR_AFF2_SHIFT) & MPIDR_AFFLVL_MASK);
	unsigned int aff3 = (unsigned int)((mpidr >> MPIDR_AFF3_SHIFT) & MPIDR_AFFLVL_MASK);

	if (aff0 != 0U || aff2 != 0U || aff3 != 0U ||
	    aff1 >= PLATFORM_CORE_COUNT) {
		return -1;
	}
	return (int)aff1;
}

unsigned int plat_get_syscnt_freq2(void)
{
	return GK6323_COUNTER_HZ;
}

entry_point_info_t *bl31_plat_get_next_image_ep_info(uint32_t type)
{
	return (type == NON_SECURE) ? &linux_ep : NULL;
}

static bool gk6323_valid_dram_ptr(uintptr_t addr, size_t size)
{
	return addr >= UL(0x1000) && addr < GK6323_DDR_LIMIT &&
	       (GK6323_DDR_LIMIT - addr) >= size && (addr & 7U) == 0U;
}

/*
 * Read the bl31_params pointer published at physical address 0 by Fastboot
 * or the A32-to-A64 trampoline (before EL3 MMU enable), falling back to the
 * fixed Image/DTB load addresses when absent.
 */
static void gk6323_init_next_image(u_register_t arg0)
{
	uintptr_t params_addr = gk6323_read_handoff_ptr();
	uintptr_t pc = GK6323_IMAGE_BASE;
	uintptr_t dtb = GK6323_DTB_BASE;
	uint32_t spsr = SPSR_64(MODE_EL1, MODE_SP_ELX, DISABLE_ALL_EXCEPTIONS);

	if (!gk6323_valid_dram_ptr(params_addr, sizeof(struct gk6323_bl31_params))) {
		params_addr = (uintptr_t)arg0;
	}

	if (gk6323_valid_dram_ptr(params_addr, sizeof(struct gk6323_bl31_params))) {
		const struct gk6323_bl31_params *params =
			(const struct gk6323_bl31_params *)params_addr;
		uintptr_t ep_addr = (uintptr_t)params->bl33_ep_info;

		if (gk6323_valid_dram_ptr(ep_addr, sizeof(struct gk6323_ep_info))) {
			const struct gk6323_ep_info *ep =
				(const struct gk6323_ep_info *)ep_addr;

			if (ep->pc >= UL(0x1000) && ep->pc < GK6323_DDR_LIMIT &&
			    (ep->pc & 3U) == 0U) {
				pc = (uintptr_t)ep->pc;
			}
			if (ep->arg0 >= UL(0x1000) && ep->arg0 < GK6323_DDR_LIMIT) {
				dtb = (uintptr_t)ep->arg0;
			}
			if (ep->spsr != 0U) {
				spsr = ep->spsr;
			}
		}
	}

	SET_PARAM_HEAD(&linux_ep, PARAM_EP, VERSION_1, 0);
	SET_SECURITY_STATE(linux_ep.h.attr, NON_SECURE);
	linux_ep.pc = pc;
	linux_ep.spsr = spsr;
	linux_ep.args.arg0 = dtb;
}

void gk6323_sec_init(void)
{
	/* Allow non-secure Linux access to media SMMU slots and peripherals. */
	for (unsigned int i = 0U; i < GK6323_SMMU_SEC_COUNT; i++) {
		uintptr_t reg = GK6323_SMMU_SEC_BASE +
				(uintptr_t)i * GK6323_SMMU_SEC_STRIDE;

		mmio_setbits_32(reg, GK6323_SMMU_SEC_NS_BITS);
	}
	mmio_write_32(GK6323_SEC_ATTR, 0U);
	mmio_write_32(GK6323_SEC_ATTR, GK6323_SEC_ATTR_NS_VAL);
	dsbsy();
}

void gk6323_console_reinit(void)
{
	/*
	 * On S3 resume Fastboot is bypassed, so reprogram PL011 directly for
	 * 115200 8N1 at the 75 MHz UART0 clock without re-linking console_t.
	 * Divisor = 75000000 / (16 * 115200) = 40.6901 -> IBRD=40, FBRD=44.
	 */
	uint32_t div = (GK6323_UART0_CLK * 4U + (GK6323_UART0_BAUD / 2U)) /
		       GK6323_UART0_BAUD;

	mmio_write_32(GK6323_UART0 + U(0x30), 0U);
	mmio_write_32(GK6323_UART0 + U(0x24), div >> 6);
	mmio_write_32(GK6323_UART0 + U(0x28), div & U(0x3f));
	mmio_write_32(GK6323_UART0 + U(0x2c), U(0x70));
	mmio_write_32(GK6323_UART0 + U(0x44), U(0x7ff));
	mmio_write_32(GK6323_UART0 + U(0x30), U(0x301));
	dsbsy();
}

void bl31_early_platform_setup2(u_register_t arg0, u_register_t arg1,
				u_register_t arg2, u_register_t arg3)
{
	if (console_pl011_register(GK6323_UART0, 0, 0, &console) == 0) {
		panic();
	}
	gk6323_init_next_image(arg0);
	NOTICE("Goke GK6323V100C TF-A BL31 (PSCI 1.1 / GIC-600)\n");
}

void bl31_plat_arch_setup(void)
{
	mmap_add_region(BL31_BASE, BL31_BASE, BL31_LIMIT - BL31_BASE,
			MT_MEMORY | MT_RW | MT_SECURE);
	mmap_add_region(BL_CODE_BASE, BL_CODE_BASE, BL_CODE_END - BL_CODE_BASE,
			MT_CODE | MT_SECURE);
	mmap_add_region(GK6323_MMIO_BASE, GK6323_MMIO_BASE, GK6323_MMIO_SIZE,
			MT_DEVICE | MT_RW | MT_SECURE);
	mmap_add_region(GK6323_SRAM_BASE, GK6323_SRAM_BASE, GK6323_SRAM_SIZE,
			MT_MEMORY | MT_RW | MT_EXECUTE_NEVER | MT_SECURE);
	init_xlat_tables();
	enable_mmu_el3(0);

	gk6323_sec_init();
}

void bl31_platform_setup(void)
{
	/* Halt any 8051 standby/recovery firmware left running across cold reset. */
	gk6323_pmoc_resume();
	generic_delay_timer_init();
	gk6323_gic_driver_init();
	gk6323_gic_init();
}

void bl31_plat_runtime_setup(void)
{
	write_cntvoff_el2(0);
}
