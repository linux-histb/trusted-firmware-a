/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef GK6323_PRIVATE_H
#define GK6323_PRIVATE_H

#include <stdbool.h>
#include <stdint.h>

uintptr_t gk6323_read_handoff_ptr(void);
void gk6323_sec_init(void);
void gk6323_console_reinit(void);
void __dead2 gk6323_system_off(void);
bool gk6323_pmoc_can_suspend(void);
bool gk6323_pmoc_prepare_s3(void);
bool gk6323_pmoc_prepare_off(void);
void __dead2 gk6323_pmoc_cold_standby(void);
void gk6323_pmoc_resume(void);
void gk6323_pmoc_set_wfi_mask(uint32_t mask);
void gk6323_pmoc_trace(uint32_t marker);
void gk6323_gic_driver_init(void);
void gk6323_gic_init(void);
void gk6323_gic_pcpu_init(void);
void gk6323_gic_cpuif_enable(void);
void gk6323_gic_cpuif_disable(void);
void gk6323_gic_cpu_off(void);
void gk6323_gic_suspend(void);
void gk6323_gic_resume(void);
void gk6323_gic_system_off(void);

extern const uint32_t gk6323_a32_wake_stub[];
extern const uint8_t gk6323_s3_sram_start[];
extern const uint8_t gk6323_s3_sram_end[];
void __dead2 gk6323_s3_jump_sram(uintptr_t a32_stub, uintptr_t a64_warm,
				 uintptr_t sram_addr);

#endif /* GK6323_PRIVATE_H */
