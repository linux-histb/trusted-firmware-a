/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef GK6323_PRIVATE_H
#define GK6323_PRIVATE_H

#include <stdint.h>

uintptr_t gk6323_read_handoff_ptr(void);
void __dead2 gk6323_system_off(void);
void gk6323_gic_driver_init(void);
void gk6323_gic_init(void);
void gk6323_gic_pcpu_init(void);
void gk6323_gic_cpuif_enable(void);
void gk6323_gic_cpuif_disable(void);

#endif /* GK6323_PRIVATE_H */
