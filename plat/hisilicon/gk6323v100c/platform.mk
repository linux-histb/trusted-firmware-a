# SPDX-License-Identifier: BSD-3-Clause

ARM_ARCH_MAJOR := 8
ARM_ARCH_MINOR := 2
COLD_BOOT_SINGLE_CPU := 1
PROGRAMMABLE_RESET_ADDRESS := 1
HW_ASSISTED_COHERENCY := 1
USE_COHERENT_MEM := 0
PL011_GENERIC_UART := 1
ENABLE_SVE_FOR_NS := 0
CTX_INCLUDE_FPREGS := 1
INIT_UNUSED_NS_EL2 := 1
GICV3_SUPPORT_GIC600 := 1

GK6323 := plat/hisilicon/gk6323v100c
PLAT_INCLUDES := -I$(GK6323)/include -I$(GK6323)

include drivers/arm/gic/v3/gicv3.mk
include lib/xlat_tables_v2/xlat_tables.mk

BL31_SOURCES += drivers/arm/pl011/aarch64/pl011_console.S \
                $(GICV3_SOURCES) \
                drivers/delay_timer/delay_timer.c \
                drivers/delay_timer/generic_delay_timer.c \
                lib/cpus/aarch64/cortex_a55.S \
                $(XLAT_TABLES_LIB_SRCS) \
                plat/common/plat_gicv3.c \
                plat/common/plat_psci_common.c \
                $(GK6323)/reset.S \
                $(GK6323)/s3_sram.S \
                $(GK6323)/gic.c \
                $(GK6323)/platform.c \
                $(GK6323)/psci.c

BL31_SOURCES += $(GK6323)/pmoc.c

ifdef GK6323_PMOC_HAS_CEC
$(eval $(call add_define_val,GK6323_PMOC_HAS_CEC,$(GK6323_PMOC_HAS_CEC)))
endif
PLAT_INCLUDES += -I$(BUILD_PLAT)

# HISTB_PMOC_KEYS is a comma- or space-separated list of 1..8 full NEC
# words. A custom list leaves GPIO5 untouched by default. To drive LEDs,
# set HISTB_PMOC_LED_MODE=1, HISTB_PMOC_LED_BANK=5 (AON GPIO only)
# and HISTB_PMOC_LED_{MASK,STANDBY,WAKE}
# to the desired GPIO5 bytes. Mode 0 never accesses GPIO5. With no board
# options the CM311-5 defaults apply. GNU make exports command-line
# options to the assembler. Recheck them when reusing a build directory.
$(BUILD_PLAT)/bl31/pmoc.o: $(BUILD_PLAT)/pmoc.inc
$(BUILD_PLAT)/pmoc.inc: $(GK6323)/standby.asm $(GK6323)/assemble.py FORCE
	$(q)mkdir -p $(@D)
	$(q)$(PYTHON) $(GK6323)/assemble.py $< $@
