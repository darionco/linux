# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2015-2018 TrustKernel Incorporated
# All Rights Reserved.

obj-$(CONFIG_TRUSTKERNEL_TEE_SUPPORT) += tkcore_drv.o

ifneq ($(DEVICE_MODULES_PATH),)
TKCORE_ROOT := $(DEVICE_MODULES_PATH)/drivers/tee/tkcore
else
TKCORE_ROOT := $(srctree)/drivers/tee/tkcore
endif

ccflags-y += \
	-I$(TKCORE_ROOT)/include/arm_common \
	-I$(TKCORE_ROOT)/include/linux \
	-I$(TKCORE_ROOT)/include \
	-I$(TKCORE_ROOT)/core

tkcore_drv-y := \
	tee_tz_drv.o \
	tee_smc_xfer.o \
	tee_mem.o \
	handle.o
