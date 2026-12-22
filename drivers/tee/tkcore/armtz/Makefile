# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2015-2018 TrustKernel Incorporated
# All Rights Reserved.

obj-$(CONFIG_TRUSTKERNEL_TEE_SUPPORT) += tkcore_drv.o

ccflags-y += -I$(src)/../include -I$(src)/../core

tkcore_drv-y := \
	tee_tz_drv.o \
	tee_smc_xfer.o \
	tee_mem.o \
	handle.o
