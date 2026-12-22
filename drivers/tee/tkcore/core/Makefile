# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2015-2018 TrustKernel Incorporated
# All Rights Reserved.

obj-$(CONFIG_TRUSTKERNEL_TEE_SUPPORT) += tkcore.o

ifneq ($(DEVICE_MODULES_PATH),)
TKCORE_ROOT := $(DEVICE_MODULES_PATH)/drivers/tee/tkcore
else
TKCORE_ROOT := $(srctree)/drivers/tee/tkcore
endif

ccflags-y += \
	-I$(TKCORE_ROOT)/include/linux \
	-I$(TKCORE_ROOT)/include \
	-I$(TKCORE_ROOT)

tkcore-y := \
	tee_core.o \
	tee_context.o \
	tee_session.o \
	tee_shm.o \
	tee_supp_com.o \
	tee_sysfs.o \
	tee_kernel_api.o \
	tee_wait_queue.o \
	tee_procfs.o \
	peridev.o
