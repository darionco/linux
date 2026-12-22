/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * FocalTech fingerprint reader control
 *
 * Copyright (c) 2012-2020, Focaltech Ltd. All rights reserved.
 */

#ifndef __FF_CORE_H__
#define __FF_CORE_H__

#include <linux/ioctl.h>
#include <linux/types.h>

/* Max driver version buffer length. */
#define FF_DRV_VERSION_LEN 32

enum ff_poll_event {
	FF_POLLEVT_NONE = 0,
	FF_POLLEVT_INTERRUPT = BIT(0),
};

enum ff_event_type {
	FF_EVENT_NETLINK = 2,
	FF_EVENT_POLL = 3,
};

struct ff_feature {
	u16 ver;
	u16 reserved1;
	u32 flags;
	u32 reserved2[32];
};

/* Flags in struct ff_feature; the vendor's names for them */
#define FF_FEATURE_WAKELOCK BIT(1)
#define FF_FEATURE_POLLEVT BIT(3)
#define FF_FEATURE_RESET_HL BIT(4)

/***
 * ioctl magic codes
 ***/
#define FF_IOC_MAGIC 'f'

/* Allocate/Release driver resource (GPIO/SPI etc.). */
#define FF_IOC_INIT_DRIVER _IO(FF_IOC_MAGIC, 0x00)
#define FF_IOC_FREE_DRIVER _IO(FF_IOC_MAGIC, 0x01)

/* HW reset the fingerprint module. */
#define FF_IOC_RESET_DEVICE _IO(FF_IOC_MAGIC, 0x02)
/* The level is passed by value. */
#define FF_IOC_RESET_DEVICE_HL _IOW(FF_IOC_MAGIC, 0x02, uint32_t)

/* Low-level IRQ control. */
#define FF_IOC_ENABLE_IRQ _IO(FF_IOC_MAGIC, 0x03)
#define FF_IOC_DISABLE_IRQ _IO(FF_IOC_MAGIC, 0x04)

/* SPI bus clock control, for power-saving purpose. */
#define FF_IOC_ENABLE_SPI_CLK _IO(FF_IOC_MAGIC, 0x05)
#define FF_IOC_DISABLE_SPI_CLK _IO(FF_IOC_MAGIC, 0x06)

/* Fingerprint module power control. */
#define FF_IOC_ENABLE_POWER _IO(FF_IOC_MAGIC, 0x07)
#define FF_IOC_DISABLE_POWER _IO(FF_IOC_MAGIC, 0x08)

/* Query the driver version string, FF_DRV_VERSION_LEN bytes. */
#define FF_IOC_GET_VERSION _IOR(FF_IOC_MAGIC, 0x0b, const char)

/* Acquire the WakeLock for a while. */
#define FF_IOC_WAKELOCK_ACQUIRE _IOW(FF_IOC_MAGIC, 0x0D, uint32_t)

/* Release the WakeLock immediately. */
#define FF_IOC_WAKELOCK_RELEASE _IO(FF_IOC_MAGIC, 0x0E)

/*get feature*/
#define FF_IOC_GET_FEATURE _IOR(FF_IOC_MAGIC, 0x11, struct ff_feature)

/* set event type */
#define FF_IOC_SET_EVENT_TYPE _IOW(FF_IOC_MAGIC, 0x12, int)
#define FF_IOC_GET_EVENT_TYPE _IOR(FF_IOC_MAGIC, 0x12, int)

/*get event info*/
#define FF_IOC_GET_EVENT_INFO _IOR(FF_IOC_MAGIC, 0x13, int)

int ff_chip_read_id(u16 *id);

#endif /* __FF_CORE_H__ */
