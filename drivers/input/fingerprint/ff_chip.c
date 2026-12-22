// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech fingerprint reader identification
 *
 * Copyright (c) 2017-2022, FocalTech Systems, Ltd., all rights reserved.
 */

#include <linux/array_size.h>
#include <linux/build_bug.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/tee_fp.h>
#include <linux/unaligned.h>

#include "ff_core.h"

#define FF_CMD_SFR_WRITE 0x09
#define FF_CMD_SFR_READ 0x08
#define FF_CMD_SRAM_WRITE 0x05
#define FF_CMD_SRAM_READ 0x04

/* SRAM is addressed in words, with the top bit set */
#define FF_SRAM_ADDR(byte) (0x8000 | (byte) / 2)
#define FF_REG_INT_STATUS FF_SRAM_ADDR(0x3508)
#define FF_REG_CHIP_ID FF_SRAM_ADDR(0x3516)

/* What the TEE expects; it holds MediaTek's struct mt_chip_conf */
struct ff_spi_conf {
	u32 setuptime;
	u32 holdtime;
	u32 high_time;
	u32 low_time;
	u32 cs_idletime;
	u32 ulthgh_thrsh;
	u32 sample_sel;
	u32 cs_pol;
	u32 cpol;
	u32 cpha;
	u32 tx_mlsb;
	u32 rx_mlsb;
	u32 tx_endian;
	u32 rx_endian;
	u32 com_mod;
	u32 pause;
	u32 finish_intr;
	u32 deassert;
	u32 ulthigh;
	u32 tckdly;
};

static_assert(sizeof(struct ff_spi_conf) == 80);

/* Mode 0, MSB first, by FIFO */
static struct ff_spi_conf ff_spi_conf = {
	.setuptime = 15,
	.holdtime = 15,
	.high_time = 15,
	.low_time = 15,
	.cs_idletime = 15,
	.tx_mlsb = 1,
	.rx_mlsb = 1,
	.finish_intr = 1,
};

static int ff_spi_transfer(u8 *tx, u8 *rx, u32 len)
{
	return tee_spi_transfer(&ff_spi_conf, sizeof(ff_spi_conf), tx, rx, len) ?
		-EIO : 0;
}

static int ff_sfr_write(u8 addr, u8 value)
{
	u8 tx[] = { FF_CMD_SFR_WRITE, (u8)~FF_CMD_SFR_WRITE, addr, value };
	u8 rx[ARRAY_SIZE(tx)];

	return ff_spi_transfer(tx, rx, sizeof(tx));
}

static int ff_sfr_read(u8 addr, u8 *value)
{
	u8 tx[] = { FF_CMD_SFR_READ, (u8)~FF_CMD_SFR_READ, addr, 0, 0 };
	u8 rx[ARRAY_SIZE(tx)];
	int ret;

	ret = ff_spi_transfer(tx, rx, sizeof(tx));
	if (!ret)
		*value = rx[4];

	return ret;
}

/* Write a register, wait, and check that it took the value */
static int ff_sfr_set(u8 addr, u8 value, unsigned int delay_ms)
{
	u8 readback;
	int ret;

	ret = ff_sfr_write(addr, value);
	if (ret)
		return ret;

	msleep(delay_ms);

	ret = ff_sfr_read(addr, &readback);
	if (ret)
		return ret;

	return readback == value ? 0 : -EIO;
}

/* Read the ID of the sensor, which has just been powered up and reset */
int ff_chip_read_id(u16 *id)
{
	u8 clear_int[] = {
		FF_CMD_SRAM_WRITE, (u8)~FF_CMD_SRAM_WRITE,
		FF_REG_INT_STATUS >> 8, FF_REG_INT_STATUS & 0xff,
		0, 0, 0xff, 0xff,
	};
	u8 read_id[10] = {
		FF_CMD_SRAM_READ, (u8)~FF_CMD_SRAM_READ,
		FF_REG_CHIP_ID >> 8, FF_REG_CHIP_ID & 0xff,
		0, 1,
	};
	u8 rx[ARRAY_SIZE(read_id)];
	int ret;

	/* I/O voltage */
	ret = ff_sfr_write(0xfd, 0x0a);
	if (ret)
		return ret;

	ret = ff_sfr_set(0xfe, 0x7f, 1);
	if (ret)
		return ret;

	/* SPI mode */
	ret = ff_sfr_set(0xc6, 0x01, 4);
	if (ret)
		return ret;

	ret = ff_spi_transfer(clear_int, rx, sizeof(clear_int));
	if (ret)
		return ret;

	ret = ff_spi_transfer(read_id, rx, sizeof(read_id));
	if (ret)
		return ret;

	*id = get_unaligned_be16(&rx[6]);

	return 0;
}
