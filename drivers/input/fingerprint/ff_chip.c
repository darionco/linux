/*
 *
 * The spi driver for FocalTech FingerPrint driver.
 *
 * Copyright (c) 2017-2022, FocalTech Systems, Ltd., all rights reserved.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#include "ff_core.h"
#include "ff_spi.h"
#include <linux/tee_fp.h>

/*****************************************************************************
* Private constant and macro definitions using #define
*****************************************************************************/
#undef LOG_TAG
#define LOG_TAG "focaltech_chip"

#define FF_CMD_SFR_WRITE (0x09)
#define FF_CMD_SFR_READ (0x08)
#define FF_CMD_SRAM_WRITE (0x05)
#define FF_CMD_SRAM_READ (0x04)
#define FF_SPI_BUF_SIZE (32)
#define SPI_RETRY_NUMBER (3)
#define FF_SRAM_CRC_EN (0)
#define CRC_MIN_BIG_ENOUGH_TO_DIVIDE_VALUE (0x8000)
#define CRC_POLY16 (0x1021)
#define CRC_SEED (0xFFFF)

/*****************************************************************************
* static variable or structure
*****************************************************************************/

/*****************************************************************************
* Global variable or extern global variabls/functions
*****************************************************************************/
static struct mt_chip_conf ff_mt_chip_conf = {
	.setuptime = 30,
	.holdtime = 30,
	.high_time = 12,
	.low_time = 12, /* default 2MHz */
	.cs_idletime = 10,
	.ulthgh_thrsh = 0,
	.sample_sel = POSITIVE_EDGE,
	.cpol = SPI_CPOL_0,
	.cpha = SPI_CPHA_0,
	.rx_mlsb = SPI_MSB,
	.tx_mlsb = SPI_MSB,
	.tx_endian = SPI_LENDIAN,
	.rx_endian = SPI_LENDIAN,
	.com_mod = FIFO_TRANSFER, /*only read ID*/
	.pause = PAUSE_MODE_DISABLE,
	.finish_intr = FINISH_INTR_EN,
	.deassert = DEASSERT_DISABLE,
	.ulthigh = ULTRA_HIGH_DISABLE,
	.tckdly = TICK_DLY0,
};

static int ff_spi_transfer(uint8_t *tx_buf, uint8_t *rx_buf, uint32_t len)
{
	int ret = 0;

	if ((!tx_buf) || (!rx_buf) || (!len)) {
		dev_err(&ff_ctx->pdev->dev, "tx_buf/rx_buf/len(%d) is null\n",
			len);
		return -EINVAL;
	}

	ret = tee_spi_transfer(&ff_mt_chip_conf, sizeof(struct mt_chip_conf),
			       tx_buf, rx_buf, len);
	if (ret) {
		dev_err(&ff_ctx->pdev->dev, "tee_spi_transfer fail, ret=%d\n",
			ret);
	}
	return ret;
}
static uint16_t ff_crc_calc(uint8_t *buf, uint32_t len)
{
	uint16_t data = 0;
	uint16_t crc16 = 0;
	uint16_t tmp = 0;
	uint32_t i = 0;
	uint32_t j = 0;

	crc16 = CRC_SEED;
	for (i = 0; i < len; i++) {
		data = buf[i] << 8;
		for (j = 0; j < 8; j++) {
			tmp = crc16 ^ data;
			crc16 = crc16 << 1;
			data = data << 1;
			if (CRC_MIN_BIG_ENOUGH_TO_DIVIDE_VALUE ==
			    (tmp & CRC_MIN_BIG_ENOUGH_TO_DIVIDE_VALUE)) {
				crc16 = crc16 ^ CRC_POLY16;
			}
		}
	}
	return crc16;
}

static int ff_sfr_write(uint8_t addr, uint8_t value)
{
	int ret = 0;
	uint8_t txbuf[FF_SPI_BUF_SIZE] = { 0 };
	uint8_t rxbuf[FF_SPI_BUF_SIZE] = { 0 };
	uint32_t txlen = 0;

	memset(txbuf, 0, FF_SPI_BUF_SIZE);
	memset(rxbuf, 0, FF_SPI_BUF_SIZE);
	txbuf[txlen++] = (uint8_t)(FF_CMD_SFR_WRITE);
	txbuf[txlen++] = (uint8_t)(~FF_CMD_SFR_WRITE);
	txbuf[txlen++] = addr;
	txbuf[txlen++] = value;
	ret = ff_spi_transfer(txbuf, rxbuf, txlen);
	if (ret < 0) {
	}
	return ret;
}

static int ff_sfr_read(uint8_t addr, uint8_t *value)
{
	int ret = 0;
	uint8_t txbuf[FF_SPI_BUF_SIZE] = { 0 };
	uint8_t rxbuf[FF_SPI_BUF_SIZE] = { 0 };
	uint32_t txlen = 0;

	memset(txbuf, 0, FF_SPI_BUF_SIZE);
	memset(rxbuf, 0, FF_SPI_BUF_SIZE);
	txbuf[txlen++] = (uint8_t)(FF_CMD_SFR_READ);
	txbuf[txlen++] = (uint8_t)(~FF_CMD_SFR_READ);
	txbuf[txlen++] = addr;
	txbuf[txlen++] = 0;
	txbuf[txlen++] = 0;
	ret = ff_spi_transfer(txbuf, rxbuf, txlen);
	if (ret < 0) {
	} else {
		*value = rxbuf[txlen - 1];
	}
	return ret;
}

static int ff_sram_write(uint16_t addr, uint16_t value)
{
	int ret = 0;
	uint8_t txbuf[FF_SPI_BUF_SIZE] = { 0 };
	uint8_t rxbuf[FF_SPI_BUF_SIZE] = { 0 };
	uint32_t txlen = 0;
	uint16_t sram_addr = (addr | 0x8000);
	uint16_t sram_len = 0x0000;

	memset(txbuf, 0, FF_SPI_BUF_SIZE);
	memset(rxbuf, 0, FF_SPI_BUF_SIZE);
	txbuf[txlen++] = (uint8_t)(FF_CMD_SRAM_WRITE);
	txbuf[txlen++] = (uint8_t)(~FF_CMD_SRAM_WRITE);
	txbuf[txlen++] = (uint8_t)((sram_addr >> 8) & 0x00FF);
	txbuf[txlen++] = (uint8_t)(sram_addr & 0x00FF);
	txbuf[txlen++] = (uint8_t)((sram_len >> 8) & 0x00FF);
	txbuf[txlen++] = (uint8_t)(sram_len & 0x00FF);
	txbuf[txlen++] = (uint8_t)((value >> 8) & 0x00FF);
	txbuf[txlen++] = (uint8_t)(value & 0x00FF);
	ret = ff_spi_transfer(txbuf, rxbuf, txlen);
	if (ret < 0) {
	}
	return ret;
}

static int ff_sram_read(uint16_t addr, uint16_t *value)
{
	int ret = 0;
	int i = 0;
	uint8_t txbuf[FF_SPI_BUF_SIZE] = { 0 };
	uint8_t rxbuf[FF_SPI_BUF_SIZE] = { 0 };
	uint32_t txlen = 0;
	uint32_t dp = 0;
	uint16_t sram_addr = (addr | 0x8000);
	uint16_t sram_len = (FF_SRAM_CRC_EN) ? 0x0001 : 0x0000;

	memset(txbuf, 0, FF_SPI_BUF_SIZE);
	memset(rxbuf, 0, FF_SPI_BUF_SIZE);
	txbuf[txlen++] = (uint8_t)(FF_CMD_SRAM_READ);
	txbuf[txlen++] = (uint8_t)(~FF_CMD_SRAM_READ);
	txbuf[txlen++] = (uint8_t)((sram_addr >> 8) & 0x00FF);
	txbuf[txlen++] = (uint8_t)(sram_addr & 0x00FF);
	txbuf[txlen++] = (uint8_t)((sram_len >> 8) & 0x00FF);
	txbuf[txlen++] = (uint8_t)(sram_len & 0x00FF);
	dp = txlen;
	txlen += ((FF_SRAM_CRC_EN) ? 4 : 2);

	for (i = 0; i < SPI_RETRY_NUMBER; i++) {
		ret = ff_spi_transfer(txbuf, rxbuf, txlen);
		if (ret < 0) {
		} else {
			if (FF_SRAM_CRC_EN) {
				uint16_t crc16_calc =
					ff_crc_calc(&rxbuf[dp], 2);
				uint16_t crc16_read =
					(rxbuf[dp + 2] << 8) + rxbuf[dp + 3];
				if ((crc16_read) &&
				    (crc16_read != crc16_calc)) {
					ret = -EIO;
					continue;
				}
			}
			*value = (rxbuf[dp] << 8) + rxbuf[dp + 1];
			break;
		}
	}
	return ret;
}

static int ff_chip_probe_id(void)
{
	int ret = 0;
	int i = 0;
	int read_id_retries = 0;
	uint16_t chip_id = 0xFFFF;
	uint8_t val = 0xFF;

	for (read_id_retries = 0; read_id_retries < 3; read_id_retries++) {
		ret = fts_power_sequence(1);
		if (ret < 0) {
			break;
		}

		/*set io voltage*/
		for (i = 0; i < 5; i++) {
			ff_sfr_write(0xFD, 0x0A);
			ff_sfr_write(0xFE, 0x7F);
			msleep(1);
			ff_sfr_read(0xFE, &val);
			if (0x7F != val) {
				continue;
			}
			break;
		}

		if (i >= 5) {
			ret = -EIO;
			break;
		}

		/*set spi mode*/
		for (i = 0; i < 3; i++) {
			ff_sfr_write(0xC6, 0x01);
			msleep(4);
			ff_sfr_read(0xC6, &val);
			if (0x01 != val) {
				continue;
			}
			break;
		}

		if (i >= 3) {
			ret = -EIO;
			break;
		}

		/*clear intr*/
		ff_sram_write((0x3500 / 2 + 0x04), 0xFFFF);

		/*read id*/
		ff_sram_read((0x3500 / 2 + 0x0B), &chip_id);
		if ((chip_id & 0xFF00) == 0x9300) {
			if (g_ff_ctx)
				g_ff_ctx->chip_id = chip_id;
			ret = 0;
			break;
		} else {
			ret = fts_power_sequence(0);
			if (ret < 0) {
				break;
			}
		}
	}
	return ret;
}

int ff_probe_id(void)
{
	int ret = 0;

	ret = ff_init_driver();
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev, "ff_init_driver fail, ret=%d\n",
			ret);
		goto err_init_driver;
	}
	ret = ff_chip_probe_id();
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev, "probe chip id fail, ret=%d\n",
			ret);
		goto err_init_driver;
	}

	ret = 0;
err_init_driver:
	ff_free_driver();
	return ret;
}
