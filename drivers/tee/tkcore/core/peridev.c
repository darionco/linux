// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2015-2019 TrustKernel Incorporated
 * All Rights Reserved.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/kernel.h>
#include <linux/compiler.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/io.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/of_clk.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/smp.h>

#include <linux/tee_clkmgr.h>
#include <linux/tee_fp.h>
#include <linux/tee_kernel_api.h>

#include "tee_core_priv.h"

static struct TEEC_UUID SENSOR_DETECTOR_TA_UUID = { 0x966d3f7c, 0x04ef, 0x1beb,
	{ 0x08, 0xb7, 0x57, 0xf3, 0x7a, 0x6d, 0x87, 0xf9 } };

#define CMD_READ_CHIPID		0x0

/* sync with tee-os */
#define TEE_CLKMGR_TYPE_SPI	0

#define TEE_SPI_BUS		1

static DEFINE_MUTEX(spi_lock);
static struct clk *spi_clk;
static unsigned int spi_clk_users;

int tee_clkmgr_handle(uint32_t token, uint32_t op)
{
	guard(mutex)(&spi_lock);

	/* old TEEs leave the "not legacy" bit out */
	token |= TEE_CLKMGR_TOKEN_NOT_LEGACY;
	if (!spi_clk ||
	    token != TEE_CLKMGR_TOKEN(TEE_CLKMGR_TYPE_SPI, TEE_SPI_BUS))
		return TEEC_ERROR_ITEM_NOT_FOUND;

	if (op & TEE_CLKMGR_OP_ENABLE) {
		if (clk_prepare_enable(spi_clk))
			return TEEC_ERROR_GENERIC;
		spi_clk_users++;
	} else {
		if (!spi_clk_users)
			return TEEC_ERROR_BAD_STATE;
		clk_disable_unprepare(spi_clk);
		spi_clk_users--;
	}

	return TEEC_SUCCESS;
}
EXPORT_SYMBOL(tee_clkmgr_handle);

bool tee_spi_available(void)
{
	return tee_get_tee(TEE_TZ_DEVICE_NAME);
}
EXPORT_SYMBOL(tee_spi_available);

struct tee_spi_xfer {
	void *conf;
	uint32_t conf_size;
	void *inbuf;
	void *outbuf;
	uint32_t size;
};

static int do_spi_transfer(void *data)
{
	struct tee_spi_xfer *xfer = data;
	void *conf = xfer->conf, *inbuf = xfer->inbuf, *outbuf = xfer->outbuf;
	uint32_t conf_size = xfer->conf_size, size = xfer->size;
	struct TEEC_Context context;
	struct TEEC_Session session;
	struct TEEC_Operation op;

	TEEC_Result r;

	uint32_t returnOrigin;

	if (!conf || !inbuf || !outbuf) {
		pr_err("Bad parameters NULL buf\n");
		return -EINVAL;
	}

	if (size == 0) {
		pr_err("zero buf size\n");
		return -EINVAL;
	}

	memset(&context, 0, sizeof(context));
	memset(&session, 0, sizeof(session));
	memset(&op, 0, sizeof(op));

	memcpy(outbuf, inbuf, size);

	r = TEEC_InitializeContext(NULL, &context);
	if (r != TEEC_SUCCESS) {
		pr_err(
			"TEEC_InitializeContext() failed with 0x%08x\n", r);
		return r;
	}

	r = TEEC_OpenSession(
		&context, &session, &SENSOR_DETECTOR_TA_UUID,
		TEEC_LOGIN_PUBLIC,
		NULL, NULL, &returnOrigin);
	if (r != TEEC_SUCCESS) {
		pr_err(
			"TEEC_OpenSession failed with 0x%x returnOrigun: %u\n",
			r, returnOrigin);
		TEEC_FinalizeContext(&context);
		return r;
	}

	op.paramTypes = TEEC_PARAM_TYPES(
		TEEC_MEMREF_TEMP_INPUT,
		TEEC_MEMREF_TEMP_INOUT,
		TEEC_NONE,
		TEEC_NONE);

	op.params[0].tmpref.buffer = conf;
	op.params[0].tmpref.size = conf_size;

	op.params[1].tmpref.buffer = outbuf;
	op.params[1].tmpref.size = size;

	r = TEEC_InvokeCommand(&session, CMD_READ_CHIPID, &op, &returnOrigin);
	if (r != TEEC_SUCCESS) {
		pr_err(
			"TEEC_InvokeCommand() failed with 0x%08x returnOrigin: %u\n",
			r, returnOrigin);
	}

	TEEC_CloseSession(&session);
	TEEC_FinalizeContext(&context);

	return r;
}

/* On a big CPU, like the rest of the calls that the kernel makes itself */
int tee_spi_transfer(void *conf, uint32_t conf_size,
	void *inbuf, void *outbuf, uint32_t size)
{
	struct tee_spi_xfer xfer = {
		.conf = conf,
		.conf_size = conf_size,
		.inbuf = inbuf,
		.outbuf = outbuf,
		.size = size,
	};
	int cpu;

	cpus_read_lock();
	cpu = tee_online_big_cpu();
	cpus_read_unlock();
	if (cpu < 0)
		return cpu;

	return smp_call_on_cpu(cpu, do_spi_transfer, &xfer, false);
}
EXPORT_SYMBOL(tee_spi_transfer);

static void tee_peridev_exit(void *data)
{
	guard(mutex)(&spi_lock);

	while (spi_clk_users) {
		clk_disable_unprepare(spi_clk);
		spi_clk_users--;
	}
	clk_put(spi_clk);
	spi_clk = NULL;
}

/* @np: the node that describes the TEE */
int tee_peridev_init(struct device *dev, struct device_node *np)
{
	struct clk *clk;

	clk = of_clk_get_by_name(np, "spi1");
	if (IS_ERR(clk)) {
		/* optional: the TEE may not use the bus */
		if (PTR_ERR(clk) == -EINVAL || PTR_ERR(clk) == -ENOENT)
			return 0;
		return PTR_ERR(clk);
	}

	scoped_guard(mutex, &spi_lock)
		spi_clk = clk;

	return devm_add_action_or_reset(dev, tee_peridev_exit, NULL);
}
EXPORT_SYMBOL(tee_peridev_init);
