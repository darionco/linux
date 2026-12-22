/*
 * Copyright (c) 2015-2018 TrustKernel Incorporated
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

#ifndef TEE_FP_H
#define TEE_FP_H

#include <linux/types.h>

/* True once the TEE accepts calls; probe again later when it does not */
bool tee_spi_available(void);

/*
 * Let the TEE do one transfer on the fingerprint reader's bus. Returns 0 when
 * it worked. The layout of @conf is known to the TEE.
 */
int tee_spi_transfer(void *conf, uint32_t conf_size, void *inbuf, void *outbuf,
		uint32_t size);

#endif
