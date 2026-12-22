/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2015-2018 TrustKernel Incorporated
 * All Rights Reserved.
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
