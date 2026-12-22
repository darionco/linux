/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2015-2018 TrustKernel Incorporated
 * All Rights Reserved.
 */

#ifndef __TEE_SYSFS_H__
#define __TEE_SYSFS_H__

struct tee;

int tee_init_sysfs(struct tee *tee);
void tee_cleanup_sysfs(struct tee *tee);

#endif
