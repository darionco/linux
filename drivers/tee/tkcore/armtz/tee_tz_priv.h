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

#ifndef __TEE_TZ_PRIV__
#define __TEE_TZ_PRIV__

#include <linux/tee_tkcore.h>

#include "tee_wait_queue.h"
#include "handle.h"

struct invoke_tee_response {
	unsigned long a0;
	unsigned long a1;
	unsigned long a2;
	unsigned long a3;
	unsigned long a4;
};

struct tee_tz;

struct tee;
struct shm_pool;

struct tee_tz {
	bool started;
	struct tee *tee;

	unsigned long shm_paddr;
	size_t shm_size;
	void *shm_vaddr;
	bool shm_cached;
	struct shm_pool *shm_pool;

	void *log_buffer;
	size_t log_buffer_size;

	struct tee_wait_queue_private wait_queue;

	struct handle_db shm_handle_db;
};

struct tee_task_cpu_affinity;

int tkcore_invoke(struct tee_tz *ptee, uint32_t fid,
		  unsigned long a1, unsigned long a2, unsigned long a3,
		  unsigned long a4, struct invoke_tee_response *tee_resp);
void run_tee_task(struct tee_tz *ptee,
		struct invoke_tee_response *req_resp,
		struct tee_task_cpu_affinity *aff,
		bool may_give_up);

void handle_rpc(struct tee_tz *ptee, struct invoke_tee_response *resp);

int tee_init_task(void);
void tee_exit_task(void);

#endif /* __TEE_TZ_PRIV__ */
