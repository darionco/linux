/*
 * Copyright (c) 2015-2024 TrustKernel Incorporated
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

#include <linux/arm_ffa.h>
#include <linux/cpu.h>
#include <linux/errno.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/smp.h>
#include <linux/init.h>

#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <linux/tee_tkcore.h>
#include <linux/tee_ioc.h>

#include <linux/tee_clkmgr.h>

#include <tee_shm.h>
#include <tee_supp_com.h>
#include <tee_wait_queue.h>

#include <arm_common/teesmc.h>

#include "asm/io.h"
#include "tee_mem.h"
#include "tee_tz_priv.h"
#include "handle.h"
#include "smc_abi_helper.h"

#include "tee_procfs.h"

#define _TEE_TZ_NAME "tkcoredrv"
#define DEV (ptee->tee->dev)

#define ALLOC_ALIGN		PAGE_SIZE

#define CAPABLE(tee) !(tee->conf & TEE_CONF_FW_NOT_CAPABLE)

/*******************************************************************
 * Calling TEE
 *******************************************************************/

int tkcore_invoke(struct tee_tz *ptee, uint32_t fid,
		  unsigned long a1, unsigned long a2, unsigned long a3,
		  unsigned long a4, struct invoke_tee_response *tee_resp)
{
	int rc;
	struct ffa_device *ffa_dev = to_ffa_dev(ptee->tee->dev);
	const struct ffa_msg_ops *msg_ops;

	struct ffa_send_direct_data data = {
		.data0 = fid,
		.data1 = a1,
		.data2 = a2,
		.data3 = a3,
		.data4 = a4,
	};

	msg_ops = ffa_dev->ops->msg_ops;
	rc = msg_ops->sync_send_receive(ffa_dev, &data);
	if (rc) {
		pr_err("Unexpected error %d\n", rc);
		return rc;
	}

	tee_resp->a0 = data.data0;
	tee_resp->a1 = data.data1;
	tee_resp->a2 = data.data2;
	tee_resp->a3 = data.data3;
	return 0;
}

struct tkcore_setup_call {
	struct tee_tz *ptee;
	uint32_t fid;
	unsigned long a1, a2, a3;
	struct invoke_tee_response *resp;
};

static int tkcore_setup_call_fn(void *data)
{
	struct tkcore_setup_call *call = data;

	return tkcore_invoke(call->ptee, call->fid, call->a1, call->a2,
			     call->a3, 0, call->resp);
}

/*
 * The calls that set the TEE up do not go through run_tee_task(), so the TEE
 * cannot ask for another CPU. Make them on a big one.
 */
static int tkcore_setup_call(struct tee_tz *ptee, uint32_t fid,
			     unsigned long a1, unsigned long a2,
			     unsigned long a3, struct invoke_tee_response *resp)
{
	struct tkcore_setup_call call = {
		.ptee = ptee,
		.fid = fid,
		.a1 = a1,
		.a2 = a2,
		.a3 = a3,
		.resp = resp,
	};
	int cpu, ret;

	cpus_read_lock();
	cpu = tee_online_big_cpu();
	ret = cpu < 0 ? cpu : smp_call_on_cpu(cpu, tkcore_setup_call_fn,
					      &call, false);
	cpus_read_unlock();

	return ret;
}

static void handle_rpc_func_cmd_wait_queue(struct tee_tz *ptee,
		struct teesmc_arg *arg)
{
	struct teesmc_param *params;

	if (arg->num_params != 2)
		goto bad;

	params = TEESMC_GET_PARAMS(arg);

	if ((params[0].attr & TEESMC_ATTR_TYPE_MASK) !=
		TEESMC_ATTR_TYPE_VALUE_INPUT)
		goto bad;
	if ((params[1].attr & TEESMC_ATTR_TYPE_MASK) !=
		TEESMC_ATTR_TYPE_NONE)
		goto bad;

	switch (arg->cmd) {
	case TEE_RPC_WAIT_QUEUE_SLEEP:
		tee_wait_queue_sleep(DEV, &ptee->wait_queue,
					params[0].u.value.a);
		break;
	case TEE_RPC_WAIT_QUEUE_WAKEUP:
		tee_wait_queue_wakeup(DEV, &ptee->wait_queue,
					params[0].u.value.a);
		break;
	default:
		goto bad;
	}

	arg->ret = TEEC_SUCCESS;
	return;
bad:
	arg->ret = TEEC_ERROR_BAD_PARAMETERS;
}

static void handle_rpc_func_cmd_wait(struct teesmc_arg *arg)
{
	struct teesmc_param *params;
	unsigned long usec_wait;

	if (arg->num_params != 1)
		goto bad;

	params = TEESMC_GET_PARAMS(arg);
	usec_wait = ((unsigned long) params[0].u.value.a) * 1000;

	usleep_range(usec_wait, usec_wait + USEC_PER_MSEC);

	arg->ret = TEEC_SUCCESS;
	return;
bad:
	arg->ret = TEEC_ERROR_BAD_PARAMETERS;
}

static void handle_rpc_func_cmd_to_supplicant(struct tee_tz *ptee,
		struct teesmc_arg *arg)
{
	struct teesmc_param *params;
	struct tee_rpc_invoke inv;
	size_t n;
	uint32_t ret;

	if (arg->num_params > TEE_RPC_BUFFER_NUMBER) {
		arg->ret = TEEC_ERROR_GENERIC;
		return;
	}

	params = TEESMC_GET_PARAMS(arg);

	memset(&inv, 0, sizeof(inv));
	inv.cmd = arg->cmd;
	/*
	 * Set a suitable error code in case teed
	 * ignores the request.
	 */
	inv.res = TEEC_ERROR_NOT_IMPLEMENTED;
	inv.nbr_bf = arg->num_params;
	for (n = 0; n < arg->num_params; n++) {
		switch (params[n].attr & TEESMC_ATTR_TYPE_MASK) {
		case TEESMC_ATTR_TYPE_VALUE_INPUT:
		/* fall-through */
		case TEESMC_ATTR_TYPE_VALUE_INOUT:
			inv.cmds[n].fd = (int) params[n].u.value.a;
			inv.cmds[n].type = TEE_RPC_VALUE;
			break;
		case TEESMC_ATTR_TYPE_VALUE_OUTPUT:
			inv.cmds[n].type = TEE_RPC_VALUE;
			break;
		case TEESMC_ATTR_TYPE_MEMREF_INPUT:
		/* fall-through */
		case TEESMC_ATTR_TYPE_MEMREF_OUTPUT:
		/* fall-through */
		case TEESMC_ATTR_TYPE_MEMREF_INOUT:
			inv.cmds[n].buffer =
				(void *) (uintptr_t) params[n].u.memref.buf_ptr;
			inv.cmds[n].size = params[n].u.memref.size;
			inv.cmds[n].type = TEE_RPC_BUFFER;

			if (params[n].attr & TEESMC_ATTR_ENABLE_NAMED_SHM) {
				// flag named_shm for this piece of shared memory
				inv.cmds[n].type |= (TEE_RPC_ENABLE_NAMED_SHM |
					TEE_RPC_SHM_NAME(TEESMC_ATTR_SHM_NAME_GET(params[n].attr)));
			}
			break;
		default:
			arg->ret = TEEC_ERROR_GENERIC;
			return;
		}
	}

	ret = tee_supp_cmd(ptee->tee, TEE_RPC_ICMD_INVOKE,
			   &inv, sizeof(inv));
	arg->ret = ret == TEEC_RPC_OK ? inv.res : TEEC_ERROR_COMMUNICATION;

	for (n = 0; n < arg->num_params; n++) {
		switch (params[n].attr & TEESMC_ATTR_TYPE_MASK) {
		case TEESMC_ATTR_TYPE_MEMREF_OUTPUT:
		case TEESMC_ATTR_TYPE_MEMREF_INOUT:
			/*
			 * Allow teed to assign a new pointer
			 * to an out-buffer. Needed when the
			 * teed allocates a new buffer, for
			 * instance when loading a TA.
			 */
			params[n].u.memref.buf_ptr =
				(uintptr_t) inv.cmds[n].buffer;
			params[n].u.memref.size = inv.cmds[n].size;
			break;
		case TEESMC_ATTR_TYPE_VALUE_OUTPUT:
		case TEESMC_ATTR_TYPE_VALUE_INOUT:
			params[n].u.value.a = inv.cmds[n].fd;
			break;
		default:
			break;
		}
	}
}

static void handle_clkmgr_cmd(struct tee_tz *ptee __always_unused,
				struct teesmc_arg *arg)
{
	struct teesmc_param *params = TEESMC_GET_PARAMS(arg);

	if ((arg->num_params < 1) ||
			(params[0].attr & TEESMC_ATTR_TYPE_MASK) != TEESMC_ATTR_TYPE_VALUE_INPUT) {
		arg->ret = TEEC_ERROR_BAD_PARAMETERS;
		return;
	}

	arg->ret = tee_clkmgr_handle(params[0].u.value.a, params[0].u.value.b);
}

static void handle_rpc_func_cmd(struct tee_tz *ptee, unsigned long parg)
{
	struct teesmc_arg *arg;

	// at the most 2 params come with RPC
	arg = tee_shm_pool_p2v_range(DEV, ptee->shm_pool,
		parg, TEESMC_GET_ARG_SIZE(2));
	if (!arg)
		return;

	switch (arg->cmd) {
	case TEE_RPC_WAIT_QUEUE_SLEEP:
	case TEE_RPC_WAIT_QUEUE_WAKEUP:
		handle_rpc_func_cmd_wait_queue(ptee, arg);
		break;
	case TEE_RPC_WAIT:
		handle_rpc_func_cmd_wait(arg);
		break;
	case TEE_RPC_RPMB_CMD:
		/* No RPMB access; the TEE then keeps its state in files */
		arg->ret = TEEC_ERROR_NOT_IMPLEMENTED;
		break;
	case TEE_RPC_CLKMGR_CMD:
		handle_clkmgr_cmd(ptee, arg);
		break;
	default:
		handle_rpc_func_cmd_to_supplicant(ptee, arg);
	}
}

static struct tee_shm *handle_rpc_alloc(struct tee_tz *ptee,
		size_t size, unsigned long named_shm)
{
	struct tee_rpc_alloc rpc_alloc = {
		.size = size,
		.named_shm = (uint16_t) named_shm
	};

	if (named_shm >= 1024)
		return NULL;

	tee_supp_cmd(ptee->tee, TEE_RPC_ICMD_ALLOCATE,
		&rpc_alloc, sizeof(rpc_alloc));
	return rpc_alloc.shm;
}

static void handle_rpc_free(struct tee_tz *ptee, struct tee_shm *shm)
{
	struct tee_rpc_free rpc_free;

	if (!shm)
		return;
	rpc_free.shm = shm;
	tee_supp_cmd(ptee->tee, TEE_RPC_ICMD_FREE, &rpc_free, sizeof(rpc_free));
}

static int handle_rpc_notify_tee_log(bool flush)
{
	tkcore_notify_logger(flush);
	return 0;
}

void handle_rpc(struct tee_tz *ptee, struct invoke_tee_response *resp)
{
	struct tee_shm *shm;
	int cookie;

	switch (TEESMC_RETURN_GET_RPC_FUNC(resp->a0)) {
	case TEESMC_RPC_FUNC_ALLOC_ARG:
		resp->a1 =
			tkcore_shm_pool_alloc(DEV,
			ptee->shm_pool, resp->a1, 8);

		break;
	case TEESMC_RPC_FUNC_ALLOC_PAYLOAD:
		/* Can't support payload shared memory with this interface */
		resp->a2 = 0;
		break;
	case TEESMC_RPC_FUNC_FREE_ARG:
		tkcore_shm_pool_free(DEV, ptee->shm_pool, resp->a1, 0);
		break;
	case TEESMC_RPC_FUNC_FREE_PAYLOAD:
		/* Can't support payload shared memory with this interface */
		break;
	case TEESMC_TKCORE_RPC_FUNC_ALLOC_PAYLOAD:
		shm = handle_rpc_alloc(ptee, resp->a1, resp->a2);
		if (IS_ERR_OR_NULL(shm)) {
			resp->a1 = 0;
			break;
		}
		cookie = handle_get(&ptee->shm_handle_db, shm);
		if (cookie < 0) {
			handle_rpc_free(ptee, shm);
			resp->a1 = 0;
			break;
		}
		resp->a1 = shm->static_shm.paddr;
		resp->a2 = cookie;
		break;
	case TEESMC_TKCORE_RPC_FUNC_FREE_PAYLOAD:
		shm = handle_put(&ptee->shm_handle_db, resp->a1);
		handle_rpc_free(ptee, shm);
		break;
	case TEESMC_RPC_FUNC_CMD:
		handle_rpc_func_cmd(ptee, resp->a1);
		break;
	case TEESMC_TKCORE_RPC_FLUSH_TEE_LOG:
		resp->a1 = handle_rpc_notify_tee_log(resp->a1);
		break;
	default:
		pr_warn("Unknown RPC func 0x%lx\n", resp->a0);
		break;
	}
}

static bool default_affinity_need_bind_cpu(void *priv)
{
	(void) priv;
	return false;
}

static bool default_affinity_match_cpu(void *priv, int cpu)
{
	(void) priv;
	(void) cpu;
	return true;
}

static int default_affinity_get_candidate_cpu(void *priv)
{
	(void) priv;
	return 0;
}

static const struct tee_task_cpu_affinity_operations default_affinity_operations = {
	.need_bind_cpu = default_affinity_need_bind_cpu,
	.match_cpu = default_affinity_match_cpu,
	.get_candidate_cpu = default_affinity_get_candidate_cpu,
};

/*
 * Returns false when the outcome of the call is unknown. The TEE may then
 * still use the memory that the call refers to, and @arg.
 */
static bool call_tee(struct tee_tz *ptee,
			const struct tee_task_cpu_affinity *ctx_task_cpu_affinity,
			uintptr_t parg, struct teesmc_arg *arg, u32 fid)
{
	u32 ret, rpc_ret_fid = TEESMC_IS_FAST_CALL(fid) ?
		TEE_SMC(FASTCALL_RETURN_FROM_RPC) : TEE_SMC(CALL_RETURN_FROM_RPC);
	struct tee_task_cpu_affinity aff;

	struct invoke_tee_response tee_req_resp = {
		.a1 = parg,
	};

	if (ctx_task_cpu_affinity) {
		aff = *ctx_task_cpu_affinity;
	} else {
		aff.ops = &default_affinity_operations;
		aff.priv = NULL;
	}

	for (;;) {
		tee_req_resp.a0 = fid;

		/* Nobody else would close the session */
		run_tee_task(ptee, &tee_req_resp, &aff,
			     arg->cmd != TEESMC_CMD_CLOSE_SESSION);
		if (!TEESMC_RETURN_IS_RPC(tee_req_resp.a0))
			break;

		handle_rpc(ptee, &tee_req_resp);
		fid = rpc_ret_fid;
	}

	ret = tee_req_resp.a0;
	if (ret == TEESMC_RETURN_ERESUME) {
		pr_err("lost a call to the TEE, its memory stays allocated\n");
		return false;
	}

	if (unlikely(ret != TEESMC_RETURN_OK &&
			ret != TEESMC_RETURN_UNKNOWN_FUNCTION)) {
		arg->ret = TEEC_ERROR_COMMUNICATION;
		arg->ret_origin = TEEC_ORIGIN_COMMS;
	}

	return true;
}

static bool stdcall_tee(struct tee_tz *ptee,
			const struct tee_task_cpu_affinity *aff,
			uintptr_t parg, struct teesmc_arg *arg)
{
	return call_tee(ptee, aff, parg, arg, TEE_SMC(CALL_WITH_ARG));
}

static bool fastcall_tee(struct tee_tz *ptee, uintptr_t parg,
			struct teesmc_arg *arg)
{
	return call_tee(ptee, NULL, parg, arg, TEE_SMC(FASTCALL_WITH_ARG));
}

/*******************************************************************
 * TEE service invoke formating
 *******************************************************************/

/* allocate tee service argument buffer and return virtual address */
static void *alloc_tee_arg(struct tee_tz *ptee, unsigned long *p, size_t l)
{
	void *vaddr;

	WARN_ON(!CAPABLE(ptee->tee));

	if ((p == NULL) || (l == 0))
		return NULL;

	/* assume a 4 bytes aligned is sufficient */
	*p = tkcore_shm_pool_alloc(DEV, ptee->shm_pool, l, ALLOC_ALIGN);
	if (*p == 0)
		return NULL;

	vaddr = tee_shm_pool_p2v(DEV, ptee->shm_pool, *p);

	return vaddr;
}

/* free tee service argument buffer (from its physical address) */
static void free_tee_arg(struct tee_tz *ptee, unsigned long p)
{
	WARN_ON(!CAPABLE(ptee->tee));

	if (p)
		tkcore_shm_pool_free(DEV, ptee->shm_pool, p, 0);

}

static uint32_t get_cache_attrs(struct tee_tz *ptee)
{
	if (tee_shm_pool_is_cached(ptee->shm_pool))
		return TEESMC_ATTR_CACHE_DEFAULT << TEESMC_ATTR_CACHE_SHIFT;
	else
		return TEESMC_ATTR_CACHE_NONCACHE << TEESMC_ATTR_CACHE_SHIFT;
}

static uint32_t param_type_teec2teesmc(uint8_t type)
{
	switch (type) {
	case TEEC_NONE:
		return TEESMC_ATTR_TYPE_NONE;
	case TEEC_VALUE_INPUT:
		return TEESMC_ATTR_TYPE_VALUE_INPUT;
	case TEEC_VALUE_OUTPUT:
		return TEESMC_ATTR_TYPE_VALUE_OUTPUT;
	case TEEC_VALUE_INOUT:
		return TEESMC_ATTR_TYPE_VALUE_INOUT;
	case TEEC_MEMREF_TEMP_INPUT:
	case TEEC_MEMREF_PARTIAL_INPUT:
		return TEESMC_ATTR_TYPE_MEMREF_INPUT;
	case TEEC_MEMREF_TEMP_OUTPUT:
	case TEEC_MEMREF_PARTIAL_OUTPUT:
		return TEESMC_ATTR_TYPE_MEMREF_OUTPUT;
	case TEEC_MEMREF_WHOLE:
	case TEEC_MEMREF_TEMP_INOUT:
	case TEEC_MEMREF_PARTIAL_INOUT:
		return TEESMC_ATTR_TYPE_MEMREF_INOUT;
	default:
		WARN_ON(true);
		return 0;
	}
}

static void set_params(struct tee_tz *ptee,
	struct teesmc_param params[TEEC_CONFIG_PAYLOAD_REF_COUNT],
	uint32_t param_types,
	struct tee_data *data)
{
	size_t n;
	struct tee_shm *shm;
	struct TEEC_Value *value;

	for (n = 0; n < TEEC_CONFIG_PAYLOAD_REF_COUNT; n++) {
		uint32_t type = TEEC_PARAM_TYPE_GET(param_types, n);

		params[n].attr = param_type_teec2teesmc(type);
		if (params[n].attr == TEESMC_ATTR_TYPE_NONE)
			continue;
		if (params[n].attr < TEESMC_ATTR_TYPE_MEMREF_INPUT) {
			value = (struct TEEC_Value *)&data->params[n];
			params[n].u.value.a = value->a;
			params[n].u.value.b = value->b;
			continue;
		}
		shm = data->params[n].shm;
		params[n].attr |= get_cache_attrs(ptee);
		params[n].u.memref.buf_ptr = shm->static_shm.paddr;
		params[n].u.memref.size = shm->size_req;
	}
}

static void get_params(struct tee_data *data,
	struct teesmc_param params[TEEC_CONFIG_PAYLOAD_REF_COUNT])
{
	size_t n;
	struct tee_shm *shm;
	struct TEEC_Value *value;

	for (n = 0; n < TEEC_CONFIG_PAYLOAD_REF_COUNT; n++) {
		if (params[n].attr == TEESMC_ATTR_TYPE_NONE)
			continue;
		if (params[n].attr < TEESMC_ATTR_TYPE_MEMREF_INPUT) {
			value = &data->params[n].value;
			value->a = params[n].u.value.a;
			value->b = params[n].u.value.b;
			continue;
		}
		shm = data->params[n].shm;
		shm->size_req = params[n].u.memref.size;
	}
}

/*
 * tee_open_session - invoke TEE to open a GP TEE session
 */
static int tz_open(struct tee_session *sess, struct tee_cmd *cmd)
{
	struct tee *tee;
	struct tee_tz *ptee;
	int ret = 0;

	struct teesmc_arg *arg;
	struct teesmc_param *params;
	struct teesmc_meta_open_session *meta;
	uintptr_t parg;
	uintptr_t pmeta;
	size_t num_meta = 1;
	uint8_t *ta;
	struct TEEC_UUID *uuid;

	if (WARN_ON(!sess->ctx->tee) || WARN_ON(!sess->ctx->tee->priv))
		return -1;

	tee = sess->ctx->tee;
	ptee = tee->priv;

	if (cmd->uuid)
		uuid = cmd->uuid->static_shm.kaddr;
	else
		uuid = NULL;

	if (!CAPABLE(ptee->tee)) {
		pr_err("tee not capable\n");
		return -EBUSY;
	}

	/* case ta binary is inside the open request */
	ta = NULL;
	if (cmd->ta)
		ta = cmd->ta->static_shm.kaddr;
	if (ta)
		num_meta++;

	arg = alloc_tee_arg(ptee, &parg,
		TEESMC_GET_ARG_SIZE(
		TEEC_CONFIG_PAYLOAD_REF_COUNT + num_meta));
	meta = alloc_tee_arg(ptee, &pmeta, sizeof(*meta));

	if ((arg == NULL) || (meta == NULL)) {
		free_tee_arg(ptee, parg);
		free_tee_arg(ptee, pmeta);
		return -ENOMEM;
	}

	memset(arg, 0, sizeof(*arg));
	memset(meta, 0, sizeof(*meta));
	arg->num_params = TEEC_CONFIG_PAYLOAD_REF_COUNT + num_meta;
	params = TEESMC_GET_PARAMS(arg);

	arg->cmd = TEESMC_CMD_OPEN_SESSION;

	params[0].u.memref.buf_ptr = pmeta;
	params[0].u.memref.size = sizeof(*meta);
	params[0].attr = TEESMC_ATTR_TYPE_MEMREF_INPUT |
			   TEESMC_ATTR_META | get_cache_attrs(ptee);

	if (ta) {
		params[1].u.memref.buf_ptr =
			tee_shm_pool_v2p(DEV, ptee->shm_pool,
				cmd->ta->static_shm.kaddr);
		params[1].u.memref.size = cmd->ta->size_req;
		params[1].attr = TEESMC_ATTR_TYPE_MEMREF_INPUT |
				   TEESMC_ATTR_META | get_cache_attrs(ptee);
	}

	if (uuid != NULL)
		memcpy(meta->uuid, uuid, TEESMC_UUID_LEN);

	meta->clnt_login = cmd->login_method;
	memcpy(&meta->clnt_uuid, cmd->login_identity, sizeof(cmd->login_identity));

	params += num_meta;
	set_params(ptee, params, cmd->param.type, &cmd->param);

	if (!stdcall_tee(ptee, sess->ctx->config ?
			 sess->ctx->config->aff : NULL, parg, arg)) {
		cmd->lost = true;
		return -EBUSY;
	}

	get_params(&cmd->param, params);

	if (arg->ret != TEEC_ERROR_COMMUNICATION) {
		sess->sessid = arg->session;
		cmd->err = arg->ret;
		cmd->origin = arg->ret_origin;
	} else
		ret = -EBUSY;

	free_tee_arg(ptee, parg);
	free_tee_arg(ptee, pmeta);

	return ret;
}

/*
 * tee_invoke_command - invoke TEE to invoke a GP TEE command
 */
static int tz_invoke(struct tee_session *sess, struct tee_cmd *cmd)
{
	struct tee *tee;
	struct tee_tz *ptee;
	int ret = 0;

	struct teesmc_arg *arg;
	uintptr_t parg;
	struct teesmc_param *params;

	if (WARN_ON(!sess->ctx) ||
			WARN_ON(!sess->ctx->tee) ||
			WARN_ON(!sess->ctx->tee->priv))
		return -1;

	tee = sess->ctx->tee;
	ptee = tee->priv;

	if (!CAPABLE(tee)) {
		pr_err("tee not capable\n");
		return -EBUSY;
	}

	arg = (typeof(arg)) alloc_tee_arg(ptee, &parg,
		TEESMC_GET_ARG_SIZE(TEEC_CONFIG_PAYLOAD_REF_COUNT));
	if (!arg) {
		free_tee_arg(ptee, parg);
		return TEEC_ERROR_OUT_OF_MEMORY;
	}

	memset(arg, 0, sizeof(*arg));
	arg->num_params = TEEC_CONFIG_PAYLOAD_REF_COUNT;
	params = TEESMC_GET_PARAMS(arg);

	arg->cmd = TEESMC_CMD_INVOKE_COMMAND;
	arg->session = sess->sessid;
	arg->ta_func = cmd->cmd;

	set_params(ptee, params, cmd->param.type, &cmd->param);

	if (!stdcall_tee(ptee, sess->ctx->config ?
			 sess->ctx->config->aff : NULL, parg, arg)) {
		cmd->lost = true;
		return -EBUSY;
	}

	get_params(&cmd->param, params);

	if (arg->ret != TEEC_ERROR_COMMUNICATION) {
		cmd->err = arg->ret;
		cmd->origin = arg->ret_origin;
	} else
		ret = -EBUSY;

	free_tee_arg(ptee, parg);

	return ret;
}

/*
 * tee_cancel_command - invoke TEE to cancel a GP TEE command
 */
static int tz_cancel(struct tee_session *sess, struct tee_cmd *cmd)
{
	struct tee *tee;
	struct tee_tz *ptee;
	int ret = 0;

	struct teesmc_arg *arg;
	uintptr_t parg;

	WARN_ON(!sess->ctx->tee);
	WARN_ON(!sess->ctx->tee->priv);
	tee = sess->ctx->tee;
	ptee = tee->priv;

	arg = alloc_tee_arg(ptee, &parg, TEESMC_GET_ARG_SIZE(0));
	if (arg == NULL) {
		free_tee_arg(ptee, parg);
		return TEEC_ERROR_OUT_OF_MEMORY;
	}

	memset(arg, 0, sizeof(*arg));
	arg->cmd = TEESMC_CMD_CANCEL;
	arg->session = sess->sessid;

	if (!fastcall_tee(ptee, parg, arg))
		return -EBUSY;

	if (arg->ret == TEEC_ERROR_COMMUNICATION)
		ret = -EBUSY;

	free_tee_arg(ptee, parg);

	return ret;
}

/*
 * tee_close_session - invoke TEE to close a GP TEE session
 */
static int tz_close(struct tee_session *sess)
{
	struct tee *tee;
	struct tee_tz *ptee;
	int ret = 0;

	struct teesmc_arg *arg;
	uintptr_t parg;

	if (WARN_ON(!sess->ctx) ||
			WARN_ON(!sess->ctx->tee) ||
			WARN_ON(!sess->ctx->tee->priv))
		return 0;

	tee = sess->ctx->tee;
	ptee = tee->priv;

	if (!CAPABLE(tee)) {
		pr_err("tee not capable\n");
		return -EBUSY;
	}

	arg = alloc_tee_arg(ptee, &parg, TEESMC_GET_ARG_SIZE(0));
	if (arg == NULL) {
		pr_err("failed to allocate tee arg\n");
		free_tee_arg(ptee, parg);
		return TEEC_ERROR_OUT_OF_MEMORY;
	}

	memset(arg, 0, sizeof(*arg));
	arg->cmd = TEESMC_CMD_CLOSE_SESSION;
	arg->session = sess->sessid;

	if (!stdcall_tee(ptee, sess->ctx->config ?
			 sess->ctx->config->aff : NULL, parg, arg))
		return -EBUSY;

	if (arg->ret == TEEC_ERROR_COMMUNICATION)
		ret = -EBUSY;

	free_tee_arg(ptee, parg);
	return ret;
}

static struct tee_shm *tz_alloc(struct tee *tee, size_t size, uint32_t flags)
{
	struct tee_shm *shm = NULL;
	struct tee_tz *ptee;
	size_t size_aligned;

	if (WARN_ON(!tee->priv))
		return NULL;

	ptee = tee->priv;

	size_aligned = ((size / ALLOC_ALIGN) + 1) * ALLOC_ALIGN;
	if (unlikely(size_aligned == 0)) {
		pr_err("requested size too big\n");
		return NULL;
	}

	shm = devm_kzalloc(tee->dev, sizeof(struct tee_shm), GFP_KERNEL);
	if (!shm)
		return ERR_PTR(-ENOMEM);

	shm->size_alloc = ((size / ALLOC_ALIGN) + 1) * ALLOC_ALIGN;
	shm->size_req = size;

	shm->static_shm.paddr = tkcore_shm_pool_alloc(tee->dev, ptee->shm_pool,
						shm->size_alloc, ALLOC_ALIGN);
	if (!shm->static_shm.paddr) {
		devm_kfree(tee->dev, shm);
		return ERR_PTR(-ENOMEM);
	}

	shm->static_shm.kaddr =
		tee_shm_pool_p2v(tee->dev, ptee->shm_pool, shm->static_shm.paddr);
	if (WARN_ON(!shm->static_shm.kaddr)) {
		tkcore_shm_pool_free(tee->dev,
			ptee->shm_pool, shm->static_shm.paddr, NULL);
		devm_kfree(tee->dev, shm);
		return ERR_PTR(-EFAULT);
	}

	/* The last user may have been another process */
	memset(shm->static_shm.kaddr, 0, shm->size_alloc);

	shm->flags = flags;
	if (ptee->shm_cached)
		shm->flags |= TEE_SHM_CACHED;

	return shm;
}

static void tz_free(struct tee_shm *shm)
{
	int ret;
	size_t size;
	struct tee *tee;
	struct tee_tz *ptee;

	if (WARN_ON(!shm->tee || !shm->tee->priv))
		return;

	tee = shm->tee;
	ptee = tee->priv;

	ret = tkcore_shm_pool_free(tee->dev, ptee->shm_pool,
		shm->static_shm.paddr, &size);
	if (!ret)
		devm_kfree(tee->dev, shm);
}

static int tz_shm_inc_ref(struct tee_shm *shm)
{
	struct tee *tee;
	struct tee_tz *ptee;

	if (WARN_ON(!shm->tee || !shm->tee->priv))
		return -EINVAL;

	tee = shm->tee;
	ptee = tee->priv;

	return tee_shm_pool_incref(tee->dev,
		ptee->shm_pool, shm->static_shm.paddr);
}

static int get_shared_memory(struct tee_tz *ptee)
{
	struct resource res;
	int ret;

	ret = of_reserved_mem_region_to_resource(ptee->tee->np, 0, &res);
	if (ret)
		return dev_err_probe(DEV, ret, "no shared memory region\n");

	ptee->shm_paddr = res.start;
	ptee->shm_size = resource_size(&res);

	return 0;
}

static unsigned long register_shared_mem(struct tee_tz *ptee,
			unsigned long shm_base_pa, unsigned long length, bool cacheable)
{
	int r;
	struct invoke_tee_response tee_resp;

	r = tkcore_setup_call(ptee, TEE_SMC(TKCORE_FASTCALL_ADD_SHM),
			      shm_base_pa, length, cacheable, &tee_resp);
	if (r)
		return r;

	return tee_resp.a0;
}

static unsigned long register_log_buffer(struct tee_tz *ptee,
			unsigned long log_buf_pa, unsigned long length,
			bool cacheable)
{
	int r;
	struct invoke_tee_response tee_resp;

	r = tkcore_setup_call(ptee, TEE_SMC(TKCORE_FASTCALL_SET_LOG_BUFFER),
			      log_buf_pa, length, cacheable, &tee_resp);
	if (r) {
		pr_err("setup tee log buffer failed with 0x%x\n", r);
		return r;
	}

	return tee_resp.a0;
}

static int retrieve_tos_revision(struct tee_tz *ptee,
					uint32_t *maj, uint32_t *mid, uint32_t *min)
{
	int r;
	struct invoke_tee_response tee_resp;

	r = tkcore_setup_call(ptee, TEE_SMC(CALL_GET_OS_REVISION),
			      0, 0, 0, &tee_resp);
	if (r)
		return r;

	if (tee_resp.a3 == 0) {
		*maj = 0;
		*mid = tee_resp.a0;
		*min = tee_resp.a1;
	} else {
		*maj = tee_resp.a0;
		*mid = tee_resp.a1;
		*min = tee_resp.a2;
	}

	return 0;
}

static int init_tos_version(struct tee_tz *ptee)
{
	struct tee_version *version = &ptee->tee->version;
	int ret;

	ret = retrieve_tos_revision(ptee, &version->maj, &version->mid,
				    &version->min);
	if (ret)
		return ret;

	pr_info("tkcoreos-rev: %u.%u.%u-gp\n",
		version->maj, version->mid, version->min);

	return 0;
}

/* configure_shm - Negotiate Shared Memory configuration with teetz. */
static int configure_shm(struct tee_tz *ptee)
{
	int ret;

	ptee->shm_cached = true;

	ptee->shm_vaddr = tee_map_cached_shm(ptee->shm_paddr, ptee->shm_size);
	if (!ptee->shm_vaddr) {
		pr_warn("map shared mem failed\n");
		return -ENOMEM;
	}

	ptee->shm_pool = tee_shm_pool_create(DEV, ptee->shm_size,
		ptee->shm_vaddr, ptee->shm_paddr);
	if (!ptee->shm_pool) {
		pr_warn("create shm pool failed (%zu)", ptee->shm_size);
		return -EINVAL;
	}

	if (ptee->shm_cached)
		tee_shm_pool_set_cached(ptee->shm_pool);

	/*
	 * currently shared memory is
	 * hard coded to cacheable
	 */
	ret = (int) register_shared_mem(ptee, ptee->shm_paddr,
					ptee->shm_size, true);
	if (ret != TEESMC_RETURN_OK) {
		pr_warn("register shm failed: %d", ret);
		return -EINVAL;
	}

	return 0;
}

#define LOG_BUFFER_SIZE_SHIFT   (17)  //128KiB

static int init_log(struct tee_tz *ptee)
{
	int ret = 0, irq_num;
	struct tee *tee = ptee->tee;

	unsigned long va;
	size_t length = 1ul << LOG_BUFFER_SIZE_SHIFT;

	/* optional; the log is polled without it */
	irq_num = irq_of_parse_and_map(tee->np, 0);

	va = __get_free_pages(GFP_KERNEL | __GFP_ZERO,
		LOG_BUFFER_SIZE_SHIFT - PAGE_SHIFT);
	if (va == 0ul) {
		pr_warn("alloc log buffer failed");
		ret = -ENOMEM;
		goto err;
	}

	ret = (int) register_log_buffer(ptee, __pa(va), length, true);
	if (ret)
		goto err;

	tee->log.buffer = (void *) va;
	tee->log.length = length;
	tee->log.irq = irq_num;

	return 0;

err:
	if (va != 0ul)
		free_pages(va, LOG_BUFFER_SIZE_SHIFT - PAGE_SHIFT);

	tee->log.buffer = NULL;
	tee->log.length = 0;
	tee->log.irq = 0;

	return ret;
}

static int tz_start(struct tee *tee)
{
	int ret;
	struct tee_tz *ptee;

	if (WARN_ON(!tee || !tee->priv))
		return -EINVAL;

	if (WARN_ON(!CAPABLE(tee)))
		return -EBUSY;

	ptee = tee->priv;
	WARN_ON(ptee->started);

	ptee->started = true;

	ret = configure_shm(ptee);
	if (ret)
		goto exit;

exit:
	if (ret)
		ptee->started = false;

	return ret;
}

static int tz_stop(struct tee *tee)
{
	struct tee_tz *ptee;

	WARN_ON(!tee || !tee->priv);

	ptee = tee->priv;

	if (!CAPABLE(tee)) {
		pr_err("tee: bad state\n");
		return -EBUSY;
	}

	tee_shm_pool_destroy(tee->dev, ptee->shm_pool);
	iounmap(ptee->shm_vaddr);
	ptee->started = false;

	return 0;
}

/******************************************************************************/

const struct tee_ops tee_tz_fops = {
	.type = "tz",
	.owner = THIS_MODULE,
	.start = tz_start,
	.stop = tz_stop,
	.invoke = tz_invoke,
	.cancel = tz_cancel,
	.open = tz_open,
	.close = tz_close,
	.alloc = tz_alloc,
	.free = tz_free,
	.shm_inc_ref = tz_shm_inc_ref,
};

static int tz_tee_init(struct tee_tz *ptee, struct tee *tee)
{
	int ret = 0;

	ptee->started = false;
	ptee->tee = tee;

	/* initialize tee-ree shm buffer */
	ret = get_shared_memory(ptee);
	if (ret)
		return ret;
	ptee->shm_vaddr = NULL;
	ptee->shm_cached = false;
	ptee->shm_pool = NULL;

	/* initialize tee-ree shared log buffer */
	ptee->log_buffer = NULL;
	ptee->log_buffer_size = 0;

	tee_wait_queue_init(&ptee->wait_queue);

	handle_db_init(&ptee->shm_handle_db);

	ret = init_tos_version(ptee);
	if (ret)
		goto err;

	ret = init_log(ptee);
	if (ret) {
		pr_err("init log buffer failed: %d\n", ret);
		goto err;
	}

	return 0;

err:
	tee_wait_queue_exit(&ptee->wait_queue);
	return ret;
}

static void tz_tee_deinit(struct tee_tz *ptee)
{
	struct tee *tee = ptee->tee;

	if (!CAPABLE(tee))
		return;

	tee_wait_queue_exit(&ptee->wait_queue);
}

static int tee_tz_new(struct device *dev, struct device_node *np, int dev_id)
{
	int ret = 0;

	struct tee *tee;
	struct tee_tz *ptee;

	ret = tee_init_task();
	if (ret < 0)
		return ret;

	tee = tee_core_alloc(dev, _TEE_TZ_NAME, dev_id, &tee_tz_fops,
				sizeof(struct tee_tz));
	if (!tee) {
		ret = -ENOMEM;
		goto bail0;
	}

	tee->np = np;

	ptee = tee->priv;
	ret = tz_tee_init(ptee, tee);
	if (ret)
		goto bail1;

	/* The files that tee_core_add() creates look for it */
	dev_set_drvdata(dev, tee);

	ret = tee_core_add(tee);
	if (ret)
		goto bail2;

	ret = __tee_get(tee);
	if (ret)
		goto bail2;

	return 0;

bail2:
	tz_tee_deinit(ptee);
bail1:
	tee_core_del(tee);
bail0:
	tee_exit_task();
	return ret;
}

static void tee_tz_free(struct tee_tz *ptee)
{
	tz_tee_deinit(ptee);
	tee_core_del(ptee->tee);
	tee_exit_task();
}

static void tkcore_ffa_remove(struct ffa_device *ffa_dev)
{
	struct tee *tee = ffa_dev_get_drvdata(ffa_dev);

	tee_tz_free((struct tee_tz *) tee->priv);
}

static void tkcore_put_module(void *owner)
{
	module_put(owner);
}

static void tkcore_put_node(void *np)
{
	of_node_put(np);
}

static void tkcore_put_log_uart(void *data)
{
	struct device *uart = data;

	pm_runtime_put(uart);
	put_device(uart);
}

/*
 * The TEE prints to a UART that Linux owns, and waits for it. When Linux has
 * gated its clocks, the CPU never returns from the TEE. Keep it running.
 */
static int tkcore_hold_log_uart(struct device *dev, struct device_node *np)
{
	struct device_node *uart_np __free(device_node) =
		of_parse_phandle(np, "trustkernel,log-uart", 0);
	struct platform_device *uart;
	int rc;

	if (!uart_np)
		return 0;

	uart = of_find_device_by_node(uart_np);
	if (!uart)
		return -EPROBE_DEFER;

	/* runtime PM stays disabled until the UART driver has probed */
	rc = pm_runtime_resume_and_get(&uart->dev);
	if (rc < 0) {
		put_device(&uart->dev);
		return rc == -EACCES ? -EPROBE_DEFER : rc;
	}

	return devm_add_action_or_reset(dev, tkcore_put_log_uart, &uart->dev);
}

static int tkcore_ffa_probe(struct ffa_device *ffa_dev)
{
	int rc;
	struct device_node *np;
	struct module *owner = ffa_dev->ops->owner;

	np = of_find_compatible_node(NULL, NULL, "trustkernel,tkcore");
	if (!np)
		return -ENODEV;

	/* Without the module that made it, the device would go away */
	if (!try_module_get(owner)) {
		of_node_put(np);
		return -ENODEV;
	}

	rc = devm_add_action_or_reset(&ffa_dev->dev, tkcore_put_module, owner);
	if (rc) {
		of_node_put(np);
		return rc;
	}

	rc = devm_add_action_or_reset(&ffa_dev->dev, tkcore_put_node, np);
	if (rc)
		return rc;

	if (!of_device_is_available(np))
		return -ENODEV;

	/* Before the first call into the TEE */
	rc = tkcore_hold_log_uart(&ffa_dev->dev, np);
	if (rc)
		return dev_err_probe(&ffa_dev->dev, rc,
				     "cannot keep the log UART running\n");

	rc = tee_peridev_init(&ffa_dev->dev, np);
	if (rc)
		return dev_err_probe(&ffa_dev->dev, rc, "no SPI clock\n");

	rc = tee_tz_new(&ffa_dev->dev, np, ffa_dev->id);
	if (rc != 0)
		return rc;

	pr_info("ffa: initialized driver\n");
	return 0;
}

static const struct ffa_device_id tkcore_ffa_device_id[] = {
	//8bf0ccc3-42a3-5271-860d-66580469479c
	{ UUID_INIT(0x8bf0ccc3, 0x42a3, 0x5271,
		0x86, 0x0d, 0x66, 0x58, 0x04, 0x69, 0x47, 0x9c) },
	{}
};

static struct ffa_driver tkcore_ffa_driver = {
	.name = "tkcore",
	.probe = tkcore_ffa_probe,
	.remove = tkcore_ffa_remove,
	.id_table = tkcore_ffa_device_id,
	.driver = {
		/* The TEE keeps using the memory it has been given */
		.suppress_bind_attrs = true,
	},
};

module_ffa_driver(tkcore_ffa_driver);

MODULE_AUTHOR("TrustKernel");
MODULE_DESCRIPTION("TrustKernel TKCore TZ driver");
MODULE_VERSION("1.0");
MODULE_LICENSE("GPL");
