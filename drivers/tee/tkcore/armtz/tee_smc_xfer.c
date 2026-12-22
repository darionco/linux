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

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/slab.h>
#include <linux/cpu.h>
#include <linux/list.h>
#include <linux/atomic.h>
#include <linux/hrtimer.h>
#include <linux/ktime.h>
#include <linux/workqueue.h>

#include <linux/kthread.h>
#include <linux/cpumask.h>
#include <linux/sched.h>
#include <asm/topology.h>

#include <linux/tee_clkmgr.h>
#include <linux/tee_tkcore.h>

#include <arm_common/teesmc.h>

#include "tee_procfs.h"
#include "tee_tz_priv.h"
#include "smc_abi_helper.h"

static int nr_cpus __read_mostly;

/*
 * if a smc_task waits over 100ms
 * for one available core, we give up
 * and choose any core that is available
 * at this moment of time
 */
static const s64 tee_task_timeout_us = 100000LL;

struct tee_task {
	struct tee_tz *ptee;
	struct invoke_tee_response *param;
	struct invoke_tee_response *last_param;

	struct work_struct work;
};

struct tee_task_ctl {
	/* guarantee the mutual-exlusiveness of smc */
	struct mutex g_lock;

	/* cmds that wait for
	 * available TEE thread slots
	 */
	atomic_t nr_waiting_cmds;
	struct completion smc_comp;

	/*
	 * records information for the big cpus that are locked
	 * in the online state due to running smc commands
	 */
	int *tasks;
	spinlock_t task_lock;

	enum cpuhp_state tkcore_cpuhp_state;
	struct workqueue_struct *wq;

	/* statistics information */
	s64 max_smc_time;
	s64 max_task_time;
};

static struct tee_task_ctl tee_task_ctl;

static inline void trace_tee_smc(struct tee_task_ctl *ctl, int rv,
				 s64 time_start, s64 time_end)
{
	s64 duration = time_end - time_start;

	if (duration > 1000000LL) {
		pr_warn("WARNING SMC[0x%x] %sDURATION %lld us\n", rv,
			rv == TEESMC_RPC_FUNC_IRQ ? "IRQ " : "", duration);
	}

	/* we needn't handle concurrency here. */
	if (duration > ctl->max_smc_time)
		ctl->max_smc_time = duration;
}

static inline void trace_tee_smc_done(struct tee_task_ctl *ctl,
				s64 time_start,
				s64 time_end)
{
	s64 duration = time_end - time_start;

	if (duration > ctl->max_task_time)
		ctl->max_task_time = duration;
}

static inline unsigned long rpc_ret_by_cmd_id(unsigned long cmd_id)
{
	return TEESMC_IS_FAST_CALL(cmd_id) ?
		TEE_SMC(FASTCALL_RETURN_FROM_RPC) : TEE_SMC(CALL_RETURN_FROM_RPC);
}

static void backup_call(struct invoke_tee_response *call,
						struct invoke_tee_response *last_call)
{
	last_call->a0 = call->a0;
	last_call->a1 = call->a1;
}

static void do_smc(struct tee_tz *ptee, struct tee_task_ctl *ctl,
				struct invoke_tee_response *call,
				struct invoke_tee_response *last_call)
{
	int r;
	unsigned long a0 = rpc_ret_by_cmd_id(call->a0);
	s64 task_start, task_end, call_start, call_end;

	mutex_lock(&ctl->g_lock);

	task_start = ktime_to_us(ktime_get());

	for (;;) {
		/* backup a0 and a1 in case TEESMC_RETURN_EAFFINITY */
		backup_call(call, last_call);

		call_start = ktime_to_us(ktime_get());
		r = tkcore_invoke(ptee, call->a0, call->a1, call->a2,
				  call->a3, call->a4, call);
		call_end = ktime_to_us(ktime_get());

		if (r != 0) {
			/*
			 * There is no telling whether the TEE had started the
			 * call, so it may still use the memory of the call.
			 */
			pr_warn("Unexpected invoke tee failed with %d\n", r);
			call->a0 = TEESMC_RETURN_ERESUME;
			goto out;
		}

		trace_tee_smc(ctl, TEESMC_RETURN_GET_RPC_FUNC(call->a0),
			call_start, call_end);

		if (!TEESMC_RETURN_IS_RPC(call->a0))
			goto out;

		if (TEESMC_RETURN_GET_RPC_FUNC(call->a0) != TEESMC_RPC_FUNC_IRQ)
			goto out;

		call->a0 = a0;
	}

	task_end = ktime_to_us(ktime_get());
	trace_tee_smc_done(ctl, task_start, task_end);

out:
	mutex_unlock(&ctl->g_lock);

	/* The TEE only runs, and logs, while it handles a call */
	tkcore_notify_logger(false);
}

/* callers shall hold cpu->task_lock */
static inline void lock_cpu(struct tee_task_ctl *ctl, int cpu)
{
	++ctl->tasks[cpu];
	smp_mb();
}

/* callers shall hold cpu->task_lock */
static inline void unlock_cpu(struct tee_task_ctl *ctl, int cpu)
{
	--ctl->tasks[cpu];
	WARN_ON(ctl->tasks[cpu] < 0);
	smp_mb();
}

/*
 * can only be called in cpu hp callback or w/ ctl->task_lock
 *
 * It's OK to call cpu_locked from cpuhp callback w/o
 * ctl->task_lock, because we already grab cpus_read_lock()
 * before lock_cpu()
 */
static inline bool cpu_locked(struct tee_task_ctl *ctl, int cpu)
{
	bool locked = !!ctl->tasks[cpu];
	smp_mb();
	return locked;
}

static int tee_cpu_prepare_down(unsigned int cpu)
{
	struct tee_task_ctl *ctl = &tee_task_ctl;

	if (unlikely(cpu >= nr_cpus)) {
		pr_err("Bad cpu: %d\n", cpu);
		return -1;
	}

	return cpu_locked(ctl, cpu) ? -1 : 0;
}

extern void handle_rpc(struct tee_tz *ptee, struct invoke_tee_response *resp);

static void do_run_tee_task(struct work_struct *w)
{
	struct tee_task *task = container_of(w, struct tee_task, work);
	u32 rpc_ret_fid = rpc_ret_by_cmd_id(task->param->a0);

	for (;;) {
		do_smc(task->ptee, &tee_task_ctl,
			task->param, task->last_param);
		if (!TEESMC_RETURN_IS_RPC(task->param->a0) ||
				(task->param->a0 == TEESMC_RETURN_ETHREAD_LIMIT) ||
				(task->param->a0 == TEESMC_RETURN_TKCORE_RPC_BIND_CPU) ||
				(task->param->a0 == TEESMC_RETURN_EAFFINITY)) {
			break;
		}

		handle_rpc(task->ptee, task->param);
		task->param->a0 = rpc_ret_fid;
	}
}

static int find_matched_cpu(struct tee_task_ctl *ctl,
				const struct tee_task_cpu_affinity *aff)
{
	int cpu;

	for_each_online_cpu(cpu) {
		if (aff->ops->match_cpu(aff->priv, cpu))
			return cpu;
	}

	return -1;
}

static void init_tee_task(struct tee_task *task,
				struct tee_tz *ptee,
				struct invoke_tee_response *param,
				struct invoke_tee_response *last_param)
{
	// initialize call to tee
	task->ptee = ptee;
	task->param = param;
	task->last_param = last_param;

	INIT_WORK_ONSTACK(&task->work, do_run_tee_task);
}

static int post_tee_task(struct tee_tz *ptee,
			struct tee_task_ctl *ctl,
			const struct tee_task_cpu_affinity *aff,
			struct invoke_tee_response *call,
			struct invoke_tee_response *last_call)
{
	int r = 0, picked_cpu = -1;

	s64 tee_task_start, tee_task_current;

	struct tee_task task;
	init_tee_task(&task, ptee, call, last_call);

	tee_task_start = ktime_to_us(ktime_get());

	while (picked_cpu < 0) {
		int candidate_cpu;

		cpus_read_lock();
		picked_cpu = find_matched_cpu(ctl, aff);

		spin_lock(&ctl->task_lock);
		if (picked_cpu >= 0)
			lock_cpu(ctl, picked_cpu);
		spin_unlock(&ctl->task_lock);

		cpus_read_unlock();

		if (picked_cpu >= 0) {
			if (WARN_ON(!queue_work_on(picked_cpu, ctl->wq, &task.work))) {
				r = -1;
				goto out;
			}
			r = 0;
		} else {
			tee_task_current = ktime_to_us(ktime_get());
			if (tee_task_current - tee_task_start >= tee_task_timeout_us) {
				pr_warn("submit tee task to target cpu timeout\n");
				break;
			}

			candidate_cpu = aff->ops->get_candidate_cpu(aff->priv);
			if (candidate_cpu < 0 || candidate_cpu >= nr_cpu_ids ||
			    !cpu_possible(candidate_cpu)) {
				pr_warn("no such cpu: %d\n", candidate_cpu);
				break;
			}

			r = add_cpu(candidate_cpu);
			if (r != 0) {
				pr_warn("cpu_on(%d) failed with ret: %d\n",
					candidate_cpu, r);
			}
		}
	}

	if (picked_cpu < 0) {
		destroy_work_on_stack(&task.work);
		return -1;
	}

	flush_work(&task.work);

out:
	spin_lock(&ctl->task_lock);
	unlock_cpu(ctl, picked_cpu);
	spin_unlock(&ctl->task_lock);
	destroy_work_on_stack(&task.work);
	return r;
}

static bool tee_bind_cpu_request_need_bind_cpu(void *priv)
{
	(void) priv;
	return true;
}

static bool tee_bind_cpu_request_match_cpu(void *priv, int cpu)
{
	uint32_t cpumask = ((uint32_t) (unsigned long) priv);

	return !!(cpumask & (1U << cpu));
}

static int tee_bind_cpu_request_get_candidate_cpu(void *priv)
{
	uint32_t cpumask = ((uint32_t) (unsigned long) priv);

	if (cpumask == 0)
		return -1;

	return __builtin_ffs(cpumask) - 1;
}

const struct tee_task_cpu_affinity_operations tee_bind_cpu_request_operations = {
	.need_bind_cpu = tee_bind_cpu_request_need_bind_cpu,
	.match_cpu = tee_bind_cpu_request_match_cpu,
	.get_candidate_cpu = tee_bind_cpu_request_get_candidate_cpu,
};

static void update_tee_task_affinity(struct tee_task_cpu_affinity *aff, uint32_t cpu_mask)
{
	aff->ops = &tee_bind_cpu_request_operations;
	aff->priv = (void *) ((unsigned long) cpu_mask);
}

static void restore_call(struct invoke_tee_response *call,
						struct invoke_tee_response *last_call)
{
	call->a0 = last_call->a0;
	call->a1 = last_call->a1;
}

static void submit_tee_task(struct tee_tz *ptee, struct tee_task_ctl *ctl,
			struct tee_task_cpu_affinity *aff,
			struct invoke_tee_response *call)
{
	int r;
	struct invoke_tee_response last_call;
	unsigned long cmd_id = call->a0;

	for (;;) {
		r = aff->ops->need_bind_cpu(aff->priv) ?
			post_tee_task(ptee, ctl, aff, call, &last_call) : -1;
		if (r < 0)
			do_smc(ptee, ctl, call, &last_call);

		if (call->a0 == TEESMC_RETURN_TKCORE_RPC_BIND_CPU) {
			update_tee_task_affinity(aff, (uint32_t) call->a1);
			call->a0 = rpc_ret_by_cmd_id(cmd_id);
			call->a1 = 0;
		} else if (call->a0 == TEESMC_RETURN_EAFFINITY) {
			update_tee_task_affinity(aff, (uint32_t) call->a1);
			restore_call(call, &last_call);
		} else {
			break;
		}
	}
}

static int platform_bl_init(struct tee_task_ctl *ctl)
{
	int r;

	nr_cpus = num_possible_cpus();
	if (nr_cpus > NR_CPUS) {
		pr_err("nr_cpus %d exceeds NR_CPUS %d\n", nr_cpus, NR_CPUS);
		return -1;
	}

	ctl->tasks = (int *) kzalloc(nr_cpus * sizeof(int), GFP_KERNEL);
	if (ctl->tasks == NULL) {
		return -ENOMEM;
	}

	spin_lock_init(&ctl->task_lock);

	ctl->wq = alloc_workqueue("tee_work", WQ_PERCPU | WQ_CPU_INTENSIVE, 0);
	if (ctl->wq == NULL) {
		pr_err("bad alloc tee_work wq\n");
		r = -ENOMEM;
		goto err;
	}

	r = cpuhp_setup_state(CPUHP_AP_ONLINE_DYN,
		"tee/tkcore_tzdrv:cpu_listener",
		NULL, tee_cpu_prepare_down);
	if (r < 0)
		goto err;

	ctl->tkcore_cpuhp_state = r;
	return 0;

err:
	if (ctl->tasks) {
		kfree(ctl->tasks);
		ctl->tasks = NULL;
	}

	if (ctl->wq) {
		destroy_workqueue(ctl->wq);
		ctl->wq = NULL;
	}

	return r;
}

static void platform_bl_deinit(struct tee_task_ctl *ctl)
{
	cpuhp_remove_state(ctl->tkcore_cpuhp_state);

	destroy_workqueue(ctl->wq);
	ctl->wq = NULL;

	kfree(ctl->tasks);
	ctl->tasks = NULL;
}

static void waiters_enqueue(struct tee_task_ctl *ctl)
{
	atomic_inc(&ctl->nr_waiting_cmds);
	if (!wait_for_completion_timeout(&ctl->smc_comp, HZ))
		atomic_dec_if_positive(&ctl->nr_waiting_cmds);
}

static void waiters_dequeue(struct tee_task_ctl *ctl)
{
	if (atomic_dec_if_positive(&ctl->nr_waiting_cmds) >= 0)
		complete(&ctl->smc_comp);
}

/*
 * Returns with TEESMC_RETURN_ETHREAD_LIMIT when the TEE had no thread for the
 * call for a while and @may_give_up is set.
 */
void run_tee_task(struct tee_tz *ptee,
				struct invoke_tee_response *tee_req_resp,
				struct tee_task_cpu_affinity *aff,
				bool may_give_up)
{
	/* NOTE!!! we remove the e_lock_teez(ptee) here !!!! */
	const struct invoke_tee_response req = *tee_req_resp;
	unsigned long deadline = jiffies + 3 * HZ;

	for (;;) {
		submit_tee_task(ptee, &tee_task_ctl, aff, tee_req_resp);
		if (tee_req_resp->a0 == TEESMC_RETURN_ETHREAD_LIMIT) {
			/* Not started, so nothing in the TEE waits for us */
			if (may_give_up && time_after_eq(jiffies, deadline))
				break;
			waiters_enqueue(&tee_task_ctl);
			*tee_req_resp = req;
		} else {
			if (!TEESMC_RETURN_IS_RPC(tee_req_resp->a0))
				waiters_dequeue(&tee_task_ctl);
			break;
		}
	}
}

int tee_init_task(void)
{
	struct tee_task_ctl *ctl = &tee_task_ctl;

	mutex_init(&ctl->g_lock);

	atomic_set(&ctl->nr_waiting_cmds, 0);
	init_completion(&ctl->smc_comp);

	ctl->max_smc_time = 0LL;
	ctl->max_task_time = 0LL;

	return platform_bl_init(ctl);
}

void tee_exit_task(void)
{
	struct tee_task_ctl *ctl = &tee_task_ctl;

	platform_bl_deinit(ctl);
}
