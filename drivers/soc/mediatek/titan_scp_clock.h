/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TITAN_SCP_CLOCK_H
#define TITAN_SCP_CLOCK_H

#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/of.h>

static inline int titan_scp_smc(u32 service, u32 op, u32 arg)
{
	struct arm_smccc_res result;

	arm_smccc_smc(service, op, arg, 0, 0, 0, 0, 0, &result);
	if (!result.a0)
		return 0;
	pr_err("titan_scp: SMC %#x op %u returned %#lx\n", service, op, result.a0);
	return -EIO;
}

struct titan_scp_clock {
	void __iomem *vlp;
	struct clk *parent;
	u32 config[3];
	u16 trim;
};

int titan_scp_clock_init(struct titan_scp_clock *clock, struct device_node *scp);
int titan_scp_clock_enable(struct titan_scp_clock *clock);
void titan_scp_clock_disable(struct titan_scp_clock *clock);

#endif
