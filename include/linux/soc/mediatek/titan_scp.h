/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_MEDIATEK_TITAN_SCP_H
#define _LINUX_SOC_MEDIATEK_TITAN_SCP_H

#include <linux/notifier.h>
#include <linux/types.h>

struct titan_scp_message {
	u32 words;
	u32 data[7];
};

enum titan_transport_state {
	TITAN_UNCLAIMED, TITAN_CLAIMED, TITAN_ACTIVE, TITAN_FAILED,
};

enum titan_transport_state titan_scp_transport_state(void);
int titan_scp_claim(struct notifier_block *nb);
int titan_scp_activate(struct notifier_block *nb);
void titan_scp_fail(struct notifier_block *nb);
int titan_scp_register(struct notifier_block *nb);
int titan_scp_unregister(struct notifier_block *nb);
int titan_scp_send(unsigned int channel, const u32 *data, unsigned int words);
int titan_scp_sensor_region(unsigned int id, phys_addr_t *base, size_t *size);

#endif
