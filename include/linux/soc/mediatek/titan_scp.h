/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_MEDIATEK_TITAN_SCP_H
#define _LINUX_SOC_MEDIATEK_TITAN_SCP_H

#include <linux/notifier.h>
#include <linux/types.h>

struct titan_scp_message {
	u32 words;
	u32 data[7];
};

int titan_scp_register(struct notifier_block *nb);
int titan_scp_unregister(struct notifier_block *nb);
int titan_scp_send(unsigned int channel, const u32 *data, unsigned int words);
int titan_scp_sensor_region(unsigned int id, phys_addr_t *base, size_t *size);

#endif
