/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TITAN_SCP_LOGGER_H
#define TITAN_SCP_LOGGER_H

#include <linux/types.h>
#include <linux/workqueue.h>

#define TITAN_LOG_INIT 0x4c4f4701
#define TITAN_LOG_SLOT 0xe020c
#define TITAN_LOG_BASE 0x8f1ca700
#define TITAN_LOG_SIZE 0x180000

struct titan_logger {
	struct delayed_work snapshot;
	void __iomem *tcm;
	void __iomem *dram;
	u32 layout[4];
	bool captured;
	bool pending;
	bool sent;
};

bool titan_log_layout_valid(const u32 *layout);
int titan_log_prepare(struct titan_logger *log, void __iomem *tcm, phys_addr_t base, u32 size);

#endif
