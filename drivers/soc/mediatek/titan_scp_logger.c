// SPDX-License-Identifier: GPL-2.0-only
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include "titan_scp_logger.h"

#define LOG_MAGIC 0x504c5402
#define LOG_DATA 32
#define LOG_CAPACITY SZ_1M
#define MAX_LINE 192

static const u32 log_header[] = { LOG_MAGIC, 24, 0, 24, LOG_DATA, LOG_CAPACITY, 0, 0 };
static char filtered[SZ_16K];
static struct debugfs_blob_wrapper snapshot = { .data = filtered };

bool titan_log_layout_valid(const u32 *layout)
{
	u32 offsets[] = { TITAN_LOG_SLOT, layout[0], layout[1], layout[2] };
	u32 lengths[] = { 4, layout[3], 4, 4 };
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		if (offsets[i] < 0x800 || offsets[i] > SZ_1M - 4 || !IS_ALIGNED(offsets[i], 4) ||
		    !lengths[i] || lengths[i] > SZ_1M - offsets[i])
			return false;
		for (j = 0; j < i; j++)
			if (offsets[i] < offsets[j] + lengths[j] &&
			    offsets[j] < offsets[i] + lengths[i])
				return false;
	}
	return true;
}

static bool sensor_line(char *line)
{
	static const char * const terms[] = {
		"stk3", "sensortek", "alsps", "als_ps", "als/ps", "als ", "als_",
		"proxim", "ps_init", "sensor", "sh5001", "st480", "gmp102", "i2c", "i3c",
	};
	char lower[MAX_LINE];
	unsigned int i;

	for (i = 0; line[i]; i++)
		lower[i] = tolower(line[i]);
	lower[i] = 0;
	for (i = 0; i < ARRAY_SIZE(terms); i++)
		if (strstr(lower, terms[i]))
			return true;
	return false;
}

static size_t filter_snapshot(const u8 *data, u32 count)
{
	char line[MAX_LINE];
	u32 i, len = 0;
	size_t used = 0;

	for (i = 0; i <= count && used < sizeof(filtered) - 1; i++) {
		u8 c = i == count ? 0 : data[i];

		if (c >= 32 && c <= 126 && len < sizeof(line) - 1) {
			line[len++] = c;
			continue;
		}
		line[len] = 0;
		if (len && sensor_line(line))
			used += scnprintf(filtered + used, sizeof(filtered) - used, "%s\n", line);
		len = 0;
	}
	return used;
}

static bool valid_header(void __iomem *mem)
{
	unsigned int i;

	for (i = 0; i < 6; i++)
		if (readl(mem + i * 4) != (i == 2 ? 1 : log_header[i]))
			return false;
	return true;
}

static void snapshot_work(struct work_struct *work)
{
	struct titan_logger *log =
		container_of(to_delayed_work(work), struct titan_logger, snapshot);
	void __iomem *mem = log->dram;
	u32 rp, wp, count, first, after;
	u8 *data;

	if (!valid_header(mem))
		goto invalid;
	rp = readl(mem + 24);
	wp = readl(mem + 28);
	if (rp >= LOG_CAPACITY || wp >= LOG_CAPACITY)
		goto invalid;
	count = (wp + LOG_CAPACITY - rp) % LOG_CAPACITY;
	first = min(count, LOG_CAPACITY - rp);
	data = kvmalloc(count ?: 1, GFP_KERNEL);
	if (!data) {
		pr_err("titan_scp: cannot allocate startup snapshot\n");
		return;
	}
	/* Do not copy the ring before the head/tail were checked. */
	rmb();
	memcpy_fromio(data, mem + LOG_DATA + rp, first);
	if (count > first)
		memcpy_fromio(data + first, mem + LOG_DATA, count - first);
	/* Re-check the tail after the copy; the firmware may have raced. */
	rmb();
	after = readl(mem + 28);
	if (!valid_header(mem) || rp != readl(mem + 24) || after >= LOG_CAPACITY ||
	    (after + LOG_CAPACITY - rp) % LOG_CAPACITY < count) {
		kvfree(data);
		goto invalid;
	}
	snapshot.size = filter_snapshot(data, count);
	kvfree(data);
	if (IS_ERR_OR_NULL(debugfs_create_blob("titan_scp_boot", 0400, NULL, &snapshot))) {
		pr_err("titan_scp: startup debugfs unavailable\n");
		return;
	}
	pr_debug("titan_scp: startup log %u bytes, %lu filtered bytes\n", count, snapshot.size);
	return;
invalid:
	pr_err("titan_scp: rejected invalid or overwritten startup log\n");
}

int titan_log_prepare(struct titan_logger *log, void __iomem *tcm, phys_addr_t base, u32 size)
{
	unsigned int i;

	if (!tcm || base != TITAN_LOG_BASE || size != TITAN_LOG_SIZE ||
	    LOG_DATA + LOG_CAPACITY >= size || !titan_log_layout_valid(log->layout))
		return -EINVAL;
	log->dram = ioremap_wc(base, size);
	if (!log->dram)
		return -ENOMEM;
	log->tcm = tcm;
	INIT_DELAYED_WORK(&log->snapshot, snapshot_work);
	for (i = 0; i < ARRAY_SIZE(log_header); i++)
		writel(log_header[i], log->dram + i * 4);
	/* The header must be complete before the firmware starts writing. */
	wmb();
	return 0;
}
