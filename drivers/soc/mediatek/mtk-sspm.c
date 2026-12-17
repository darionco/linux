// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6878 SSPM: the application processor's side of the power
 * management microcontroller that runs the SCMI platform firmware.
 *
 * The SSPM firmware is loaded and started by the boot loader and talks
 * SCMI over the tinysys mailbox. The downstream kernel adds three things
 * from the application processor, all through the tinysys vendor protocol
 * (0x80) and the shared mailbox SRAM:
 *
 *  - the platform init: a header (magic, size, memory size) at the start
 *    and a magic at the end of the reserved memory shared with the SSPM,
 *    then PLT_INIT with that memory's address and size on the platform
 *    feature (the firmware puts its log there),
 *  - an "alive" request on the same feature (the downstream sysfs check),
 *  - the time base (arch timer tick and sched_clock at the same instant)
 *    in the shared mailbox SRAM, refreshed before the counters wrap and
 *    written with a "frozen" mark when the system suspends, unfrozen after
 *    the resume.
 *
 * Based on the MediaTek downstream driver drivers/misc/mediatek/sspm/v3
 * (sspm_helper.c, sspm_plt.c, sspm_reservedmem.c, sspm_timesync.c,
 * Copyright (C) 2011-2021 MediaTek Inc., GPL-2.0) of
 * kernel_device_modules-6.1, without the log reader.
 *
 * Copyright (c) 2026 serlk <22211586+Serlk@users.noreply.github.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/pm.h>
#include <linux/sched/clock.h>
#include <linux/scmi_protocol.h>
#include <linux/soc/mediatek/mtk-scmi-tinysys.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <clocksource/arm_arch_timer.h>

static bool alive = true;
module_param(alive, bool, 0444);
MODULE_PARM_DESC(alive,
		 "Ask the firmware whether it is alive after boot, as the downstream sysfs check does (default: yes)");

static bool plt_init = true;
module_param(plt_init, bool, 0444);
MODULE_PARM_DESC(plt_init,
		 "Send the platform init with the shared reserved memory, as the downstream kernel does (default: yes)");

static bool timesync = true;
module_param(timesync, bool, 0444);
MODULE_PARM_DESC(timesync,
		 "Give the firmware the arch timer / sched_clock base, frozen for a system sleep, as the downstream kernel does (default: yes)");

static unsigned int plt_feature = 7;
module_param(plt_feature, uint, 0444);
MODULE_PARM_DESC(plt_feature,
		 "Feature id of the platform service when the protocol node has no mediatek,scmi-plt (default 7, the factory device tree value)");

/* platform feature commands */
#define SSPM_PLT_INIT		0x504C5401
#define SSPM_PLT_ALIVE		0xDEAD

/* the header the firmware expects at the start of the shared memory */
#define SSPM_PLT_MAGIC		0x0
#define SSPM_PLT_SIZE		0x4
#define SSPM_PLT_MEM_SZ		0x8
#define SSPM_PLT_HDR_LEN	0xc

/* the time base words in the shared mailbox SRAM ("mbox_share") */
#define SSPM_TS_BASE		(20 * 4)
#define SSPM_TS_TICK_H		(SSPM_TS_BASE + 0x0)
#define SSPM_TS_TICK_L		(SSPM_TS_BASE + 0x4)
#define SSPM_TS_TS_H		(SSPM_TS_BASE + 0x8)
#define SSPM_TS_TS_L		(SSPM_TS_BASE + 0xc)

#define TS_HDR_FREEZE		BIT(31)
#define TS_HDR_VERSION		GENMASK(30, 28)

/* the downstream refresh period */
#define TS_REFRESH_MS		(4000 * MSEC_PER_SEC)

struct mtk_sspm {
	struct device *dev;
	struct scmi_protocol_handle *ph;
	const struct scmi_mtk_tinysys_proto_ops *ops;
	void __iomem *mbox_share;
	u32 feature;
	struct device_node *np;
	struct delayed_work init_work;
	struct delayed_work ts_work;
	spinlock_t ts_lock;		/* the four time base words */
	u8 ts_version;
	bool ts_on;
};

static void mtk_sspm_alive(struct mtk_sspm *s)
{
	int ret;

	ret = s->ops->common_set(s->ph, s->feature, SSPM_PLT_ALIVE, 0, 0, 0, 0);
	dev_info(s->dev, "firmware %s (alive query on feature %u, ret %d)\n",
		 ret ? "did not answer" : "alive", s->feature, ret);
}

static int mtk_sspm_plt_init(struct mtk_sspm *s, struct device_node *np)
{
	struct device_node *rnp;
	struct reserved_mem *rmem;
	void __iomem *mem;
	int ret;

	/*
	 * The carveout is added to /reserved-memory by the boot loader, so
	 * a board file cannot carry a phandle to it: without memory-region,
	 * find it by its compatible in the live tree.
	 */
	rnp = of_parse_phandle(np, "memory-region", 0);
	if (!rnp)
		rnp = of_find_compatible_node(NULL, NULL,
					      "mediatek,sspm_ap-shared");
	rmem = rnp ? of_reserved_mem_lookup(rnp) : NULL;
	of_node_put(rnp);
	if (!rmem) {
		dev_warn(s->dev, "no shared reserved memory: platform init not sent\n");
		return -ENODEV;
	}
	if (upper_32_bits(rmem->base) || upper_32_bits(rmem->size) ||
	    rmem->size < SSPM_PLT_HDR_LEN + 4) {
		dev_warn(s->dev, "memory-region %pa+%pa is not usable: platform init not sent\n",
			 &rmem->base, &rmem->size);
		return -EINVAL;
	}

	mem = devm_ioremap_wc(s->dev, rmem->base, rmem->size);
	if (!mem)
		return -ENOMEM;

	memset_io(mem, 0, SSPM_PLT_HDR_LEN);
	writel(SSPM_PLT_INIT, mem + SSPM_PLT_MAGIC);
	writel(SSPM_PLT_HDR_LEN, mem + SSPM_PLT_SIZE);
	writel(lower_32_bits(rmem->size), mem + SSPM_PLT_MEM_SZ);
	writel(SSPM_PLT_INIT, mem + rmem->size - 4);

	ret = s->ops->common_set(s->ph, s->feature, SSPM_PLT_INIT,
				 lower_32_bits(rmem->base), lower_32_bits(rmem->size),
				 0, 0);
	dev_info(s->dev, "platform init %s: feature %u, shared memory %pa+%pa, ret %d\n",
		 ret ? "refused" : "accepted", s->feature, &rmem->base, &rmem->size,
		 ret);
	return ret;
}

/* ---- time base ---------------------------------------------------------- */

static void mtk_sspm_ts_write(struct mtk_sspm *s, unsigned int off, u32 val)
{
	writel(val, s->mbox_share + off);
	/* the firmware reads the words in this order */
	mb();
}

static void mtk_sspm_ts_sync(struct mtk_sspm *s, bool freeze, const char *why)
{
	unsigned long flags;
	u64 tick, ts;
	u32 hdr;

	spin_lock_irqsave(&s->ts_lock, flags);
	tick = arch_timer_read_counter();
	ts = sched_clock();
	s->ts_version = (s->ts_version + 1) & 7;
	hdr = FIELD_PREP(TS_HDR_VERSION, s->ts_version) |
	      (freeze ? TS_HDR_FREEZE : 0);
	mtk_sspm_ts_write(s, SSPM_TS_TICK_H, upper_32_bits(tick) | hdr);
	mtk_sspm_ts_write(s, SSPM_TS_TICK_L, lower_32_bits(tick));
	mtk_sspm_ts_write(s, SSPM_TS_TS_L, lower_32_bits(ts));
	mtk_sspm_ts_write(s, SSPM_TS_TS_H, upper_32_bits(ts) | hdr);
	spin_unlock_irqrestore(&s->ts_lock, flags);

	dev_info(s->dev, "time base %s: tick %#llx, %llu ns, version %u%s\n",
		 why, tick, ts, s->ts_version, freeze ? ", frozen" : "");
}

static void mtk_sspm_ts_work(struct work_struct *work)
{
	struct mtk_sspm *s = container_of(to_delayed_work(work), struct mtk_sspm,
					  ts_work);

	mtk_sspm_ts_sync(s, false, "refreshed");
	schedule_delayed_work(&s->ts_work, msecs_to_jiffies(TS_REFRESH_MS));
}

/* ---- system sleep ------------------------------------------------------- */

static int mtk_sspm_suspend(struct device *dev)
{
	struct mtk_sspm *s = dev_get_drvdata(dev);

	if (s->ts_on) {
		cancel_delayed_work_sync(&s->ts_work);
		mtk_sspm_ts_sync(s, true, "frozen for the sleep");
	}
	return 0;
}

static int mtk_sspm_resume(struct device *dev)
{
	struct mtk_sspm *s = dev_get_drvdata(dev);

	if (s->ts_on) {
		mtk_sspm_ts_sync(s, false, "after the sleep");
		schedule_delayed_work(&s->ts_work, msecs_to_jiffies(TS_REFRESH_MS));
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_sspm_pm_ops, mtk_sspm_suspend, mtk_sspm_resume);

/* ---- probe -------------------------------------------------------------- */

static void mtk_sspm_init_work(struct work_struct *work)
{
	struct mtk_sspm *s = container_of(to_delayed_work(work), struct mtk_sspm, init_work);
	struct device *dev = s->dev;

	if (system_state != SYSTEM_RUNNING) {
		queue_delayed_work(system_freezable_wq, &s->init_work, HZ);
		return;
	}

	if (alive)
		mtk_sspm_alive(s);
	if (plt_init)
		mtk_sspm_plt_init(s, s->np);
	if (timesync && s->mbox_share) {
		s->ts_on = true;
		mtk_sspm_ts_sync(s, false, "set after boot");
		schedule_delayed_work(&s->ts_work, msecs_to_jiffies(TS_REFRESH_MS));
	} else if (timesync) {
		dev_warn(dev, "no mbox_share register block: time base not written\n");
	}

	dev_info(dev, "platform feature %u; alive query %s, platform init %s, time base %s\n",
		 s->feature, alive ? "sent" : "off", plt_init ? "sent" : "off",
		 s->ts_on ? "on" : "off");
}

static int mtk_sspm_probe(struct scmi_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct device_node *np;
	struct mtk_sspm *s;
	int idx;

	if (!sdev->handle)
		return -ENODEV;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	spin_lock_init(&s->ts_lock);
	INIT_DELAYED_WORK(&s->ts_work, mtk_sspm_ts_work);

	s->ops = sdev->handle->devm_protocol_get(sdev, SCMI_PROTOCOL_MTK_TINYSYS,
						 &s->ph);
	if (IS_ERR(s->ops))
		return PTR_ERR(s->ops);

	/* the SSPM itself: the shared mailbox SRAM and the reserved memory */
	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6878-sspm");
	if (!np)
		return dev_err_probe(dev, -ENODEV, "no mediatek,mt6878-sspm node\n");
	if (!of_device_is_available(np)) {
		of_node_put(np);
		return dev_err_probe(dev, -ENODEV, "the mediatek,mt6878-sspm node is disabled\n");
	}

	s->feature = plt_feature;
	of_property_read_u32(dev->of_node, "mediatek,scmi-plt", &s->feature);

	idx = of_property_match_string(np, "reg-names", "mbox_share");
	if (idx >= 0) {
		s->mbox_share = devm_of_iomap(dev, np, idx, NULL);
		if (IS_ERR(s->mbox_share)) {
			of_node_put(np);
			return PTR_ERR(s->mbox_share);
		}
	}
	dev_set_drvdata(dev, s);

	s->np = np;
	INIT_DELAYED_WORK(&s->init_work, mtk_sspm_init_work);
	queue_delayed_work(system_freezable_wq, &s->init_work, 20 * HZ);
	return 0;
}

static void mtk_sspm_remove(struct scmi_device *sdev)
{
	struct mtk_sspm *s = dev_get_drvdata(&sdev->dev);

	cancel_delayed_work_sync(&s->init_work);
	cancel_delayed_work_sync(&s->ts_work);
	of_node_put(s->np);
}

static const struct scmi_device_id mtk_sspm_id_table[] = {
	{ SCMI_PROTOCOL_MTK_TINYSYS, "mtk-sspm" },
	{ },
};
MODULE_DEVICE_TABLE(scmi, mtk_sspm_id_table);

static struct scmi_driver mtk_sspm_driver = {
	.name = "mtk-sspm",
	.probe = mtk_sspm_probe,
	.remove = mtk_sspm_remove,
	.id_table = mtk_sspm_id_table,
	.driver = {
		.pm = pm_sleep_ptr(&mtk_sspm_pm_ops),
	},
};
module_scmi_driver(mtk_sspm_driver);

MODULE_DESCRIPTION("MediaTek MT6878 SSPM platform client");
MODULE_LICENSE("GPL");
