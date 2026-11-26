// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6878 tinysys mailbox: the doorbell pair between the application
 * processor and the SSPM, the power management microcontroller that runs the
 * SCMI platform firmware.
 *
 * Two channels, each a register block of its own with the interrupt set
 * word at 0x0 (write 1: ring the firmware; it reads back 1 until the firmware
 * has taken the message) and the clear word at 0x4 (reads 1 when the
 * firmware rang us; write 1 to acknowledge). The SCMI payload lives in the
 * shared SRAM named by the "shmem" phandles of the SCMI node, not here.
 *
 * Based on the MediaTek downstream driver drivers/mailbox/mtk-mbox-mailbox.c
 * (Copyright (C) 2021 MediaTek Inc., GPL-2.0) of kernel_device_modules-6.1,
 * without its time stamps in the shared memory and without the secure clear
 * (the factory device tree of the Titan 2 does not ask for it).
 *
 * Copyright (c) 2026 serlk <22211586+Serlk@users.noreply.github.com>
 */

#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mailbox_controller.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define TINYSYS_MBOX_INTR_SET	0x0
#define TINYSYS_MBOX_INTR_CLR	0x4

#define TINYSYS_MBOX_CHANS	2

struct mtk_tinysys_mbox_chan {
	void __iomem *reg;
	int irq;
};

struct mtk_tinysys_mbox {
	struct device *dev;
	struct mtk_tinysys_mbox_chan ch[TINYSYS_MBOX_CHANS];
	struct mbox_chan chans[TINYSYS_MBOX_CHANS];
	struct mbox_controller mbox;
};

static irqreturn_t mtk_tinysys_mbox_isr(int irq, void *data)
{
	struct mbox_chan *chan = data;
	struct mtk_tinysys_mbox_chan *mc = chan->con_priv;
	u32 val;

	val = readl_relaxed(mc->reg + TINYSYS_MBOX_INTR_CLR);
	if (!val)
		return IRQ_NONE;

	writel_relaxed(1, mc->reg + TINYSYS_MBOX_INTR_CLR);
	mbox_chan_received_data(chan, &val);
	return IRQ_HANDLED;
}

static int mtk_tinysys_mbox_send_data(struct mbox_chan *chan, void *data)
{
	struct mtk_tinysys_mbox_chan *mc = chan->con_priv;

	/* the message is already in the shared memory: ring the firmware */
	writel(1, mc->reg + TINYSYS_MBOX_INTR_SET);
	return 0;
}

static bool mtk_tinysys_mbox_last_tx_done(struct mbox_chan *chan)
{
	struct mtk_tinysys_mbox_chan *mc = chan->con_priv;

	return !readl_relaxed(mc->reg + TINYSYS_MBOX_INTR_SET);
}

static int mtk_tinysys_mbox_startup(struct mbox_chan *chan)
{
	struct mtk_tinysys_mbox_chan *mc = chan->con_priv;

	/* SCMI traffic goes on through the late suspend and early resume */
	return request_irq(mc->irq, mtk_tinysys_mbox_isr, IRQF_NO_SUSPEND,
			   "mtk-tinysys-mbox", chan);
}

static void mtk_tinysys_mbox_shutdown(struct mbox_chan *chan)
{
	struct mtk_tinysys_mbox_chan *mc = chan->con_priv;

	free_irq(mc->irq, chan);
}

static const struct mbox_chan_ops mtk_tinysys_mbox_ops = {
	.send_data = mtk_tinysys_mbox_send_data,
	.startup = mtk_tinysys_mbox_startup,
	.shutdown = mtk_tinysys_mbox_shutdown,
	.last_tx_done = mtk_tinysys_mbox_last_tx_done,
};

static int mtk_tinysys_mbox_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_tinysys_mbox *mb;
	unsigned int i;

	mb = devm_kzalloc(dev, sizeof(*mb), GFP_KERNEL);
	if (!mb)
		return -ENOMEM;
	mb->dev = dev;

	for (i = 0; i < TINYSYS_MBOX_CHANS; i++) {
		mb->ch[i].reg = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(mb->ch[i].reg))
			return PTR_ERR(mb->ch[i].reg);
		mb->ch[i].irq = platform_get_irq(pdev, i);
		if (mb->ch[i].irq < 0)
			return mb->ch[i].irq;
		mb->chans[i].con_priv = &mb->ch[i];
	}

	mb->mbox.dev = dev;
	mb->mbox.chans = mb->chans;
	mb->mbox.num_chans = TINYSYS_MBOX_CHANS;
	mb->mbox.ops = &mtk_tinysys_mbox_ops;
	mb->mbox.txdone_irq = false;
	mb->mbox.txdone_poll = true;
	mb->mbox.txpoll_period = 1;

	return devm_mbox_controller_register(dev, &mb->mbox);
}

static const struct of_device_id mtk_tinysys_mbox_of_match[] = {
	{ .compatible = "mediatek,mt6878-tinysys-mbox" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_tinysys_mbox_of_match);

static struct platform_driver mtk_tinysys_mbox_driver = {
	.probe = mtk_tinysys_mbox_probe,
	.driver = {
		.name = "mtk-tinysys-mbox",
		.of_match_table = mtk_tinysys_mbox_of_match,
	},
};
module_platform_driver(mtk_tinysys_mbox_driver);

MODULE_DESCRIPTION("MediaTek MT6878 tinysys (SSPM) mailbox driver");
MODULE_LICENSE("GPL");
