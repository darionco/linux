// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014 MediaTek Inc.
 * Author: James Liao <jamesjj.liao@mediatek.com>
 */

#include <linux/arm-smccc.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/reset-controller.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mtk-mmsys.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#include "mtk-mmsys.h"
#include "mt6878-mmsys.h"
#include "mt8167-mmsys.h"
#include "mt8173-mmsys.h"
#include "mt8183-mmsys.h"
#include "mt8186-mmsys.h"
#include "mt8188-mmsys.h"
#include "mt8192-mmsys.h"
#include "mt8195-mmsys.h"
#include "mt8365-mmsys.h"

#define MMSYS_SW_RESET_PER_REG 32

/*
 * MT6878: SiP calls of the MediaTek CMDQ driver. DEVAPC_DISABLE is what the
 * downstream kernel issues at every MM_INFRA power on; ENABLE_DISP_VA asks
 * the secure firmware for its DISP_VA program, see mtk_mmsys_disp_va().
 */
#define MTK_MMSYS_SIP_CMDQ_CONTROL	MTK_SIP_SMC_CMD(0x518)
#define MTK_MMSYS_SIP_ENABLE_DISP_VA	1
#define MTK_MMSYS_SIP_DEVAPC_DISABLE	7

/* GCE registers, as the MediaTek GCE driver uses them */
#define GCE_SYNC_TOKEN_ID		0x60
#define GCE_SYNC_TOKEN_VAL		0x64
#define GCE_SYNC_TOKEN_UPD		0x68
#define GCE_SYNC_TOKEN_SET		BIT(16)
#define GCE_GCTL_VALUE			0x48
#define GCE_GCTL_APSRC			0x20002
#define GCE_MAP_SIZE			SZ_16K

/*
 * MT6878, mmsys nodes with "mediatek,disp-va-iommu" only: the power-up steps
 * the hardware expects before the boot loader path is written back after a
 * power cycle of the DISP domain. The secure firmware's DISP_VA program is
 * what opens the mmsys config (0x0fc, the crossbars 0xc08..0xe48) to
 * non-secure writes again. It also sets SMI_LARB_SEC_CON bit 0 of six display
 * larb ports, which turns translation on for them, so it must never run for a
 * display that reads physical addresses. Its GCE-D secure thread fetches the
 * program by IOVA through the secure bank of the display IOMMU
 * ("mediatek,secure-bank"), which the firmware sets up only on request.
 *
 * GCE-D keeps its clocks after a run: gating it with DIS0 on can leave a GCE
 * access into DIS0 that the bus protection of the next DIS0 power-off waits
 * for without end.
 */

/*
 * A run tries the handshake up to this many times, 1 ms apart, each time
 * with the secure bank init first and up to 20 ms for the end token: the
 * program is idempotent, and a secure thread still waiting for the start
 * token of an earlier try only runs it once more
 */
#define MTK_MMSYS_VA_ATTEMPTS		3
#define MTK_MMSYS_VA_GAP_US		1000
#define MTK_MMSYS_VA_TIMEOUT_US		20000

/* the display IOMMU secure bank init: type 0 (MM), id 0 (DISP), bank 4, cmd 0 */
#define MTK_MMSYS_IOMMU_SEC_BANK4_INIT	0x400

#define SPM_PWR_CON_ACKS		GENMASK(31, 30)

#define MMINFRA_CG_CON0			0x100
#define MMINFRA_CG_CLR0			0x108
#define MMINFRA_CG_CON1			0x110
#define MMINFRA_CG_CLR1			0x118
#define MMINFRA_CG0_GCE			(BIT(0) | BIT(1))
#define MMINFRA_CG1_GCE26M		BIT(17)

static const struct mtk_mmsys_driver_data mt2701_mmsys_driver_data = {
	.clk_driver = "clk-mt2701-mm",
	.routes = mmsys_default_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_default_routing_table),
};

static const struct mtk_mmsys_driver_data mt2712_mmsys_driver_data = {
	.clk_driver = "clk-mt2712-mm",
	.routes = mmsys_default_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_default_routing_table),
};

static const struct mtk_mmsys_driver_data mt6779_mmsys_driver_data = {
	.clk_driver = "clk-mt6779-mm",
};

static const struct mtk_mmsys_driver_data mt6795_mmsys_driver_data = {
	.clk_driver = "clk-mt6795-mm",
	.routes = mt8173_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8173_mmsys_routing_table),
	.sw0_rst_offset = MT8183_MMSYS_SW0_RST_B,
	.num_resets = 64,
};

/*
 * No routes: the display path is the one the boot loader programmed
 * (OVL0_2L cascaded through OVL1_2L and OVL2_2L, then the picture quality
 * engines in the state it left them, into DSI0). Its registers are read at
 * probe and written back when the DISP domain has been powered down.
 */
static const struct mtk_mmsys_driver_data mt6878_mmsys_driver_data = {
	.clk_driver = "clk-mt6878-mm",
	.boot_path = &mt6878_boot_path,
};

static const struct mtk_mmsys_driver_data mt6797_mmsys_driver_data = {
	.clk_driver = "clk-mt6797-mm",
};

static const struct mtk_mmsys_driver_data mt8167_mmsys_driver_data = {
	.clk_driver = "clk-mt8167-mm",
	.routes = mt8167_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8167_mmsys_routing_table),
};

static const struct mtk_mmsys_driver_data mt8173_mmsys_driver_data = {
	.clk_driver = "clk-mt8173-mm",
	.routes = mt8173_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8173_mmsys_routing_table),
	.sw0_rst_offset = MT8183_MMSYS_SW0_RST_B,
	.num_resets = 64,
};

static const struct mtk_mmsys_driver_data mt8183_mmsys_driver_data = {
	.clk_driver = "clk-mt8183-mm",
	.routes = mmsys_mt8183_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8183_routing_table),
	.sw0_rst_offset = MT8183_MMSYS_SW0_RST_B,
	.num_resets = 32,
};

static const struct mtk_mmsys_driver_data mt8186_mmsys_driver_data = {
	.clk_driver = "clk-mt8186-mm",
	.routes = mmsys_mt8186_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8186_routing_table),
	.sw0_rst_offset = MT8186_MMSYS_SW0_RST_B,
	.num_resets = 32,
};

static const struct mtk_mmsys_driver_data mt8188_vdosys0_driver_data = {
	.clk_driver = "clk-mt8188-vdo0",
	.routes = mmsys_mt8188_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8188_routing_table),
	.sw0_rst_offset = MT8188_VDO0_SW0_RST_B,
	.rst_tb = mmsys_mt8188_vdo0_rst_tb,
	.num_resets = ARRAY_SIZE(mmsys_mt8188_vdo0_rst_tb),
};

static const struct mtk_mmsys_driver_data mt8188_vdosys1_driver_data = {
	.clk_driver = "clk-mt8188-vdo1",
	.routes = mmsys_mt8188_vdo1_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8188_vdo1_routing_table),
	.sw0_rst_offset = MT8188_VDO1_SW0_RST_B,
	.rst_tb = mmsys_mt8188_vdo1_rst_tb,
	.num_resets = ARRAY_SIZE(mmsys_mt8188_vdo1_rst_tb),
	.vsync_len = 1,
};

static const struct mtk_mmsys_driver_data mt8188_vppsys0_driver_data = {
	.clk_driver = "clk-mt8188-vpp0",
	.is_vppsys = true,
};

static const struct mtk_mmsys_driver_data mt8188_vppsys1_driver_data = {
	.clk_driver = "clk-mt8188-vpp1",
	.is_vppsys = true,
};

static const struct mtk_mmsys_driver_data mt8192_mmsys_driver_data = {
	.clk_driver = "clk-mt8192-mm",
	.routes = mmsys_mt8192_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8192_routing_table),
	.sw0_rst_offset = MT8186_MMSYS_SW0_RST_B,
	.num_resets = 32,
};

static const struct mtk_mmsys_driver_data mt8195_vdosys0_driver_data = {
	.clk_driver = "clk-mt8195-vdo0",
	.routes = mmsys_mt8195_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8195_routing_table),
};

static const struct mtk_mmsys_driver_data mt8195_vdosys1_driver_data = {
	.clk_driver = "clk-mt8195-vdo1",
	.routes = mmsys_mt8195_vdo1_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8195_vdo1_routing_table),
	.sw0_rst_offset = MT8195_VDO1_SW0_RST_B,
	.num_resets = 64,
};

static const struct mtk_mmsys_driver_data mt8195_vppsys0_driver_data = {
	.clk_driver = "clk-mt8195-vpp0",
	.is_vppsys = true,
};

static const struct mtk_mmsys_driver_data mt8195_vppsys1_driver_data = {
	.clk_driver = "clk-mt8195-vpp1",
	.is_vppsys = true,
};

static const struct mtk_mmsys_driver_data mt8365_mmsys_driver_data = {
	.clk_driver = "clk-mt8365-mm",
	.routes = mt8365_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8365_mmsys_routing_table),
};

struct mtk_mmsys_kept {
	void __iomem *regs;
	u32 *vals;
};

struct mtk_mmsys {
	void __iomem *regs;
	const struct mtk_mmsys_driver_data *data;
	/* boot loader path: clock gates and registers found at probe */
	struct mtk_mmsys_kept *kept;
	u32 boot_cg[2];
	unsigned int boot_path_restores;
	void __iomem *gce;
	void __iomem *mminfra_cfg;
	struct platform_device *clks_pdev;
	struct platform_device *drm_pdev;
	spinlock_t lock; /* protects mmsys_sw_rst_b reg */
	struct reset_controller_dev rcdev;
	struct cmdq_client_reg cmdq_base;
	/* DISP_VA program: the display IOMMU node and SPM DIS0_PWR_CON */
	struct device_node *va_iommu_np;
	void __iomem *spm_disp_pwr_con;
	/* the IOMMU node has a secure bank */
	bool va_bank;
	/* the program ran since DISP was last powered off */
	bool va_ran;
	struct notifier_block va_genpd_nb;
};

static void mtk_mmsys_update_bits(struct mtk_mmsys *mmsys, u32 offset, u32 mask, u32 val,
				  struct cmdq_pkt *cmdq_pkt)
{
	int ret;
	u32 tmp;

	if (mmsys->cmdq_base.size && cmdq_pkt) {
		ret = mmsys->cmdq_base.pkt_write_mask(cmdq_pkt,
						      mmsys->cmdq_base.subsys,
						      mmsys->cmdq_base.pa_base,
						      mmsys->cmdq_base.offset + offset,
						      val, mask);
		if (ret)
			pr_debug("CMDQ unavailable: using CPU write\n");
		else
			return;
	}
	tmp = readl_relaxed(mmsys->regs + offset);
	tmp = (tmp & ~mask) | (val & mask);
	writel_relaxed(tmp, mmsys->regs + offset);
}

/*
 * Display path of the boot loader
 *
 * The DRM driver drives only part of the path some boot loaders set up
 * (MT6878: OVL0_2L and DSI0); the rest (crossbars, the engines in between,
 * their clocks, the larb) stays as the boot loader left it. A power down
 * of the display domain resets all of it, and frames then never reach the
 * output. The registers are read at probe and written back when the path
 * is connected again after such a power down.
 */
static bool mtk_mmsys_kept_gated(struct mtk_mmsys *mmsys,
				 const struct mtk_mmsys_keep_block *blk)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;

	return blk->cg_bit >= 0 &&
	       (readl(mmsys->regs + path->cg_sta[0]) & BIT(blk->cg_bit));
}

static u32 mtk_mmsys_gce_token(struct mtk_mmsys *mmsys, u16 token)
{
	writel(token, mmsys->gce + GCE_SYNC_TOKEN_ID);
	return readl(mmsys->gce + GCE_SYNC_TOKEN_VAL);
}

/* Open the GCE-D clock gates of MM_INFRA; nothing closes them again */
static void mtk_mmsys_gce_clks_on(struct mtk_mmsys *mmsys)
{
	u32 cg0 = readl(mmsys->mminfra_cfg + MMINFRA_CG_CON0);
	u32 cg1 = readl(mmsys->mminfra_cfg + MMINFRA_CG_CON1);

	if (cg0 & MMINFRA_CG0_GCE)
		writel(cg0 & MMINFRA_CG0_GCE, mmsys->mminfra_cfg + MMINFRA_CG_CLR0);
	if (cg1 & MMINFRA_CG1_GCE26M)
		writel(MMINFRA_CG1_GCE26M, mmsys->mminfra_cfg + MMINFRA_CG_CLR1);
}

static void mtk_mmsys_devapc_disable(struct device *dev)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_MMSYS_SIP_CMDQ_CONTROL, MTK_MMSYS_SIP_DEVAPC_DISABLE,
		      0, 0, 0, 0, 0, 0, &res);
	dev_dbg(dev, "MM DEVAPC disable call: %#lx\n", res.a0);
}

/*
 * The DISP_VA handshake, with GCE-D clocked: the secure firmware call, then
 * the DISP_VA_START token, which its GCE thread waits for, then DISP_VA_END,
 * polled for @timeout_us (0: 200 polls). Returns whether the thread took the
 * start token and set the end token.
 */
static bool mtk_mmsys_disp_va(struct device *dev, struct mtk_mmsys *mmsys,
			      unsigned int timeout_us)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	struct arm_smccc_res res;
	u32 end, start;
	ktime_t until;
	int i;

	mtk_mmsys_gce_clks_on(mmsys);
	writel(GCE_GCTL_APSRC, mmsys->gce + GCE_GCTL_VALUE);

	/* a stale DISP_VA_END must not look like an answer */
	writel(path->disp_va_end, mmsys->gce + GCE_SYNC_TOKEN_UPD);

	arm_smccc_smc(MTK_MMSYS_SIP_CMDQ_CONTROL, MTK_MMSYS_SIP_ENABLE_DISP_VA,
		      0, 0, 0, 0, 0, 0, &res);
	writel(GCE_SYNC_TOKEN_SET | path->disp_va_start,
	       mmsys->gce + GCE_SYNC_TOKEN_UPD);

	until = ktime_add_us(ktime_get(), timeout_us);
	for (i = 0, end = 0; timeout_us || i < 200; i++) {
		end = mtk_mmsys_gce_token(mmsys, path->disp_va_end);
		if (end || (timeout_us && ktime_after(ktime_get(), until)))
			break;
		usleep_range(100, 200);
	}
	/* 0: a GCE thread waited for it and took it */
	start = mtk_mmsys_gce_token(mmsys, path->disp_va_start);
	dev_dbg(dev, "DISP_VA call %#lx: start token %u (0: taken), end token %u after %d polls\n",
		res.a0, start, end, i);

	/* a GCE wait would have consumed both tokens */
	writel(path->disp_va_end, mmsys->gce + GCE_SYNC_TOKEN_UPD);
	writel(path->disp_va_start, mmsys->gce + GCE_SYNC_TOKEN_UPD);

	return !start && end;
}

static bool mtk_mmsys_va_chain_on(struct mtk_mmsys *mmsys)
{
	return mmsys->va_iommu_np && mmsys->gce && mmsys->mminfra_cfg;
}

/*
 * The clocks first: an engine without its clock ignores writes. The gates
 * come back from a power down at their reset value (gated), also those of
 * clocks the clock framework still counts as enabled, so ungate everything
 * the boot loader had left ungated.
 */
static void mtk_mmsys_boot_cg_restore(struct device *dev, struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	unsigned int i;
	u32 now, val;

	for (i = 0; i < ARRAY_SIZE(mmsys->boot_cg); i++) {
		now = readl(mmsys->regs + path->cg_sta[i]);
		val = now & ~mmsys->boot_cg[i];
		if (val)
			writel(val, mmsys->regs + path->cg_clr[i]);
		dev_dbg(dev, "boot path: clock gates %u: %08x -> %08x (boot %08x)\n",
			i, now, readl(mmsys->regs + path->cg_sta[i]),
			mmsys->boot_cg[i]);
	}
}

/*
 * A runtime PM reference on the display IOMMU of the DISP_VA chain: 0, or
 * -ENODEV / the error of the resume; *@iommu is the device or NULL, to be
 * put with put_device()
 */
static int mtk_mmsys_va_iommu_get(struct mtk_mmsys *mmsys,
				  struct platform_device **iommu)
{
	*iommu = of_find_device_by_node(mmsys->va_iommu_np);
	if (!*iommu || !device_is_bound(&(*iommu)->dev))
		return -ENODEV;
	return pm_runtime_resume_and_get(&(*iommu)->dev);
}

/* DIS0 powered and acked, or the firmware skips its DISP_VA program */
static bool mtk_mmsys_disp_acked(struct mtk_mmsys *mmsys)
{
	return mmsys->spm_disp_pwr_con &&
	       (readl(mmsys->spm_disp_pwr_con) & SPM_PWR_CON_ACKS) == SPM_PWR_CON_ACKS;
}

/*
 * The DISP_VA program before the path is written back, with MM_INFRA on (DISP
 * is below it): the DEVAPC call, a runtime PM reference on the display IOMMU,
 * whose resume has the firmware restore the secure bank, and the handshake.
 */
static void mtk_mmsys_disp_va_chain(struct device *dev, struct mtk_mmsys *mmsys)
{
	struct platform_device *iommu;
	bool ran = false;
	int ret;

	mtk_mmsys_devapc_disable(dev);

	ret = mtk_mmsys_va_iommu_get(mmsys, &iommu);
	if (mtk_mmsys_disp_acked(mmsys))
		ran = mtk_mmsys_disp_va(dev, mmsys, 0);
	/* the bank is backed up again at the IOMMU's runtime suspend */
	if (!ret)
		pm_runtime_put(&iommu->dev);
	if (iommu)
		put_device(&iommu->dev);

	if (!ran)
		dev_warn(dev, "the DISP_VA program did not run (display IOMMU: %d)\n", ret);
}

/* Whether a kept block with a memory read (@dma_reg) reads memory now */
static bool mtk_mmsys_kept_dma_on(const struct mtk_mmsys_keep_block *blk,
				  const struct mtk_mmsys_kept *kept)
{
	return (readl(kept->regs) & BIT(0)) &&
	       !(readl(kept->regs + blk->relay_reg) & blk->relay_mask) &&
	       readl(kept->regs + blk->dma_reg);
}

/*
 * Before the DISP_VA program turns translation on for their larb ports, no
 * kept block may read a physical address: the layer enables and extended
 * layers of the OVLs that only pass the background on (@layers) off, and a
 * block with a live memory read (@dma_reg, POSTMASK0) set to relay
 */
static void mtk_mmsys_kept_dma_off(struct device *dev, struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	unsigned int i;

	for (i = 0; i < path->num_blocks; i++) {
		const struct mtk_mmsys_keep_block *blk = &path->blocks[i];
		const struct mtk_mmsys_kept *kept = &mmsys->kept[i];
		u32 val;

		if (!kept->vals || mtk_mmsys_kept_gated(mmsys, blk))
			continue;
		if (blk->layers) {
			val = readl(kept->regs + blk->skip_reg);
			if (val & blk->skip_mask)
				writel(val & ~blk->skip_mask,
				       kept->regs + blk->skip_reg);
			if (blk->ext_layer_reg)
				writel(0, kept->regs + blk->ext_layer_reg);
		}
		if (blk->dma_reg && blk->relay_mask &&
		    mtk_mmsys_kept_dma_on(blk, kept)) {
			val = readl(kept->regs + blk->relay_reg) | blk->relay_mask;
			writel(val, kept->regs + blk->relay_reg);
			dev_dbg(dev, "%s read memory at %08x: set to relay\n",
				blk->name, readl(kept->regs + blk->dma_reg));
		}
	}
}

/*
 * The DISP_VA program for a display behind the M4U, run by
 * mtk_mmsys_disp_va_enable(). The caller has the display powered (DIS0, and
 * MM_INFRA above it), the display IOMMU's bank 0 programmed (its runtime
 * resume through the larb and the SMI common), its own layers off and
 * NONSEC_CON MMU_EN set on its larb ports (mtk-smi, at the larb's runtime
 * resume). Then, in this order:
 *  1. the GCE-D clocks on, then the DEVAPC call (GCE VA mode) and the GCE
 *     apsrc request, as after every MM_INFRA power-on;
 *  2. the boot loader's mmsys clock gates and the one of the engine the
 *     program writes last (WDMA1), so that its register writes complete;
 *     the WDMA1 gate stays open until DISP goes off: the program writes
 *     WDMA1 after its end token, and that write cannot be seen complete;
 *  3. the layers and extended layers of the other kept OVLs off, and
 *     POSTMASK0 set to relay if it reads its pattern from memory;
 *  4. a runtime PM reference on the display IOMMU;
 *  5. with DIS0 acked, up to MTK_MMSYS_VA_ATTEMPTS tries: with the IOMMU's
 *     secure bank its init (a valid bank then does not depend on an earlier
 *     backup/restore pair), and the handshake.
 * Returns 0 when the program ran, -EIO otherwise.
 */
static int mtk_mmsys_disp_va_run(struct device *dev, struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	struct platform_device *iommu;
	bool acked, ran = false;
	unsigned int i;
	int iommu_ret;

	mtk_mmsys_gce_clks_on(mmsys);
	mtk_mmsys_devapc_disable(dev);
	writel(GCE_GCTL_APSRC, mmsys->gce + GCE_GCTL_VALUE);

	mtk_mmsys_boot_cg_restore(dev, mmsys);
	if (path->va_cg_bit >= 0 &&
	    (readl(mmsys->regs + path->cg_sta[0]) & BIT(path->va_cg_bit)))
		writel(BIT(path->va_cg_bit), mmsys->regs + path->cg_clr[0]);

	/* no layer of ours may read a physical address once it translates */
	mtk_mmsys_kept_dma_off(dev, mmsys);

	iommu_ret = mtk_mmsys_va_iommu_get(mmsys, &iommu);
	acked = mtk_mmsys_disp_acked(mmsys);

	for (i = 0; acked && !iommu_ret && !ran && i < MTK_MMSYS_VA_ATTEMPTS; i++) {
		if (i)
			usleep_range(MTK_MMSYS_VA_GAP_US, MTK_MMSYS_VA_GAP_US + 100);
		if (mmsys->va_bank) {
			struct arm_smccc_res res;

			arm_smccc_smc(MTK_SIP_KERNEL_IOMMU_CONTROL,
				      MTK_MMSYS_IOMMU_SEC_BANK4_INIT,
				      0, 0, 0, 0, 0, 0, &res);
			dev_dbg(dev, "display IOMMU secure bank init: %#lx\n", res.a0);
		}
		ran = mtk_mmsys_disp_va(dev, mmsys, MTK_MMSYS_VA_TIMEOUT_US);
	}

	/* the secure bank is backed up again at the IOMMU's runtime suspend */
	if (!iommu_ret)
		pm_runtime_put(&iommu->dev);
	if (iommu)
		put_device(&iommu->dev);

	if (!ran) {
		dev_err(dev, "the DISP_VA program did not run (%s): display not enabled\n",
			!acked ? "DIS0 not acked" :
			iommu_ret ? "display IOMMU not resumed" : "no answer");
		return -EIO;
	}
	dev_dbg(dev, "DISP_VA program ran at try %u\n", i);
	return 0;
}

/* Write the mmsys block of the path again; registers that do not read back */
static unsigned int mtk_mmsys_boot_path_rewrite0(struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_keep_block *blk = &mmsys->data->boot_path->blocks[0];
	const struct mtk_mmsys_kept *kept = &mmsys->kept[0];
	unsigned int j, stuck = 0;

	for (j = 0; j < blk->num_regs; j++) {
		writel(kept->vals[j], kept->regs + blk->regs[j]);
		if (readl(kept->regs + blk->regs[j]) != kept->vals[j])
			stuck++;
	}
	return stuck;
}

static void mtk_mmsys_put_node(void *np)
{
	of_node_put(np);
}

/* DISP is going off: the DISP_VA program has to run again after it */
static int mtk_mmsys_va_genpd_cb(struct notifier_block *nb,
				 unsigned long action, void *data)
{
	struct mtk_mmsys *mmsys = container_of(nb, struct mtk_mmsys, va_genpd_nb);

	if (action == GENPD_NOTIFY_OFF)
		WRITE_ONCE(mmsys->va_ran, false);
	return NOTIFY_OK;
}

static void mtk_mmsys_va_genpd_remove(void *dev)
{
	dev_pm_genpd_remove_notifier(dev);
}

/* The display IOMMU of the DT and what the DISP_VA program needs besides it */
static int mtk_mmsys_va_chain_setup(struct device *dev, struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	struct device_node *np;
	int ret;

	if (!path->gce_base)
		return 0;
	np = of_parse_phandle(dev->of_node, "mediatek,disp-va-iommu", 0);
	if (!np) {
		/* without a domain in the DT, DISP stays on as it was found */
		if (dev->pm_domain)
			dev_warn(dev, "a display power domain, but no mediatek,disp-va-iommu: the display may not come back after the domain was off\n");
		return 0;
	}
	ret = devm_add_action_or_reset(dev, mtk_mmsys_put_node, np);
	if (ret)
		return ret;
	mmsys->va_iommu_np = np;

	if (path->spm_disp_pwr_con)
		mmsys->spm_disp_pwr_con = devm_ioremap(dev, path->spm_disp_pwr_con, 4);

	mmsys->va_bank = of_property_read_bool(np, "mediatek,secure-bank");

	/* DISP power-offs, for mtk_mmsys_disp_va_enable() */
	mmsys->va_genpd_nb.notifier_call = mtk_mmsys_va_genpd_cb;
	ret = dev_pm_genpd_add_notifier(dev, &mmsys->va_genpd_nb);
	if (ret) {
		/* the path registers that lost the boot state tell as well */
		dev_dbg(dev, "DISP power-offs not notified: %d\n", ret);
		return 0;
	}
	return devm_add_action_or_reset(dev, mtk_mmsys_va_genpd_remove, dev);
}

/*
 * Whether an enabled node of the block's owner_compat has its registers at
 * @pa, the address of the block: several blocks may share a compatible
 * (the display larbs), and only the one at that address is the block.
 */
static bool mtk_mmsys_block_owned(const struct mtk_mmsys_keep_block *blk,
				  resource_size_t pa)
{
	struct device_node *np;
	struct resource r;

	if (!blk->owner_compat)
		return false;

	for_each_compatible_node(np, NULL, blk->owner_compat) {
		if (!of_device_is_available(np) ||
		    of_address_to_resource(np, 0, &r) || r.start != pa)
			continue;
		of_node_put(np);
		return true;
	}
	return false;
}

static int mtk_mmsys_boot_path_read(struct device *dev, struct mtk_mmsys *mmsys,
				    struct resource *res)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	struct mtk_mmsys_kept *kept;
	unsigned int i, j, routed = 0;

	/* the first block is mmsys itself */
	if (WARN_ON(!path->num_blocks || path->blocks[0].offset))
		return -EINVAL;

	kept = devm_kcalloc(dev, path->num_blocks, sizeof(*kept), GFP_KERNEL);
	if (!kept)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(mmsys->boot_cg); i++)
		mmsys->boot_cg[i] = readl(mmsys->regs + path->cg_sta[i]);

	for (i = 0; i < path->num_blocks; i++) {
		const struct mtk_mmsys_keep_block *blk = &path->blocks[i];

		/* a block with a driver of its own is left to that driver */
		if (mtk_mmsys_block_owned(blk, res->start + blk->offset)) {
			dev_dbg(dev, "boot path: %s has a driver, not kept\n",
				blk->name);
			continue;
		}

		/* a block left without its clock is not in the path */
		if (blk->cg_bit >= 0 && (mmsys->boot_cg[0] & BIT(blk->cg_bit))) {
			dev_dbg(dev, "boot path: %s is clock gated, not kept\n",
				blk->name);
			continue;
		}

		if (blk->offset) {
			kept[i].regs = devm_ioremap(dev, res->start + blk->offset,
						    SZ_4K);
			if (!kept[i].regs)
				return -ENOMEM;
		} else {
			kept[i].regs = mmsys->regs;
		}

		kept[i].vals = devm_kcalloc(dev, blk->num_regs,
					    sizeof(*kept[i].vals), GFP_KERNEL);
		if (!kept[i].vals)
			return -ENOMEM;

		for (j = 0; j < blk->num_regs; j++) {
			kept[i].vals[j] = readl(kept[i].regs + blk->regs[j]);
			if (!i && kept[i].vals[j])
				routed++;
		}
	}

	if (!routed) {
		dev_info(dev, "no display path left by the boot loader\n");
		return 0;
	}

	mmsys->kept = kept;
	if (path->gce_base) {
		mmsys->gce = devm_ioremap(dev, path->gce_base, GCE_MAP_SIZE);
		mmsys->mminfra_cfg = devm_ioremap(dev, path->mminfra_cfg_base, SZ_4K);
	}
	dev_info(dev, "keeping the display path of the boot loader (clock gates %08x %08x)\n",
		 mmsys->boot_cg[0], mmsys->boot_cg[1]);

	return mtk_mmsys_va_chain_setup(dev, mmsys);
}

/* Number of mmsys registers and clock gates that differ from the boot state */
static unsigned int mtk_mmsys_boot_path_lost(struct device *dev,
					     struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	const struct mtk_mmsys_keep_block *blk = &path->blocks[0];
	const struct mtk_mmsys_kept *kept = &mmsys->kept[0];
	unsigned int i, lost = 0;
	u32 val;

	for (i = 0; i < ARRAY_SIZE(mmsys->boot_cg); i++) {
		val = readl(mmsys->regs + path->cg_sta[i]);
		if (val & ~mmsys->boot_cg[i] & path->cg_keep[i]) {
			dev_dbg(dev, "boot path: clock gates %u: %08x, boot loader left %08x\n",
				i, val, mmsys->boot_cg[i]);
			lost++;
		}
	}

	for (i = 0; i < blk->num_regs; i++) {
		val = readl(kept->regs + blk->regs[i]);
		if (val != kept->vals[i]) {
			dev_dbg(dev, "boot path: %s+%#05x: %08x, boot loader left %08x\n",
				blk->name, blk->regs[i], val, kept->vals[i]);
			lost++;
		}
	}

	return lost;
}

static void mtk_mmsys_boot_path_restore(struct device *dev,
					struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	bool chain = mtk_mmsys_va_chain_on(mmsys);
	unsigned int i, j, stuck0 = 0;
	u32 val, read;

	mtk_mmsys_boot_cg_restore(dev, mmsys);

	/*
	 * The firmware opens the config again before the path is written;
	 * not again if mtk_mmsys_disp_va_enable() ran it since this power-on
	 */
	if (chain && !READ_ONCE(mmsys->va_ran))
		mtk_mmsys_disp_va_chain(dev, mmsys);

	for (i = 0; i < path->num_blocks; i++) {
		const struct mtk_mmsys_keep_block *blk = &path->blocks[i];
		const struct mtk_mmsys_kept *kept = &mmsys->kept[i];

		if (!kept->vals)
			continue;

		for (j = 0; j < blk->num_regs; j++) {
			u16 reg = blk->regs[j];

			val = kept->vals[j];
			if (blk->skip_mask && reg == blk->skip_reg)
				val &= ~blk->skip_mask;
			/* the tables behind the engine are gone: pass pixels on */
			if (blk->relay_mask && reg == blk->relay_reg)
				val |= blk->relay_mask;
			writel(val, kept->regs + reg);
			read = readl(kept->regs + reg);
			if (read == val)
				continue;
			dev_dbg(dev, "boot path: %s+%#05x reads %08x after writing %08x\n",
				blk->name, reg, read, val);
			if (!i)
				stuck0++;
		}
	}

	/* the DEVAPC call was part of the chain */
	if (stuck0 && !chain) {
		mtk_mmsys_devapc_disable(dev);
		stuck0 = mtk_mmsys_boot_path_rewrite0(mmsys);
	}
	if (stuck0)
		dev_warn(dev, "%u registers of the boot loader's display path do not take writes, the display may stay dark\n",
			 stuck0);
}

static void mtk_mmsys_boot_path_check(struct device *dev, struct mtk_mmsys *mmsys)
{
	unsigned int lost;

	lost = mtk_mmsys_boot_path_lost(dev, mmsys);
	if (!lost)
		return;

	mtk_mmsys_boot_path_restore(dev, mmsys);
	mmsys->boot_path_restores++;
	dev_dbg(dev, "display path lost the boot loader state (%u registers), written back\n",
		lost);
}

/**
 * mtk_mmsys_has_disp_va() - Whether the display needs the DISP_VA program
 * @dev: The mmsys device
 *
 * Return: true if mtk_mmsys_disp_va_enable() has something to do.
 */
bool mtk_mmsys_has_disp_va(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	return mmsys->kept && mtk_mmsys_va_chain_on(mmsys);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_has_disp_va);

/**
 * mtk_mmsys_disp_va_enable() - Run the DISP_VA program for a display behind
 *				the M4U, if it has not run since DISP went on
 * @dev: The mmsys device
 *
 * MT6878 with "mediatek,disp-va-iommu": the secure firmware's DISP_VA
 * program opens the mmsys config (0x0fc, the crossbars) to non-secure
 * writes and turns translation on for the display larb ports. It has to
 * run before the path is written and before the first frame that reads an
 * IOVA: at the first display enable after the boot loader (which left the
 * ports in bypass), and after every power-on of DISP. The caller, the CRTC
 * enable of the DRM driver, has the display powered, its layers off and its
 * larb ports' NONSEC_CON MMU_EN set, and calls this before
 * mtk_mmsys_ddp_connect(); the boot path write-back of that connect then
 * does not run the chain a second time. A DISP power-off is seen by a power
 * domain notifier, and by the path registers that lost the boot state.
 *
 * Return: 0 when the program ran now or earlier in this power-on of DISP,
 * -EOPNOTSUPP where there is none (no "mediatek,disp-va-iommu", no boot
 * loader path), -EIO when it did not run.
 */
int mtk_mmsys_disp_va_enable(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	int ret;

	if (!mtk_mmsys_has_disp_va(dev))
		return -EOPNOTSUPP;

	if (READ_ONCE(mmsys->va_ran) && !mtk_mmsys_boot_path_lost(dev, mmsys))
		return 0;

	ret = mtk_mmsys_disp_va_run(dev, mmsys);
	WRITE_ONCE(mmsys->va_ran, !ret);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_mmsys_disp_va_enable);

static int mtk_mmsys_boot_path_show(struct seq_file *s, void *data)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(s->private);
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	unsigned int i, j;

	seq_printf(s, "written back: %u times\n", mmsys->boot_path_restores);

	for (i = 0; i < ARRAY_SIZE(mmsys->boot_cg); i++)
		seq_printf(s, "clock gates %u: boot %08x now %08x\n", i,
			   mmsys->boot_cg[i], readl(mmsys->regs + path->cg_sta[i]));

	for (i = 0; i < path->num_blocks; i++) {
		const struct mtk_mmsys_keep_block *blk = &path->blocks[i];
		const struct mtk_mmsys_kept *kept = &mmsys->kept[i];
		bool gated;

		if (!kept->vals) {
			seq_printf(s, "%s: not kept\n", blk->name);
			continue;
		}

		gated = mtk_mmsys_kept_gated(mmsys, blk);
		for (j = 0; j < blk->num_regs; j++) {
			u32 val;

			seq_printf(s, "%s+%#05x: boot %08x now ", blk->name,
				   blk->regs[j], kept->vals[j]);
			if (gated) {
				seq_puts(s, "(clock gated)\n");
				continue;
			}
			val = readl(kept->regs + blk->regs[j]);
			seq_printf(s, "%08x%s\n", val, val != kept->vals[j] ? " *" : "");
		}
	}

	return 0;
}

static void mtk_mmsys_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static void mtk_mmsys_boot_path_debugfs(struct device *dev)
{
	struct dentry *dir;

	dir = debugfs_create_dir(dev_name(dev), NULL);
	if (devm_add_action_or_reset(dev, mtk_mmsys_debugfs_remove, dir))
		return;
	debugfs_create_devm_seqfile(dev, "boot-path", dir, mtk_mmsys_boot_path_show);
}

void mtk_mmsys_ddp_connect(struct device *dev,
			   enum mtk_ddp_comp_id cur,
			   enum mtk_ddp_comp_id next)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_routes *routes = mmsys->data->routes;
	int i;

	if (mmsys->kept)
		mtk_mmsys_boot_path_check(dev, mmsys);

	for (i = 0; i < mmsys->data->num_routes; i++)
		if (cur == routes[i].from_comp && next == routes[i].to_comp)
			mtk_mmsys_update_bits(mmsys, routes[i].addr, routes[i].mask,
					      routes[i].val, NULL);

	if (mmsys->data->vsync_len)
		mtk_mmsys_update_bits(mmsys, MT8188_VDO1_MIXER_VSYNC_LEN, GENMASK(31, 0),
				      mmsys->data->vsync_len, NULL);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_ddp_connect);

void mtk_mmsys_ddp_disconnect(struct device *dev,
			      enum mtk_ddp_comp_id cur,
			      enum mtk_ddp_comp_id next)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_routes *routes = mmsys->data->routes;
	int i;

	for (i = 0; i < mmsys->data->num_routes; i++)
		if (cur == routes[i].from_comp && next == routes[i].to_comp)
			mtk_mmsys_update_bits(mmsys, routes[i].addr, routes[i].mask, 0, NULL);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_ddp_disconnect);

void mtk_mmsys_merge_async_config(struct device *dev, int idx, int width, int height,
				  struct cmdq_pkt *cmdq_pkt)
{
	mtk_mmsys_update_bits(dev_get_drvdata(dev), MT8195_VDO1_MERGE0_ASYNC_CFG_WD + 0x10 * idx,
			      ~0, height << 16 | width, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_merge_async_config);

void mtk_mmsys_hdr_config(struct device *dev, int be_width, int be_height,
			  struct cmdq_pkt *cmdq_pkt)
{
	mtk_mmsys_update_bits(dev_get_drvdata(dev), MT8195_VDO1_HDRBE_ASYNC_CFG_WD, ~0,
			      be_height << 16 | be_width, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_hdr_config);

void mtk_mmsys_mixer_in_config(struct device *dev, int idx, bool alpha_sel, u16 alpha,
			       u8 mode, u32 biwidth, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	mtk_mmsys_update_bits(mmsys, MT8195_VDO1_MIXER_IN1_ALPHA + (idx - 1) * 4, ~0,
			      alpha << 16 | alpha, cmdq_pkt);
	mtk_mmsys_update_bits(mmsys, MT8195_VDO1_HDR_TOP_CFG, BIT(15 + idx), 0, cmdq_pkt);
	mtk_mmsys_update_bits(mmsys, MT8195_VDO1_HDR_TOP_CFG, BIT(19 + idx),
			      alpha_sel << (19 + idx), cmdq_pkt);
	mtk_mmsys_update_bits(mmsys, MT8195_VDO1_MIXER_IN1_PAD + (idx - 1) * 4,
			      GENMASK(31, 16) | GENMASK(1, 0), biwidth << 16 | mode, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_mixer_in_config);

void mtk_mmsys_mixer_in_channel_swap(struct device *dev, int idx, bool channel_swap,
				     struct cmdq_pkt *cmdq_pkt)
{
	mtk_mmsys_update_bits(dev_get_drvdata(dev), MT8195_VDO1_MIXER_IN1_PAD + (idx - 1) * 4,
			      BIT(4), channel_swap << 4, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_mixer_in_channel_swap);

void mtk_mmsys_ddp_dpi_fmt_config(struct device *dev, u32 val)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	switch (val) {
	case MTK_DPI_RGB888_SDR_CON:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB888_SDR_CON, NULL);
		break;
	case MTK_DPI_RGB565_SDR_CON:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB565_SDR_CON, NULL);
		break;
	case MTK_DPI_RGB565_DDR_CON:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB565_DDR_CON, NULL);
		break;
	case MTK_DPI_RGB888_DDR_CON:
	default:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB888_DDR_CON, NULL);
		break;
	}
}
EXPORT_SYMBOL_GPL(mtk_mmsys_ddp_dpi_fmt_config);

void mtk_mmsys_vpp_rsz_merge_config(struct device *dev, u32 id, bool enable,
				    struct cmdq_pkt *cmdq_pkt)
{
	u32 reg;

	switch (id) {
	case 2:
		reg = MT8195_SVPP2_BUF_BF_RSZ_SWITCH;
		break;
	case 3:
		reg = MT8195_SVPP3_BUF_BF_RSZ_SWITCH;
		break;
	default:
		dev_err(dev, "Invalid id %d\n", id);
		return;
	}

	mtk_mmsys_update_bits(dev_get_drvdata(dev), reg, ~0, enable, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_vpp_rsz_merge_config);

void mtk_mmsys_vpp_rsz_dcm_config(struct device *dev, bool enable,
				  struct cmdq_pkt *cmdq_pkt)
{
	u32 client;

	client = MT8195_SVPP1_MDP_RSZ;
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_1ST_DIS0, client,
			      ((enable) ? client : 0), cmdq_pkt);
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_2ND_DIS0, client,
			      ((enable) ? client : 0), cmdq_pkt);

	client = MT8195_SVPP2_MDP_RSZ | MT8195_SVPP3_MDP_RSZ;
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_1ST_DIS1, client,
			      ((enable) ? client : 0), cmdq_pkt);
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_2ND_DIS1, client,
			      ((enable) ? client : 0), cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_vpp_rsz_dcm_config);

static int mtk_mmsys_reset_update(struct reset_controller_dev *rcdev, unsigned long id,
				  bool assert)
{
	struct mtk_mmsys *mmsys = container_of(rcdev, struct mtk_mmsys, rcdev);
	unsigned long flags;
	u32 offset;
	u32 reg;

	if (mmsys->data->rst_tb) {
		if (id >= mmsys->data->num_resets) {
			dev_err(rcdev->dev, "Invalid reset ID: %lu (>=%u)\n",
				id, mmsys->data->num_resets);
			return -EINVAL;
		}
		id = mmsys->data->rst_tb[id];
	}

	offset = (id / MMSYS_SW_RESET_PER_REG) * sizeof(u32);
	id = id % MMSYS_SW_RESET_PER_REG;
	reg = mmsys->data->sw0_rst_offset + offset;

	spin_lock_irqsave(&mmsys->lock, flags);

	if (assert)
		mtk_mmsys_update_bits(mmsys, reg, BIT(id), 0, NULL);
	else
		mtk_mmsys_update_bits(mmsys, reg, BIT(id), BIT(id), NULL);

	spin_unlock_irqrestore(&mmsys->lock, flags);

	return 0;
}

static int mtk_mmsys_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	return mtk_mmsys_reset_update(rcdev, id, true);
}

static int mtk_mmsys_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	return mtk_mmsys_reset_update(rcdev, id, false);
}

static int mtk_mmsys_reset(struct reset_controller_dev *rcdev, unsigned long id)
{
	int ret;

	ret = mtk_mmsys_reset_assert(rcdev, id);
	if (ret)
		return ret;

	usleep_range(1000, 1100);

	return mtk_mmsys_reset_deassert(rcdev, id);
}

static const struct reset_control_ops mtk_mmsys_reset_ops = {
	.assert = mtk_mmsys_reset_assert,
	.deassert = mtk_mmsys_reset_deassert,
	.reset = mtk_mmsys_reset,
};

static int mtk_mmsys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct platform_device *clks;
	struct platform_device *drm;
	struct mtk_mmsys *mmsys;
	struct resource *res;
	int ret;

	mmsys = devm_kzalloc(dev, sizeof(*mmsys), GFP_KERNEL);
	if (!mmsys)
		return -ENOMEM;

	mmsys->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(mmsys->regs)) {
		ret = PTR_ERR(mmsys->regs);
		dev_err(dev, "Failed to ioremap mmsys registers: %d\n", ret);
		return ret;
	}

	mmsys->data = of_device_get_match_data(&pdev->dev);

	/* before the clock and DRM drivers come up and change anything */
	if (mmsys->data->boot_path) {
		ret = mtk_mmsys_boot_path_read(dev, mmsys, res);
		if (ret)
			return ret;
	}

	if (mmsys->data->num_resets > 0) {
		spin_lock_init(&mmsys->lock);

		mmsys->rcdev.owner = THIS_MODULE;
		mmsys->rcdev.nr_resets = mmsys->data->num_resets;
		mmsys->rcdev.ops = &mtk_mmsys_reset_ops;
		mmsys->rcdev.of_node = pdev->dev.of_node;
		ret = devm_reset_controller_register(&pdev->dev, &mmsys->rcdev);
		if (ret) {
			dev_err(&pdev->dev, "Couldn't register mmsys reset controller: %d\n", ret);
			return ret;
		}
	}

	/* CMDQ is optional */
	ret = cmdq_dev_get_client_reg(dev, &mmsys->cmdq_base, 0);
	if (ret)
		dev_dbg(dev, "No mediatek,gce-client-reg!\n");

	platform_set_drvdata(pdev, mmsys);

	if (mmsys->kept)
		mtk_mmsys_boot_path_debugfs(dev);

	clks = platform_device_register_data(&pdev->dev, mmsys->data->clk_driver,
					     PLATFORM_DEVID_AUTO, NULL, 0);
	if (IS_ERR(clks))
		return PTR_ERR(clks);
	mmsys->clks_pdev = clks;

	if (mmsys->data->is_vppsys)
		goto out_probe_done;

	drm = platform_device_register_data(&pdev->dev, "mediatek-drm",
					    PLATFORM_DEVID_AUTO, NULL, 0);
	if (IS_ERR(drm)) {
		platform_device_unregister(clks);
		return PTR_ERR(drm);
	}
	mmsys->drm_pdev = drm;

out_probe_done:
	return 0;
}

static void mtk_mmsys_remove(struct platform_device *pdev)
{
	struct mtk_mmsys *mmsys = platform_get_drvdata(pdev);

	platform_device_unregister(mmsys->drm_pdev);
	platform_device_unregister(mmsys->clks_pdev);
}

static const struct of_device_id of_match_mtk_mmsys[] = {
	{ .compatible = "mediatek,mt2701-mmsys", .data = &mt2701_mmsys_driver_data },
	{ .compatible = "mediatek,mt2712-mmsys", .data = &mt2712_mmsys_driver_data },
	{ .compatible = "mediatek,mt6779-mmsys", .data = &mt6779_mmsys_driver_data },
	{ .compatible = "mediatek,mt6795-mmsys", .data = &mt6795_mmsys_driver_data },
	{ .compatible = "mediatek,mt6797-mmsys", .data = &mt6797_mmsys_driver_data },
	{ .compatible = "mediatek,mt6878-mmsys", .data = &mt6878_mmsys_driver_data },
	{ .compatible = "mediatek,mt8167-mmsys", .data = &mt8167_mmsys_driver_data },
	{ .compatible = "mediatek,mt8173-mmsys", .data = &mt8173_mmsys_driver_data },
	{ .compatible = "mediatek,mt8183-mmsys", .data = &mt8183_mmsys_driver_data },
	{ .compatible = "mediatek,mt8186-mmsys", .data = &mt8186_mmsys_driver_data },
	{ .compatible = "mediatek,mt8188-vdosys0", .data = &mt8188_vdosys0_driver_data },
	{ .compatible = "mediatek,mt8188-vdosys1", .data = &mt8188_vdosys1_driver_data },
	{ .compatible = "mediatek,mt8188-vppsys0", .data = &mt8188_vppsys0_driver_data },
	{ .compatible = "mediatek,mt8188-vppsys1", .data = &mt8188_vppsys1_driver_data },
	{ .compatible = "mediatek,mt8192-mmsys", .data = &mt8192_mmsys_driver_data },
	/* "mediatek,mt8195-mmsys" compatible is deprecated */
	{ .compatible = "mediatek,mt8195-mmsys", .data = &mt8195_vdosys0_driver_data },
	{ .compatible = "mediatek,mt8195-vdosys0", .data = &mt8195_vdosys0_driver_data },
	{ .compatible = "mediatek,mt8195-vdosys1", .data = &mt8195_vdosys1_driver_data },
	{ .compatible = "mediatek,mt8195-vppsys0", .data = &mt8195_vppsys0_driver_data },
	{ .compatible = "mediatek,mt8195-vppsys1", .data = &mt8195_vppsys1_driver_data },
	{ .compatible = "mediatek,mt8365-mmsys", .data = &mt8365_mmsys_driver_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_mtk_mmsys);

static struct platform_driver mtk_mmsys_drv = {
	.driver = {
		.name = "mtk-mmsys",
		.of_match_table = of_match_mtk_mmsys,
	},
	.probe = mtk_mmsys_probe,
	.remove = mtk_mmsys_remove,
};
module_platform_driver(mtk_mmsys_drv);

MODULE_AUTHOR("Yongqiang Niu <yongqiang.niu@mediatek.com>");
MODULE_DESCRIPTION("MediaTek SoC MMSYS driver");
MODULE_LICENSE("GPL");
