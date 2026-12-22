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
 * Experiment (MT6878): when the mmsys registers of the path do not take
 * writes after a power down, issue the MM DEVAPC disable call of the secure
 * firmware (MTK_SIP_CMDQ_CONTROL, CMDQ_MMUEN_SET_DEVAPC_DISABLE: what the
 * MediaTek kernel does at every MM_INFRA power on, mtk-mminfra-debug.c)
 * and write them once more.
 */
static bool devapc_retry = true;
module_param(devapc_retry, bool, 0644);
MODULE_PARM_DESC(devapc_retry, "Retry path writes that do not take after the MM DEVAPC disable call (default 1)");

#define MTK_MMSYS_SIP_CMDQ_CONTROL	MTK_SIP_SMC_CMD(0x518)
#define MTK_MMSYS_SIP_ENABLE_DISP_VA	1
#define MTK_MMSYS_SIP_PREBUILT_ENABLE	3
#define MTK_MMSYS_SIP_PREBUILT_DISABLE	4
#define MTK_MMSYS_SIP_DEVAPC_DISABLE	7
/* GCE-D, the display GCE: hardware id 0 of cmdq-platform-mt6878.c */
#define MTK_MMSYS_GCE_D_HWID		0

/*
 * Experiment (MT6878): when the path registers still do not take writes,
 * run the CMDQ_ENABLE_DISP_VA handshake of the MediaTek kernel from the
 * CPU: the secure firmware call, then the DISP_VA_START token set through
 * the GCE token update register, then wait for DISP_VA_END, and write the
 * registers once more.
 */
static bool disp_va = true;
module_param(disp_va, bool, 0644);
MODULE_PARM_DESC(disp_va, "Try the DISP_VA secure firmware handshake when path writes do not take (default 1)");

/*
 * The DISP_VA handshake above needs the secure firmware's own GCE threads,
 * which the MediaTek GCE driver installs with CMDQ_PREBUILT_ENABLE (hw id)
 * each time it powers the GCE up ("prebuilt-enable" in its DT) and removes
 * with CMDQ_PREBUILT_DISABLE before it powers it down. Without them nothing
 * consumes DISP_VA_START (on the device the start token stayed set). 1: wrap
 * the handshake in PREBUILT_ENABLE/DISABLE for GCE-D. Default 0.
 */
static bool disp_va_prebuilt;
module_param(disp_va_prebuilt, bool, 0644);
MODULE_PARM_DESC(disp_va_prebuilt, "Install the secure GCE prebuilt threads around the DISP_VA handshake (default 0)");

/*
 * GCE-D bring-up from the CPU before the DISP_VA handshake, the steps the
 * MediaTek kernel does whenever it powers the GCE up (we have no GCE
 * driver, and a power down of MM_INFRA resets the GCE), a bit mask:
 * bit 0: GCE_GCTL_VALUE = 0x20002 (mtk-mminfra-debug.c, GENPD_NOTIFY_ON of
 *        MM_INFRA: "enable gce apsrc");
 * bit 1: the core setup of cmdq_mbox_enable() (mtk-cmdq-mailbox-ext.c):
 *        BUS_GCTL ULTRA_EN, TPR_MASK = TPR_EN, THR_SLOT_CYCLES = 0x3200;
 * bit 2: the tokens of cmdq_init_cpu(): every token cleared, then the
 *        "default-tokens" of the GCE DT node set (the prebuilt lock tokens
 *        among them), as before CMDQ_PREBUILT_ENABLE;
 * bit 3: diagnostics: GCE core registers and every enabled GCE thread
 *        (address, status, the token it waits for) before and after.
 * Default 0.
 */
static unsigned int gce_init;
module_param(gce_init, uint, 0644);
MODULE_PARM_DESC(gce_init, "GCE-D setup before the DISP_VA handshake: 1 apsrc, 2 core, 4 tokens, 8 thread dump (default 0)");

/* GCE registers, as the MediaTek GCE driver uses them */
#define GCE_THR_SLOT_CYCLES		0x30
#define GCE_SYNC_TOKEN_ID		0x60
#define GCE_SYNC_TOKEN_VAL		0x64
#define GCE_SYNC_TOKEN_UPD		0x68
#define GCE_SYNC_TOKEN_SET		BIT(16)
#define GCE_BUS_GCTL			0x40
#define GCE_BUS_ULTRA_EN		BIT(0)
#define GCE_GCTL_VALUE			0x48
#define GCE_GCTL_APSRC			0x20002
/* the GCE "VA mode" bit the DEVAPC call sets */
#define GCE_VA_MODE_CTL			0x54
#define GCE_VA_MODE			BIT(17)
#define GCE_TPR_MASK			0xd0
#define GCE_TPR_EN			BIT(31)
#define GCE_THR_ACTIVE_SLOT_CYCLES	0x3200
#define GCE_EVENT_MAX			0x3ff
#define GCE_THR_BASE			0x100
#define GCE_THR_SIZE			0x80
#define GCE_THR_COUNT			32
#define GCE_THR_ENABLE			0x04
#define GCE_THR_STATUS			0x0c
#define GCE_THR_CURR_ADDR		0x20
#define GCE_THR_END_ADDR		0x24
#define GCE_THR_WAIT_TOKEN		0x30
#define GCE_MAP_SIZE			SZ_16K

/*
 * MT6878: the display power-up chain that the hardware expects before the
 * boot loader path is written back after a power cycle of the DISP domain.
 * The secure firmware's DISP_VA
 * program is what opens the mmsys config (0x0fc, the crossbars
 * 0xc08..0xe48) to non-secure writes again: it writes mmsys 0xa00..0xa08
 * (and SMI_LARB_SEC_CON bit 0 of six display larb ports). Its GCE-D secure
 * thread fetches the program by IOVA through the secure bank of the
 * display IOMMU, which the firmware sets up only on the kernel's request
 * (mtk_iommu, "mediatek,secure-bank"); without it the program never ran
 * (start token 692 never taken). With the IOMMU named by the mmsys node
 * ("mediatek,disp-va-iommu"), in this order, after the boot loader's clock
 * gates (SMI_COMMON among them) are open again:
 *  1. MM_INFRA is on (DISP is below it): CMDQ_MMUEN_SET_DEVAPC_DISABLE
 *     (x1 = 7, GCE VA mode) and GCE_GCTL_VALUE = 0x20002, as the downstream
 *     kernel does after every MM_INFRA power on;
 *  2. a runtime PM reference on the display IOMMU: its runtime resume has
 *     the firmware restore the secure bank (SiP 0x403) after a power cycle
 *     of MM_INFRA;
 *  3. DIS0 on: DIS0_PWR_CON bits 31:30 checked (the firmware skips the
 *     program without them);
 *  4. the DISP_VA handshake (mtk_mmsys_disp_va()): CMDQ_ENABLE_DISP_VA
 *     (x1 = 1), token 692 set, token 693 awaited;
 *  5. the IOMMU reference dropped; then the CPU writes the path back.
 * The display larb ports are not put behind the IOMMU (NONSEC_CON stays as
 * the boot loader left it, MMU off; OVL reads physical addresses).
 * Open question: whether SEC_CON bit 0, which the program sets for larb0
 * port 2 (OVL0_2L RDMA), turns translation on in spite of that: M4U
 * translation faults of larb0 after the chain would mean it does.
 * Without the DT property nothing changes. Default 1.
 */
static bool disp_va_chain = true;
module_param(disp_va_chain, bool, 0644);
MODULE_PARM_DESC(disp_va_chain,
		 "MT6878, mmsys nodes with mediatek,disp-va-iommu only: run the DISP_VA power-up chain (DEVAPC call, GCE apsrc, display IOMMU secure bank restore, DISP_VA handshake) before the display path is written back after a DISP power cycle (default 1)");

/*
 * Diagnostics of the chain: SMI_LARB_SEC_CON and NONSEC_CON of ports 0..6
 * of larb0/larb1 and mmsys 0x0fc, 0xa00..0xa08 and 0xc08, logged at probe
 * and before and after the handshake (with the SMI clock open). SEC_CON
 * may be secure only (reads 0, or a DEVAPC violation): off by default.
 */
static bool disp_va_dump;
module_param(disp_va_dump, bool, 0644);
MODULE_PARM_DESC(disp_va_dump,
		 "Log the larb SEC_CON/NONSEC_CON and mmsys 0x0fc/0xa00..0xa08/0xc08 words around the DISP_VA chain and at probe (default 0)");

/*
 * MT6878, display behind the M4U (OVL0_2L with iommus, mmsys with
 * mediatek,disp-va-iommu): the DISP_VA program turns translation on for the
 * display larb ports (SMI_LARB_SEC_CON bit 0) besides opening the mmsys
 * config, so it has to run before the first frame that reads an IOVA, at
 * the first display enable after the boot loader and again after every
 * power-on of DISP. The DRM driver asks
 * for it with mtk_mmsys_disp_va_enable() before it writes the path; see
 * mtk_mmsys_disp_va_run() for the order. With the IOMMU node's
 * "mediatek,secure-bank", the secure bank is set up anew (SiP 0x514
 * a1 0x400) right before every run instead of relying on the restore of
 * the IOMMU's runtime resume. 0: no 0x400 from here. Default 1.
 */
static bool disp_va_bank_init = true;
module_param(disp_va_bank_init, bool, 0644);
MODULE_PARM_DESC(disp_va_bank_init,
		 "MT6878, display behind the M4U: ask the firmware for the display IOMMU secure bank init (SiP 0x514 a1 0x400) right before every DISP_VA program run (default 1)");

/*
 * After the end token of a run, GCE-D is released as when nothing uses it
 * a short settle for the program's
 * last instructions, then its clock gates closed, so that the next run
 * starts on a GCE-D that went through a power-down whenever MM_INFRA did.
 * disp_va_gce_gctl >= 0 also writes that value to GCE_GCTL_VALUE before
 * the gates close (-1, the default: left as the run set it, 0x20002).
 * Off by default since the phone hung in the next DIS0 power-off with it
 * GCE-D gated with DIS0 on can leave a GCE access into DIS0
 * that the bus protection of that power-off waits for. 1 only to test.
 */
static bool disp_va_gce_release;
module_param(disp_va_gce_release, bool, 0644);
MODULE_PARM_DESC(disp_va_gce_release,
		 "MT6878, display behind the M4U: gate the GCE-D clocks again after each DISP_VA program run (default 0; 1 hung the next DIS0 power-off)");

static int disp_va_gce_gctl = -1;
module_param(disp_va_gce_gctl, int, 0644);
MODULE_PARM_DESC(disp_va_gce_gctl,
		 "MT6878, display behind the M4U: GCE_GCTL_VALUE written when GCE-D is released after a run (default -1: not written)");

/* the program's instructions after its end token, before GCE-D is gated */
#define MTK_MMSYS_VA_SETTLE_US		100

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

#define SMI_LARB_NONSEC_CON(port)	(0x380 + 4 * (port))
#define SMI_LARB_SEC_CON(port)		(0xf80 + 4 * (port))
#define MTK_MMSYS_VA_DUMP_PORTS		7
#define SPM_PWR_CON_ACKS		GENMASK(31, 30)
#define MMSYS_SEC_STA			0x0fc
#define MMSYS_SEC_EN0			0xa00
#define MMSYS_OVL_CON			0xc08

#define GCE_INIT_APSRC			BIT(0)
#define GCE_INIT_CORE			BIT(1)
#define GCE_INIT_TOKENS			BIT(2)
#define GCE_INIT_DUMP			BIT(3)
#define MMINFRA_CG_CON0			0x100
#define MMINFRA_CG_SET0			0x104
#define MMINFRA_CG_CLR0			0x108
#define MMINFRA_CG_CON1			0x110
#define MMINFRA_CG_SET1			0x114
#define MMINFRA_CG_CLR1			0x118
#define MMINFRA_CG0_GCE			(BIT(0) | BIT(1))
#define MMINFRA_CG1_GCE26M		BIT(17)

/*
 * MT6878: the boot loader path is programmed by a secure boot stage
 * (bl2_ext, before BL31), and after a power down of the DISP domain parts
 * of the mmsys config (0x0fc, the crossbars 0xc08..0xe48) no longer take
 * non-secure writes. 1: keep the DISP domain powered through system sleep
 * (the mmsys device stays on the awake path, the domain is an active
 * wakeup one), so the path survives; 0: let it go down, and MM_INFRA
 * with it once its other users (display IOMMU, GCE) are idle. What opens
 * the registers again is the firmware's DISP_VA program: with the DISP_VA
 * chain of the board (disp_va_chain), 0 is what the hardware expects;
 * without the chain the display freezes after the sleep.
 * Default 0: on the Titan 2 the full deep sleep (26M and vcore off) with a
 * complete resume, display back on, needs the domain allowed to go off.
 * mtk_mmsys.keep_disp_on=1 opts back.
 */
static bool keep_disp_on;
module_param(keep_disp_on, bool, 0644);
MODULE_PARM_DESC(keep_disp_on, "Keep the display power domain on through system sleep (default 0: the domain may go off, as in the deep sleep tests; 1: kept on, as after a DISP power cycle the mmsys crossbars and 0x0fc may no longer be writable from the normal world, see disp_va_chain)");

/*
 * With keep_disp_on the GCE-D stays powered through the sleep, and its
 * GCE_GCTL_VALUE keeps the value it has while MM_INFRA is on: 0x20002,
 * software mode for the apsrc request with the request set (the MediaTek
 * kernel writes this at every MM_INFRA power on, "enable gce apsrc", and
 * 0 at its PRE_OFF, "disable gce apsrc": mtk-mminfra-debug.c). The SPM
 * then sees a GCE-D request for the whole sleep (gce_d in the mtk-lpm
 * requests). Nothing here uses the GCE: 1 writes 0 for the sleep, as the
 * downstream kernel before MM_INFRA goes down, and the old value back on resume.
 * TODO: 0x20002 is also read right after an MM_INFRA power on, before
 * the kernel writes it: reset value or set by the firmware?
 */
static bool sleep_gce_apsrc_off = true;
module_param(sleep_gce_apsrc_off, bool, 0644);
MODULE_PARM_DESC(sleep_gce_apsrc_off,
		 "With keep_disp_on, drop the GCE-D apsrc request (GCE_GCTL_VALUE 0) for the sleep (default 1)");

/*
 * With keep_disp_on the SPM still sees an MMSYS request for apsrc, ddren
 * and vrf18 through the whole sleep (SPM_REQ_STA_10 bits 10..12, never set
 * in the deep sleep logs of the factory firmware): DRAM cannot go to self refresh, 26M stays
 * on. Two experiments to drop it while DISP stays powered, both off by
 * default and undone on resume:
 * sleep_sodi: a value for MMSYS_SODI_REQ_MASK (0x0f4), the register through
 *   which the MediaTek DRM driver selects/forces the mmsys DRAM requests
 *   (mt6878_mtk_sodi_config: |= 0x6c0; bits 0/1 select apsrc/ddren, 8..11
 *   select and 12..15 force the RDMA PD/CG modes); -1: not touched;
 * sleep_cg_off: gate every mmsys clock that is open (CG_CON0/1) for the
 *   sleep, open the same ones again on resume.
 * MMSYS_MISC (0x0f0), the SODI mask and MMSYS_EMI_REQ_CTL (0x0f8) are logged
 * at every suspend with keep_disp_on.
 */
static int sleep_sodi = -1;
module_param(sleep_sodi, int, 0644);
MODULE_PARM_DESC(sleep_sodi,
		 "With keep_disp_on, MMSYS_SODI_REQ_MASK (0x0f4) for the sleep (experiment; default -1: untouched)");

static bool sleep_cg_off;
module_param(sleep_cg_off, bool, 0644);
MODULE_PARM_DESC(sleep_cg_off,
		 "With keep_disp_on, gate the open mmsys clocks for the sleep (experiment; default 0)");

#define MMSYS_MISC			0x0f0
#define MMSYS_SODI_REQ_MASK		0x0f4
#define MMSYS_EMI_REQ_CTL		0x0f8

static bool keep_boot_path = true;
module_param(keep_boot_path, bool, 0644);
MODULE_PARM_DESC(keep_boot_path,
		 "Write the display path of the boot loader back after a power down (MT6878)");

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
	/* config registers of boot_path->cfg_ranges at probe */
	u32 *cfg_boot;
	void __iomem *gce;
	void __iomem *mminfra_cfg;
	/* GCE_GCTL_VALUE before the sleep, see sleep_gce_apsrc_off */
	u32 gce_gctl_saved;
	bool gce_gctl_cleared;
	/* sleep_sodi, sleep_cg_off: what to put back on resume */
	u32 sodi_saved;
	bool sodi_set;
	u32 cg_gated[2];
	struct platform_device *clks_pdev;
	struct platform_device *drm_pdev;
	spinlock_t lock; /* protects mmsys_sw_rst_b reg */
	struct reset_controller_dev rcdev;
	struct cmdq_client_reg cmdq_base;
	/* disp_va_chain: the display IOMMU node, SPM DIS0_PWR_CON, the larbs */
	struct device_node *va_iommu_np;
	void __iomem *spm_disp_pwr_con;
	void __iomem *va_larb[2];
	unsigned int va_chains;
	/*
	 * mtk_mmsys_disp_va_enable(): the IOMMU node has a secure bank, the
	 * program ran since DISP was last powered off, DISP power-offs seen
	 */
	bool va_bank;
	bool va_ran;
	/* mmsys 0x0fc as the boot loader left it, written back after a run */
	u32 sec_sta_boot;
	unsigned int va_dis0_offs;
	struct notifier_block va_genpd_nb;
	/*
	 * MM_INFRA power-offs (GCE-D with it), counted through the display
	 * IOMMU's power domain; the counts at the previous run
	 */
	struct notifier_block va_mminfra_nb;
	struct device *va_mminfra_dev;
	unsigned int va_mminfra_offs;
	unsigned int va_last_dis0_offs, va_last_mminfra_offs;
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

static unsigned int mtk_mmsys_cfg_words(const struct mtk_mmsys_boot_path *path)
{
	unsigned int i, n = 0;

	for (i = 0; i < path->num_cfg_ranges; i++)
		n += (path->cfg_ranges[i].end - path->cfg_ranges[i].start) / 4;
	return n;
}

static void mtk_mmsys_cfg_read(struct device *dev, struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	unsigned int i, n = 0, words = mtk_mmsys_cfg_words(path);
	u16 off;

	if (!words)
		return;
	mmsys->cfg_boot = devm_kcalloc(dev, words, sizeof(u32), GFP_KERNEL);
	if (!mmsys->cfg_boot)
		return;
	for (i = 0; i < path->num_cfg_ranges; i++)
		for (off = path->cfg_ranges[i].start;
		     off < path->cfg_ranges[i].end; off += 4)
			mmsys->cfg_boot[n++] = readl(mmsys->regs + off);
}

/* mmsys config registers that differ from probe, clock gates left out */
static void mtk_mmsys_cfg_compare(struct device *dev, struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	unsigned int i, n = 0, shown = 0, differ = 0;
	u16 off;
	u32 val;

	if (!mmsys->cfg_boot)
		return;
	for (i = 0; i < path->num_cfg_ranges; i++) {
		for (off = path->cfg_ranges[i].start;
		     off < path->cfg_ranges[i].end; off += 4, n++) {
			if (off == path->cg_sta[0] || off == path->cg_sta[1])
				continue;
			val = readl(mmsys->regs + off);
			if (val == mmsys->cfg_boot[n])
				continue;
			differ++;
			if (shown++ < 96)
				dev_info(dev, "boot path: config +%#05x: boot %08x now %08x\n",
					 off, mmsys->cfg_boot[n], val);
		}
	}
	dev_info(dev, "boot path: %u config registers differ from the boot state\n",
		 differ);
}

static u32 mtk_mmsys_gce_token(struct mtk_mmsys *mmsys, u16 token)
{
	writel(token, mmsys->gce + GCE_SYNC_TOKEN_ID);
	return readl(mmsys->gce + GCE_SYNC_TOKEN_VAL);
}

/* GCE-D core registers and its enabled threads, see gce_init bit 3 */
static void mtk_mmsys_gce_dump(struct device *dev, struct mtk_mmsys *mmsys,
			       const char *when)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	void __iomem *gce = mmsys->gce;
	unsigned int i, shown = 0;

	dev_info(dev, "boot path: GCE %s: bus gctl %08x, gctl value %08x, slot cycles %08x, tpr mask %08x, tokens start %u end %u disp lock %u\n",
		 when, readl(gce + GCE_BUS_GCTL), readl(gce + GCE_GCTL_VALUE),
		 readl(gce + GCE_THR_SLOT_CYCLES), readl(gce + GCE_TPR_MASK),
		 mtk_mmsys_gce_token(mmsys, path->disp_va_start),
		 mtk_mmsys_gce_token(mmsys, path->disp_va_end),
		 path->num_gce_tokens ?
		 mtk_mmsys_gce_token(mmsys, path->gce_tokens[path->num_gce_tokens - 1]) : 0);

	for (i = 0; i < GCE_THR_COUNT; i++) {
		void __iomem *thr = gce + GCE_THR_BASE + i * GCE_THR_SIZE;

		if (!(readl(thr + GCE_THR_ENABLE) & BIT(0)))
			continue;
		shown++;
		dev_info(dev, "boot path: GCE %s: thread %u pc %08x end %08x status %08x wait %08x\n",
			 when, i, readl(thr + GCE_THR_CURR_ADDR),
			 readl(thr + GCE_THR_END_ADDR), readl(thr + GCE_THR_STATUS),
			 readl(thr + GCE_THR_WAIT_TOKEN));
	}
	if (!shown)
		dev_info(dev, "boot path: GCE %s: no thread enabled (or none visible)\n",
			 when);
}

/* The GCE-D power up steps of the MediaTek kernel, see gce_init */
static void mtk_mmsys_gce_init(struct device *dev, struct mtk_mmsys *mmsys,
			       unsigned int steps)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	void __iomem *gce = mmsys->gce;
	unsigned int i;

	if (steps & GCE_INIT_APSRC)
		writel(GCE_GCTL_APSRC, gce + GCE_GCTL_VALUE);

	if (steps & GCE_INIT_CORE) {
		writel(readl(gce + GCE_BUS_GCTL) | GCE_BUS_ULTRA_EN,
		       gce + GCE_BUS_GCTL);
		writel(GCE_TPR_EN, gce + GCE_TPR_MASK);
		writel(GCE_THR_ACTIVE_SLOT_CYCLES, gce + GCE_THR_SLOT_CYCLES);
	}

	if (steps & GCE_INIT_TOKENS) {
		for (i = 0; i <= GCE_EVENT_MAX; i++)
			writel(i, gce + GCE_SYNC_TOKEN_UPD);
		for (i = 0; i < path->num_gce_tokens; i++)
			writel(GCE_SYNC_TOKEN_SET | path->gce_tokens[i],
			       gce + GCE_SYNC_TOKEN_UPD);
	}
}

/* The GCE-D clock gates of MM_INFRA opened; the values before in @cg0, @cg1 */
static void mtk_mmsys_gce_clks_on(struct mtk_mmsys *mmsys, u32 *cg0, u32 *cg1)
{
	*cg0 = readl(mmsys->mminfra_cfg + MMINFRA_CG_CON0);
	*cg1 = readl(mmsys->mminfra_cfg + MMINFRA_CG_CON1);
	if (*cg0 & MMINFRA_CG0_GCE)
		writel(*cg0 & MMINFRA_CG0_GCE, mmsys->mminfra_cfg + MMINFRA_CG_CLR0);
	if (*cg1 & MMINFRA_CG1_GCE26M)
		writel(MMINFRA_CG1_GCE26M, mmsys->mminfra_cfg + MMINFRA_CG_CLR1);
}

/*
 * The DISP_VA handshake, see disp_va and disp_va_chain, with the gce_init
 * @steps before it; DISP_VA_END is polled for @timeout_us (0: 200 polls);
 * returns whether DISP_VA_END came, and in @taken (if not NULL) whether
 * DISP_VA_START was taken
 */
static bool mtk_mmsys_disp_va(struct device *dev, struct mtk_mmsys *mmsys,
			      unsigned int steps, unsigned int timeout_us,
			      bool *taken)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	struct arm_smccc_res res, pre_on = { 0 }, pre_off = { 0 };
	bool prebuilt = READ_ONCE(disp_va_prebuilt);
	u32 cg0, cg1, end = 0, end0, start = 0;
	ktime_t until;
	int i;

	if (taken)
		*taken = false;
	if (!mmsys->gce || !mmsys->mminfra_cfg)
		return false;

	/* the GCE clocks, as the MediaTek driver powers the GCE for the call */
	mtk_mmsys_gce_clks_on(mmsys, &cg0, &cg1);

	if (steps & GCE_INIT_DUMP)
		mtk_mmsys_gce_dump(dev, mmsys, "before the setup");
	mtk_mmsys_gce_init(dev, mmsys, steps);

	/* a stale DISP_VA_END must not look like an answer */
	end0 = mtk_mmsys_gce_token(mmsys, path->disp_va_end);
	writel(path->disp_va_end, mmsys->gce + GCE_SYNC_TOKEN_UPD);

	if (prebuilt)
		arm_smccc_smc(MTK_MMSYS_SIP_CMDQ_CONTROL,
			      MTK_MMSYS_SIP_PREBUILT_ENABLE, MTK_MMSYS_GCE_D_HWID,
			      0, 0, 0, 0, 0, &pre_on);
	arm_smccc_smc(MTK_MMSYS_SIP_CMDQ_CONTROL, MTK_MMSYS_SIP_ENABLE_DISP_VA,
		      0, 0, 0, 0, 0, 0, &res);
	writel(GCE_SYNC_TOKEN_SET | path->disp_va_start,
	       mmsys->gce + GCE_SYNC_TOKEN_UPD);
	until = ktime_add_us(ktime_get(), timeout_us);
	for (i = 0; timeout_us || i < 200; i++) {
		end = mtk_mmsys_gce_token(mmsys, path->disp_va_end);
		if (end || (timeout_us && ktime_after(ktime_get(), until)))
			break;
		usleep_range(100, 200);
	}
	/* 0: a GCE thread waited for it and took it */
	start = mtk_mmsys_gce_token(mmsys, path->disp_va_start);
	if (steps & GCE_INIT_DUMP)
		mtk_mmsys_gce_dump(dev, mmsys, "after the handshake");
	if (prebuilt)
		arm_smccc_smc(MTK_MMSYS_SIP_CMDQ_CONTROL,
			      MTK_MMSYS_SIP_PREBUILT_DISABLE, MTK_MMSYS_GCE_D_HWID,
			      0, 0, 0, 0, 0, &pre_off);
	dev_info(dev, "boot path: DISP_VA call a0 %#lx, prebuilt %s (a0 %#lx/%#lx), mminfra cg %08x %08x -> %08x %08x, end token before %u, start token %u (0: taken), end token %u after %d polls\n",
		 res.a0, prebuilt ? "on" : "off", pre_on.a0, pre_off.a0,
		 cg0, cg1, readl(mmsys->mminfra_cfg + MMINFRA_CG_CON0),
		 readl(mmsys->mminfra_cfg + MMINFRA_CG_CON1),
		 end0, start, end, i);
	/* a GCE wait would have consumed both tokens */
	writel(path->disp_va_end, mmsys->gce + GCE_SYNC_TOKEN_UPD);
	writel(path->disp_va_start, mmsys->gce + GCE_SYNC_TOKEN_UPD);

	if (taken)
		*taken = !start;
	return end;
}

/* see disp_va_dump */
static void mtk_mmsys_va_dump(struct device *dev, struct mtk_mmsys *mmsys,
			      const char *when)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	char buf[MTK_MMSYS_VA_DUMP_PORTS * 18 + 1];
	unsigned int i, p, n;

	if (!READ_ONCE(disp_va_dump))
		return;

	dev_info(dev, "disp va %s: mmsys 0x0fc %08x, 0xa00..0xa08 %08x %08x %08x, 0xc08 %08x\n",
		 when, readl(mmsys->regs + MMSYS_SEC_STA),
		 readl(mmsys->regs + MMSYS_SEC_EN0),
		 readl(mmsys->regs + MMSYS_SEC_EN0 + 4),
		 readl(mmsys->regs + MMSYS_SEC_EN0 + 8),
		 readl(mmsys->regs + MMSYS_OVL_CON));

	/* the larbs only with their clock running */
	if (readl(mmsys->regs + path->cg_sta[0]) & BIT(path->larb_cg_bit)) {
		dev_info(dev, "disp va %s: SMI clock gated, larbs not read\n", when);
		return;
	}
	for (i = 0; i < ARRAY_SIZE(mmsys->va_larb); i++) {
		void __iomem *larb = mmsys->va_larb[i];

		if (!larb)
			continue;
		for (p = 0, n = 0; p < MTK_MMSYS_VA_DUMP_PORTS; p++)
			n += scnprintf(buf + n, sizeof(buf) - n, " %08x/%08x",
				       readl(larb + SMI_LARB_SEC_CON(p)),
				       readl(larb + SMI_LARB_NONSEC_CON(p)));
		dev_info(dev, "disp va %s: larb%u ports 0..%u sec/nonsec con:%s\n",
			 when, i, MTK_MMSYS_VA_DUMP_PORTS - 1, buf);
	}
}

static bool mtk_mmsys_va_chain_on(struct mtk_mmsys *mmsys)
{
	return mmsys->va_iommu_np && mmsys->gce && mmsys->mminfra_cfg &&
	       READ_ONCE(disp_va_chain);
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
		dev_info(dev, "boot path: clock gates %u: %08x -> %08x (boot %08x)\n",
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

static const char *mtk_mmsys_va_iommu_state(struct platform_device *iommu,
					    int ret)
{
	return !iommu ? "not found" : !device_is_bound(&iommu->dev) ?
	       "not bound" : ret ? "resume failed" : "resumed";
}

/* The DISP_VA power-up chain, see disp_va_chain; returns whether it ended */
static bool mtk_mmsys_disp_va_chain(struct device *dev, struct mtk_mmsys *mmsys)
{
	struct platform_device *iommu;
	struct arm_smccc_res devapc;
	int iommu_ret;
	u32 pwr = 0;
	bool acked, end = false;

	mmsys->va_chains++;

	/* 1. MM_INFRA is on: the DEVAPC call (GCE apsrc below, gce_init bit 0) */
	arm_smccc_smc(MTK_MMSYS_SIP_CMDQ_CONTROL, MTK_MMSYS_SIP_DEVAPC_DISABLE,
		      0, 0, 0, 0, 0, 0, &devapc);

	/* 2. the display IOMMU resumed: secure bank restored */
	iommu_ret = mtk_mmsys_va_iommu_get(mmsys, &iommu);

	/* 3. DIS0 acked, or the firmware skips its program */
	if (mmsys->spm_disp_pwr_con)
		pwr = readl(mmsys->spm_disp_pwr_con);
	acked = (pwr & SPM_PWR_CON_ACKS) == SPM_PWR_CON_ACKS;

	/* 4. the handshake */
	mtk_mmsys_va_dump(dev, mmsys, "before");
	if (acked)
		end = mtk_mmsys_disp_va(dev, mmsys,
					READ_ONCE(gce_init) | GCE_INIT_APSRC, 0, NULL);
	mtk_mmsys_va_dump(dev, mmsys, "after");

	/* 5. the bank is backed up again at the IOMMU's runtime suspend */
	if (!iommu_ret)
		pm_runtime_put(&iommu->dev);

	dev_info(dev, "disp va chain #%u: devapc a0 %#lx, display IOMMU %s (%d), DIS0_PWR_CON %08x%s, end token %s\n",
		 mmsys->va_chains, devapc.a0,
		 mtk_mmsys_va_iommu_state(iommu, iommu_ret),
		 iommu_ret, pwr, acked ? "" : " (not acked: handshake skipped)",
		 end ? "came" : "did not come");
	if (iommu)
		put_device(&iommu->dev);
	return end;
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
			dev_info(dev, "disp va run #%u: %s read memory at %08x: set to relay (+%#05x %08x)\n",
				 mmsys->va_chains, blk->name,
				 readl(kept->regs + blk->dma_reg), blk->relay_reg,
				 readl(kept->regs + blk->relay_reg));
		}
	}
}

/* At probe: what the blocks with a memory read were left doing */
static void mtk_mmsys_kept_dma_log(struct device *dev, struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	unsigned int i;

	for (i = 0; i < path->num_blocks; i++) {
		const struct mtk_mmsys_keep_block *blk = &path->blocks[i];
		const struct mtk_mmsys_kept *kept = &mmsys->kept[i];

		if (!blk->dma_reg)
			continue;
		if (!kept->vals) {
			dev_info(dev, "boot path: %s not in the path, its memory read not checked\n",
				 blk->name);
			continue;
		}
		dev_info(dev, "boot path: %s en %08x +%#05x %08x addr %08x: memory read %s\n",
			 blk->name, readl(kept->regs), blk->relay_reg,
			 readl(kept->regs + blk->relay_reg),
			 readl(kept->regs + blk->dma_reg),
			 mtk_mmsys_kept_dma_on(blk, kept) ? "ON" : "off");
	}
}

static int mtk_mmsys_va_mminfra_cb(struct notifier_block *nb,
				   unsigned long action, void *data)
{
	struct mtk_mmsys *mmsys = container_of(nb, struct mtk_mmsys, va_mminfra_nb);

	if (action == GENPD_NOTIFY_OFF)
		mmsys->va_mminfra_offs++;
	return NOTIFY_OK;
}

static void mtk_mmsys_va_mminfra_remove(void *data)
{
	struct mtk_mmsys *mmsys = data;

	dev_pm_genpd_remove_notifier(mmsys->va_mminfra_dev);
	put_device(mmsys->va_mminfra_dev);
}

/*
 * Count MM_INFRA power-offs from the first run on: a power domain notifier
 * on the display IOMMU, which sits in MM_INFRA (as does GCE-D, which has no
 * device here). Its driver registers none of its own.
 */
static void mtk_mmsys_va_mminfra_watch(struct device *dev, struct mtk_mmsys *mmsys,
				       struct platform_device *iommu)
{
	int ret;

	if (mmsys->va_mminfra_dev || !iommu)
		return;
	mmsys->va_mminfra_nb.notifier_call = mtk_mmsys_va_mminfra_cb;
	ret = dev_pm_genpd_add_notifier(&iommu->dev, &mmsys->va_mminfra_nb);
	if (ret) {
		dev_info(dev, "disp va: MM_INFRA power-offs not counted (%d)\n", ret);
		mmsys->va_mminfra_dev = ERR_PTR(ret);
		return;
	}
	mmsys->va_mminfra_dev = get_device(&iommu->dev);
	if (devm_add_action_or_reset(dev, mtk_mmsys_va_mminfra_remove, mmsys))
		mmsys->va_mminfra_dev = ERR_PTR(-ENOMEM);
}

/* GCE-D after a run, see disp_va_gce_release */
static void mtk_mmsys_gce_release(struct device *dev, struct mtk_mmsys *mmsys)
{
	int gctl = READ_ONCE(disp_va_gce_gctl);

	if (!READ_ONCE(disp_va_gce_release))
		return;
	usleep_range(MTK_MMSYS_VA_SETTLE_US, 2 * MTK_MMSYS_VA_SETTLE_US);
	if (gctl >= 0)
		writel(gctl, mmsys->gce + GCE_GCTL_VALUE);
	writel(MMINFRA_CG0_GCE, mmsys->mminfra_cfg + MMINFRA_CG_SET0);
	writel(MMINFRA_CG1_GCE26M, mmsys->mminfra_cfg + MMINFRA_CG_SET1);
	dev_info(dev, "disp va run #%u: GCE-D released: mminfra cg %08x %08x, gctl %s\n",
		 mmsys->va_chains, readl(mmsys->mminfra_cfg + MMINFRA_CG_CON0),
		 readl(mmsys->mminfra_cfg + MMINFRA_CG_CON1),
		 gctl >= 0 ? "written" : "untouched");
}

/*
 * mmsys 0x0fc: 0x111 at boot, 0 after a power cycle of DISP. Not written:
 * a write does not read back even after the program, no driver of the
 * display writes it, and the picture does not depend on it.
 * Only logged next to the boot value.
 */
static void mtk_mmsys_sec_sta_log(struct device *dev, struct mtk_mmsys *mmsys)
{
	dev_info(dev, "disp va run #%u: mmsys 0x0fc %08x (boot %08x)\n",
		 mmsys->va_chains, readl(mmsys->regs + MMSYS_SEC_STA),
		 mmsys->sec_sta_boot);
}

/*
 * The DISP_VA program for a display behind the M4U, run by
 * mtk_mmsys_disp_va_enable().
 * The caller has the display powered (DIS0, and MM_INFRA above it), the
 * display IOMMU's bank 0 programmed (its runtime resume through the larb
 * and the SMI common), its own layers off and NONSEC_CON MMU_EN set on its
 * larb ports (mtk-smi, at the larb's runtime resume). Then, in this order:
 *  1. the GCE-D clocks on, then the DEVAPC call (x1 = 7, GCE VA mode) and
 *     GCE_GCTL_VALUE = 0x20002, as after every MM_INFRA power-on;
 *  2. the boot loader's mmsys clock gates and the one of the engine the
 *     program writes last (WDMA1), so that its register writes complete;
 *     the WDMA1 gate stays open until DISP goes off: the program writes
 *     WDMA1 after its end token, and that write cannot be seen complete;
 *  3. the layers and extended layers of the other kept OVLs off, and
 *     POSTMASK0 set to relay if it reads its pattern from memory;
 *  4. a runtime PM reference on the display IOMMU;
 *  5. DIS0 acked (DIS0_PWR_CON bits 31:30), else the firmware skips;
 *  6. one log line of that state, then up to MTK_MMSYS_VA_ATTEMPTS tries,
 *     1 ms apart, each: with the IOMMU's secure bank the secure bank init
 *     (SiP 0x514 a1 0x400; a valid bank 4 then does not depend on an
 *     earlier backup/restore pair), token 693 reset, SiP
 *     0x518 x1 = 1, token 692 set, token 693 awaited for up to 20 ms;
 *  7. GCE-D released (disp_va_gce_release), the IOMMU reference dropped;
 *  8. start token taken and end token set, both required.
 * The run logs the DISP and MM_INFRA power-offs since the previous run.
 * Returns 0 when the program ran, -EIO otherwise.
 */
static int mtk_mmsys_disp_va_run(struct device *dev, struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	struct arm_smccc_res devapc, bank = { 0 };
	struct platform_device *iommu;
	unsigned int dis0_offs, mminfra_offs, attempt = 0;
	bool acked, taken = false, end = false, va_cg = false, bank_init;
	u32 cg0, cg1, pwr = 0, va_mode;
	int iommu_ret;

	mmsys->va_chains++;
	dis0_offs = mmsys->va_dis0_offs;
	mminfra_offs = mmsys->va_mminfra_offs;

	/* 1. MM_INFRA is on: GCE-D clocked first, then VA mode and apsrc */
	mtk_mmsys_gce_clks_on(mmsys, &cg0, &cg1);
	arm_smccc_smc(MTK_MMSYS_SIP_CMDQ_CONTROL, MTK_MMSYS_SIP_DEVAPC_DISABLE,
		      0, 0, 0, 0, 0, 0, &devapc);
	writel(GCE_GCTL_APSRC, mmsys->gce + GCE_GCTL_VALUE);

	/* 2. the clocks of what the program writes */
	mtk_mmsys_boot_cg_restore(dev, mmsys);
	if (path->va_cg_bit >= 0 &&
	    (readl(mmsys->regs + path->cg_sta[0]) & BIT(path->va_cg_bit))) {
		writel(BIT(path->va_cg_bit), mmsys->regs + path->cg_clr[0]);
		va_cg = true;
	}

	/* 3. no layer of ours reads a physical address once it translates */
	mtk_mmsys_kept_dma_off(dev, mmsys);

	/* 4. the display IOMMU on */
	iommu_ret = mtk_mmsys_va_iommu_get(mmsys, &iommu);
	if (!iommu_ret)
		mtk_mmsys_va_mminfra_watch(dev, mmsys, iommu);
	bank_init = !iommu_ret && mmsys->va_bank && READ_ONCE(disp_va_bank_init);

	/* 5. DIS0 acked */
	if (mmsys->spm_disp_pwr_con)
		pwr = readl(mmsys->spm_disp_pwr_con);
	acked = (pwr & SPM_PWR_CON_ACKS) == SPM_PWR_CON_ACKS;

	/* 6. what the firmware finds, right before the program */
	va_mode = readl(mmsys->gce + GCE_VA_MODE_CTL);
	dev_info(dev, "disp va run #%u: since run #%u DISP off +%u (%u), MM_INFRA off %s%u (%u)%s\n",
		 mmsys->va_chains, mmsys->va_chains - 1,
		 dis0_offs - mmsys->va_last_dis0_offs, dis0_offs,
		 IS_ERR_OR_NULL(mmsys->va_mminfra_dev) ? "n/a " : "+",
		 mminfra_offs - mmsys->va_last_mminfra_offs, mminfra_offs,
		 va_cg ? "; WDMA1 gate opened, open until DISP goes off" : "");
	mmsys->va_last_dis0_offs = dis0_offs;
	mmsys->va_last_mminfra_offs = mminfra_offs;
	dev_info(dev, "disp va run #%u: DIS0_PWR_CON %08x (%s), GCE+0x54 %08x (va mode %s), mminfra cg %08x %08x -> %08x %08x, mmsys cg %08x %08x, devapc a0 %#lx, display IOMMU %s (%d), bank 4 init (a1 %#x) %s\n",
		 mmsys->va_chains, pwr, acked ? "acked" : "NOT acked", va_mode,
		 va_mode & GCE_VA_MODE ? "on" : "OFF", cg0, cg1,
		 readl(mmsys->mminfra_cfg + MMINFRA_CG_CON0),
		 readl(mmsys->mminfra_cfg + MMINFRA_CG_CON1),
		 readl(mmsys->regs + path->cg_sta[0]),
		 readl(mmsys->regs + path->cg_sta[1]), devapc.a0,
		 mtk_mmsys_va_iommu_state(iommu, iommu_ret), iommu_ret,
		 MTK_MMSYS_IOMMU_SEC_BANK4_INIT,
		 bank_init ? "before each try" : "not issued");

	mtk_mmsys_va_dump(dev, mmsys, "before");
	while (acked && !iommu_ret && attempt < MTK_MMSYS_VA_ATTEMPTS) {
		if (attempt++)
			usleep_range(MTK_MMSYS_VA_GAP_US, MTK_MMSYS_VA_GAP_US + 100);
		if (bank_init)
			arm_smccc_smc(MTK_SIP_KERNEL_IOMMU_CONTROL,
				      MTK_MMSYS_IOMMU_SEC_BANK4_INIT,
				      0, 0, 0, 0, 0, 0, &bank);
		end = mtk_mmsys_disp_va(dev, mmsys,
					READ_ONCE(gce_init) | GCE_INIT_APSRC,
					MTK_MMSYS_VA_TIMEOUT_US, &taken);
		dev_info(dev, "disp va run #%u: try %u/%u: bank 4 init a0 %s%#lx, start token %s, end token %u\n",
			 mmsys->va_chains, attempt, MTK_MMSYS_VA_ATTEMPTS,
			 bank_init ? "" : "(not issued) ", bank.a0,
			 taken ? "taken" : "NOT taken", end);
		if (taken && end)
			break;
	}
	mtk_mmsys_va_dump(dev, mmsys, "after");

	/* 7. GCE-D as when nothing uses it */
	mtk_mmsys_gce_release(dev, mmsys);

	/* the secure bank is backed up again at the IOMMU's runtime suspend */
	if (!iommu_ret)
		pm_runtime_put(&iommu->dev);
	if (iommu)
		put_device(&iommu->dev);

	/* 8. */
	if (!acked || iommu_ret || !taken || !end) {
		dev_err(dev, "disp va run #%u: DISP_VA program did NOT run (%s): display not enabled\n",
			mmsys->va_chains,
			!acked ? "DIS0 not acked, handshake skipped" :
			iommu_ret ? "display IOMMU not resumed, handshake skipped" :
			!taken ? "start token not taken in any try" :
			"no end token in any try");
		return -EIO;
	}
	dev_info(dev, "disp va run #%u: DISP_VA program ran at try %u/%u (start token taken, end token 1): display ports translate, mmsys config open\n",
		 mmsys->va_chains, attempt, MTK_MMSYS_VA_ATTEMPTS);
	mtk_mmsys_sec_sta_log(dev, mmsys);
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

	if (action == GENPD_NOTIFY_OFF) {
		WRITE_ONCE(mmsys->va_ran, false);
		mmsys->va_dis0_offs++;
	}
	return NOTIFY_OK;
}

static void mtk_mmsys_va_genpd_remove(void *dev)
{
	dev_pm_genpd_remove_notifier(dev);
}

/* disp_va_chain: the display IOMMU of the DT and the registers it checks */
static int mtk_mmsys_va_chain_setup(struct device *dev, struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	struct device_node *np;
	unsigned int i;
	int ret, nb_ret;

	if (!path->gce_base)
		return 0;
	np = of_parse_phandle(dev->of_node, "mediatek,disp-va-iommu", 0);
	if (!np)
		return 0;
	ret = devm_add_action_or_reset(dev, mtk_mmsys_put_node, np);
	if (ret)
		return ret;
	mmsys->va_iommu_np = np;

	if (path->spm_disp_pwr_con)
		mmsys->spm_disp_pwr_con = devm_ioremap(dev, path->spm_disp_pwr_con, 4);
	for (i = 0; i < ARRAY_SIZE(mmsys->va_larb); i++)
		if (path->larb_base[i])
			mmsys->va_larb[i] = devm_ioremap(dev, path->larb_base[i], SZ_4K);

	mmsys->va_bank = of_property_read_bool(np, "mediatek,secure-bank");
	mmsys->sec_sta_boot = readl(mmsys->regs + MMSYS_SEC_STA);

	/* DISP power-offs, for mtk_mmsys_disp_va_enable() */
	mmsys->va_genpd_nb.notifier_call = mtk_mmsys_va_genpd_cb;
	nb_ret = dev_pm_genpd_add_notifier(dev, &mmsys->va_genpd_nb);
	if (!nb_ret) {
		ret = devm_add_action_or_reset(dev, mtk_mmsys_va_genpd_remove, dev);
		if (ret)
			return ret;
	}

	dev_info(dev, "DISP_VA chain through %pOF before the path write-back: %s; DISP power-off notifier %s (%d)\n",
		 np, READ_ONCE(disp_va_chain) ? "on" : "off (disp_va_chain=0)",
		 nb_ret ? "not registered, path registers tell" : "registered",
		 nb_ret);
	mtk_mmsys_va_dump(dev, mmsys, "at probe");
	return 0;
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
	mtk_mmsys_cfg_read(dev, mmsys);
	mtk_mmsys_kept_dma_log(dev, mmsys);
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
	char lost_in[320], stuck_in[320];
	unsigned int i, j, len = 0, slen = 0, stuck0 = 0;
	bool chain = mtk_mmsys_va_chain_on(mmsys);
	u32 val;

	lost_in[0] = '\0';
	stuck_in[0] = '\0';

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

		unsigned int differ = 0, stuck = 0;
		u16 stuck_reg = 0;
		u32 stuck_val = 0, stuck_read = 0;

		if (!kept->vals)
			continue;

		for (j = 0; j < blk->num_regs; j++)
			if (readl(kept->regs + blk->regs[j]) != kept->vals[j])
				differ++;
		if (differ && len < sizeof(lost_in))
			len += scnprintf(lost_in + len, sizeof(lost_in) - len,
					 " %s:%u", blk->name, differ);

		for (j = 0; j < blk->num_regs; j++) {
			u16 reg = blk->regs[j];

			val = kept->vals[j];
			if (blk->skip_mask && reg == blk->skip_reg)
				val &= ~blk->skip_mask;
			/* the tables behind the engine are gone: pass pixels on */
			if (blk->relay_mask && reg == blk->relay_reg &&
			    (val & blk->relay_mask) != blk->relay_mask) {
				dev_info(dev, "boot path: %s set to relay, its tables are not kept\n",
					 blk->name);
				val |= blk->relay_mask;
			}
			writel(val, kept->regs + reg);
			if (readl(kept->regs + reg) != val) {
				dev_dbg(dev, "boot path: %s+%#05x reads %08x after writing %08x\n",
					blk->name, reg, readl(kept->regs + reg), val);
				if (!stuck++) {
					stuck_reg = reg;
					stuck_val = val;
					stuck_read = readl(kept->regs + reg);
				}
			}
		}
		if (!i)
			stuck0 = stuck;
		if (stuck && slen < sizeof(stuck_in))
			slen += scnprintf(stuck_in + slen, sizeof(stuck_in) - slen,
					  " %s:%u(+%#05x %08x->%08x)", blk->name,
					  stuck, stuck_reg, stuck_val, stuck_read);
	}

	/* the clock gates were ungated first, so all blocks were readable */
	dev_info(dev, "boot path: registers lost per block:%s\n",
		 len ? lost_in : " none");
	/* registers that read back otherwise right after the write */
	dev_info(dev, "boot path: writes that did not read back:%s\n",
		 slen ? stuck_in : " none");

	if (!stuck0)
		return;

	mtk_mmsys_cfg_compare(dev, mmsys);

	/* the retries below are the steps the chain already took */
	if (chain) {
		dev_info(dev, "boot path: %u mmsys registers do not read back after the DISP_VA chain\n",
			 stuck0);
		return;
	}

	if (READ_ONCE(devapc_retry)) {
		struct arm_smccc_res res;

		arm_smccc_smc(MTK_MMSYS_SIP_CMDQ_CONTROL,
			      MTK_MMSYS_SIP_DEVAPC_DISABLE, 0, 0, 0, 0, 0, 0,
			      &res);
		stuck0 = mtk_mmsys_boot_path_rewrite0(mmsys);
		dev_info(dev, "boot path: after the DEVAPC disable call (a0 %#lx): %u mmsys registers still do not read back\n",
			 res.a0, stuck0);
	}

	/*
	 * Only with a display IOMMU: the program turns translation on for the
	 * display larb ports, and an OVL that reads physical addresses would
	 * then fetch from nowhere.
	 */
	if (stuck0 && mmsys->va_iommu_np && READ_ONCE(disp_va)) {
		mtk_mmsys_disp_va(dev, mmsys, READ_ONCE(gce_init), 0, NULL);
		stuck0 = mtk_mmsys_boot_path_rewrite0(mmsys);
		dev_info(dev, "boot path: after the DISP_VA handshake: %u mmsys registers still do not read back\n",
			 stuck0);
		if (!stuck0)
			mtk_mmsys_cfg_compare(dev, mmsys);
	}
}

static void mtk_mmsys_boot_path_check(struct device *dev, struct mtk_mmsys *mmsys)
{
	unsigned int lost;

	lost = mtk_mmsys_boot_path_lost(dev, mmsys);
	if (!lost)
		return;

	if (!keep_boot_path) {
		dev_info(dev, "display path lost the boot loader state (%u registers), not written back\n",
			 lost);
		return;
	}

	mtk_mmsys_boot_path_restore(dev, mmsys);
	mmsys->boot_path_restores++;
	dev_info(dev, "display path lost the boot loader state (%u registers), written back\n",
		 lost);
}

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
 * -EOPNOTSUPP without a DISP_VA chain (no "mediatek,disp-va-iommu", no boot
 * loader path, or mtk_mmsys.disp_va_chain=0), -EIO when it did not run.
 */
int mtk_mmsys_disp_va_enable(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	unsigned int lost;
	int ret;

	if (!mmsys->kept || !mtk_mmsys_va_chain_on(mmsys))
		return -EOPNOTSUPP;

	lost = mtk_mmsys_boot_path_lost(dev, mmsys);
	if (READ_ONCE(mmsys->va_ran) && !lost)
		return 0;

	dev_info(dev, "disp va: %s (DISP off %u times, %u path registers lost): DISP_VA program before the path is written\n",
		 mmsys->va_chains ? "display power-on" : "first display enable",
		 mmsys->va_dis0_offs, lost);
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

	seq_printf(s, "written back: %u times, keep_boot_path=%d\n",
		   mmsys->boot_path_restores, keep_boot_path);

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

/* GCE-D apsrc request off for the sleep, see sleep_gce_apsrc_off */
static void mtk_mmsys_gce_apsrc_off(struct device *dev, struct mtk_mmsys *mmsys)
{
	u32 cg0, cg1, val;

	mmsys->gce_gctl_cleared = false;
	if (!READ_ONCE(sleep_gce_apsrc_off) || !mmsys->gce || !mmsys->mminfra_cfg)
		return;

	/* GCE registers only with its clocks running; we do not switch them */
	cg0 = readl(mmsys->mminfra_cfg + MMINFRA_CG_CON0);
	cg1 = readl(mmsys->mminfra_cfg + MMINFRA_CG_CON1);
	if ((cg0 & MMINFRA_CG0_GCE) || (cg1 & MMINFRA_CG1_GCE26M)) {
		dev_info(dev, "GCE-D clocks gated (mminfra cg %08x %08x): apsrc request left alone\n",
			 cg0, cg1);
		return;
	}

	val = readl(mmsys->gce + GCE_GCTL_VALUE);
	if (!val)
		return;
	writel(0, mmsys->gce + GCE_GCTL_VALUE);
	mmsys->gce_gctl_saved = val;
	mmsys->gce_gctl_cleared = true;
	dev_info(dev, "GCE-D apsrc request off for the sleep (gctl value %08x -> %08x)\n",
		 val, readl(mmsys->gce + GCE_GCTL_VALUE));
}

/* the mmsys DRAM requests for the sleep, see sleep_sodi and sleep_cg_off */
static void mtk_mmsys_sleep_reqs(struct device *dev, struct mtk_mmsys *mmsys)
{
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	int sodi = READ_ONCE(sleep_sodi);
	unsigned int i;

	mmsys->sodi_set = false;
	memset(mmsys->cg_gated, 0, sizeof(mmsys->cg_gated));
	dev_info(dev, "sleep: misc %08x, sodi req mask %08x, emi req ctl %08x, clock gates %08x %08x\n",
		 readl(mmsys->regs + MMSYS_MISC),
		 readl(mmsys->regs + MMSYS_SODI_REQ_MASK),
		 readl(mmsys->regs + MMSYS_EMI_REQ_CTL),
		 readl(mmsys->regs + path->cg_sta[0]),
		 readl(mmsys->regs + path->cg_sta[1]));

	if (sodi >= 0) {
		mmsys->sodi_saved = readl(mmsys->regs + MMSYS_SODI_REQ_MASK);
		writel(sodi, mmsys->regs + MMSYS_SODI_REQ_MASK);
		mmsys->sodi_set = true;
		dev_info(dev, "sleep: sodi req mask %08x -> %08x\n",
			 mmsys->sodi_saved,
			 readl(mmsys->regs + MMSYS_SODI_REQ_MASK));
	}

	if (READ_ONCE(sleep_cg_off)) {
		for (i = 0; i < ARRAY_SIZE(mmsys->cg_gated); i++) {
			/* the open ones: 0 bits; SET is CLR - 4, as CON + 4 */
			u32 open = ~readl(mmsys->regs + path->cg_sta[i]);

			writel(open, mmsys->regs + path->cg_clr[i] - 4);
			mmsys->cg_gated[i] = open;
		}
		dev_info(dev, "sleep: clock gates closed, now %08x %08x\n",
			 readl(mmsys->regs + path->cg_sta[0]),
			 readl(mmsys->regs + path->cg_sta[1]));
	}
}

static int mtk_mmsys_suspend(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	if (mmsys->kept && READ_ONCE(keep_disp_on)) {
		device_set_awake_path(dev);
		dev_info(dev, "keeping the display power domain on for the sleep\n");
		mtk_mmsys_gce_apsrc_off(dev, mmsys);
		mtk_mmsys_sleep_reqs(dev, mmsys);
	} else if (mmsys->kept && dev->pm_domain &&
		   !mtk_mmsys_va_chain_on(mmsys)) {
		/* without a domain in the DT it stays as the boot loader left it: on */
		dev_warn(dev, "the display power domain may go off for the sleep without a DISP_VA chain, the display may freeze\n");
	}
	return 0;
}

static int mtk_mmsys_resume(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_boot_path *path = mmsys->data->boot_path;
	unsigned int i;

	/* the clocks first: the domain stayed on, its registers kept */
	for (i = 0; path && i < ARRAY_SIZE(mmsys->cg_gated); i++) {
		if (mmsys->cg_gated[i])
			writel(mmsys->cg_gated[i], mmsys->regs + path->cg_clr[i]);
		mmsys->cg_gated[i] = 0;
	}
	if (mmsys->sodi_set) {
		writel(mmsys->sodi_saved, mmsys->regs + MMSYS_SODI_REQ_MASK);
		mmsys->sodi_set = false;
	}

	if (!mmsys->gce_gctl_cleared)
		return 0;
	mmsys->gce_gctl_cleared = false;

	/* the domain should have stayed on, the GCE with its clocks and state */
	if ((readl(mmsys->mminfra_cfg + MMINFRA_CG_CON0) & MMINFRA_CG0_GCE) ||
	    (readl(mmsys->mminfra_cfg + MMINFRA_CG_CON1) & MMINFRA_CG1_GCE26M)) {
		dev_warn(dev, "GCE-D clocks gated after the sleep: apsrc request not restored\n");
		return 0;
	}
	writel(mmsys->gce_gctl_saved, mmsys->gce + GCE_GCTL_VALUE);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_mmsys_pm_ops, mtk_mmsys_suspend,
				mtk_mmsys_resume);

static struct platform_driver mtk_mmsys_drv = {
	.driver = {
		.name = "mtk-mmsys",
		.of_match_table = of_match_mtk_mmsys,
		.pm = pm_sleep_ptr(&mtk_mmsys_pm_ops),
	},
	.probe = mtk_mmsys_probe,
	.remove = mtk_mmsys_remove,
};
module_platform_driver(mtk_mmsys_drv);

MODULE_AUTHOR("Yongqiang Niu <yongqiang.niu@mediatek.com>");
MODULE_DESCRIPTION("MediaTek SoC MMSYS driver");
MODULE_LICENSE("GPL");
