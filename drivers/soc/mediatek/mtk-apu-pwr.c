// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU power controller (RPC): power the APU on and boot its
 * RISC-V core, once per boot, from the kernel or from userspace.
 *
 * The SPM sleep program hands the APU a request (SPM2APU_CON APU_ARE_REQ)
 * and waits, without a timeout, for the APU register engine to drop its
 * acknowledge (APU_ARE_ACK). An APU left as the boot loader leaves it
 * never does, and every deep sleep hangs in that wait.
 *
 * Nothing runs at probe or at any initcall: probe only maps the RPC and
 * looks up the SPM syscon, and reads or writes no APU register.
 *
 * The automatic run (autostart, default 0): probe starts a delayed work on
 * the freezable system workqueue. Once the boot has completed
 * (system_state SYSTEM_RUNNING, the same gate as the attribute "stage")
 * it waits autostart_delay seconds (default 20) and then runs the power-on
 * and the RISC-V boot, exactly as w and r written to "stage", once per boot and
 * only when PWR_RDY bit 0 reads 0, no stage has woken the APU in this boot
 * and the device tree gives everything r needs; otherwise it logs why and
 * does nothing. From the start of w until the deep idle is done or the
 * run has stopped, a wakeup source is held and the PM prepare callback
 * refuses system sleep with -EBUSY, so a suspend cannot race the stages
 * or the deep idle handshake. A pending run cannot fire inside a suspend
 * (the workqueue is frozen). One summary line ends the run:
 * "autostart: deep idle done ..." or "autostart: stopped at w|r: ...".
 * Once the run has started, "stage" refuses b, w and r with -EPERM;
 * autostart=0 leaves the stages to userspace, as before.
 *
 * A stage runs once for each write to the device attribute "stage", late,
 * with the platform already brought up. What it finds is logged at debug
 * level, timeouts and faults as warnings:
 *
 *   echo a > /sys/bus/platform/drivers/mtk-apu-pwr/190f0000.system-controller/stage
 *
 *  - a (or 1, A), the status check: read SPM2APU_CON and the RPC power-ready, nothing else;
 *  - b (or 2, B), the wake-up: a, then the firmware enables the AFC and sends the RPC
 *    wake-up request, and the RPC power-ready, FSM stage and power
 *    acknowledge are polled. The wake is sent only when a read the
 *    power-ready as 0; an RPC already awake is not woken again, only
 *    polled;
 *  - w, the power-on: a, then, only for a fresh RPC (power-ready 0, never woken in this
 *    boot), the wake of b and its three polls, followed at once by the
 *    firmware clock gate enable (CG_EN), with no log, sleep or other
 *    access between the last poll and CG_EN. All results are kept in
 *    memory and logged only after CG_EN has returned, then SPM2APU_CON
 *    and the power-ready are read again. With the power-ready at 1, or
 *    after a b that sent the wake in this boot, w fails with -EPERM. w
 *    runs at most once per boot; a w that has sent its first SMC refuses
 *    any later w with -EPERM;
 *  - r, the RISC-V boot: a, then, after a successful w in this boot and with the
 *    power-ready still at 1, the boot of the APU RISC-V core: the config
 *    and IPI share buffers, the log buffer of the core and the APU IOMMU
 *    (M4U) tables are taken from the device's reserved memory and filled
 *    (the config names the log buffer), the counted interrupt lines
 *    (see below) are enabled, the OPP limit and driver config spare
 *    registers of the mailbox are written, the M4U normal bank is set
 *    up (see below), the config address is written to the mailbox, the
 *    mailbox is set up and its interrupt enabled, the firmware boot calls
 *    (SiP 0x51e ops 29, 7, 30, 9, 10, 11) are sent, and the INIT message
 *    of the RISC-V firmware is awaited for up to 10 s, with the M4U fault
 *    registers read every 10 ms meanwhile and every interrupt of the
 *    secure bank serviced through the firmware (see below). The write
 *    returns once INIT has come. From then on the interrupt thread
 *    acknowledges every message, logs each one and each channel
 *    announcement (NS_SERVICE, name and address), answers each time sync
 *    request (TIMESYNC, id 10) with the AP time, an 8-byte u64 of
 *    sched_clock() in ns, and answers the deep idle requests of the
 *    firmware: lock (0x5a00), power down (0x5a02) and unlock (0x5a01),
 *    for up to 90 s after INIT; after the power-down answer the mailbox
 *    is no longer accessed and the RPC power-ready drop and sleep status
 *    are polled, then SPM2APU_CON is read. The checksum of a message,
 *    sent or received, is the sum of its payload's little-endian u32
 *    words plus its trailing bytes packed into one more; the AP numbers
 *    its own messages from 0. The window ends with the deep idle, or with
 *    a stop; only then are the final interrupt and message counts logged.
 *    r runs at most once per boot. On any failure (a negative SMC return,
 *    a timeout, no INIT within 10 s, no deep idle within 90 s of INIT)
 *    the RISC-V core is stopped with op 12 while the APU is awake, the
 *    interrupt is disabled and the APU is left awake.
 *
 * The wake-up and the power-on leave the APU awake: they never put it back to sleep, so
 * deep sleep stays blocked (the SPM sees the APU request) until the next
 * reboot or until the booted RISC-V firmware takes the APU into deep
 * idle. There is no way to put it to sleep from the AP: that would write
 * the RPC, and RPC writes from the AP fault, since they are reserved to
 * the secure side. Writing s, S or 4 fails with -EPERM and logs why.
 *
 * In the status check and the wake-up each value is logged on its own line right after it
 * is read, before the next access, so the log shows how far a stage got
 * if an access faults. A summary line ends each stage. All waits are
 * bounded; on a timeout or a firmware error the stage logs it and stops,
 * the APU is left as it is, and the write fails with -EIO.
 *
 * One stage runs at a time; a write while one runs fails with -EBUSY.
 * Once a b, w or r stage has stopped on a failure, b, w and r are refused
 * with -EPERM until an a stage has run, so the state is looked at before
 * the next try. Once r has started, b and w are refused for good: the
 * RISC-V firmware owns the APU power from then on. Reading "stage" shows
 * the last stage, its result and the RISC-V state.
 *
 * The AP never writes an RPC register: the RPC is only read, and every
 * RPC and core control write (AFC, wake-up, clock gates, RISC-V reset and
 * start) is done by the firmware through the SiP call. The only APU blocks
 * the AP accesses are the RISC-V mailbox and the M4U normal bank, and only
 * in the RISC-V boot, after CG_EN, with the power-ready read at 1 just before each
 * batch of accesses. The other APU blocks hang the bus while unpowered and
 * are never touched.
 * SPM2APU_CON is read through the SPM syscon, never written.
 *
 * Diagnostics of the RISC-V boot that touch no APU register:
 *
 *  - counted interrupt lines: RISC-V mailbox 1, the RISC-V watchdog, the
 *    CE exception and the M4U banks 0 to 3, each requested disabled at
 *    probe and enabled when r starts. The handler only counts, logs the
 *    first time and disables its line; it reads nothing. The counts are
 *    logged at the end of the window. A count on a bank 1 to 3 line is
 *    a fault in that bank, seen without reading it. The bank 4 line is
 *    requested and counted the same way, but serviced (see below);
 *  - the BL31 log: read from userspace (/sys/kernel/debug/mtk-atf-log, and
 *    /sys/kernel/debug/mtk-atf-log-runtime for the runtime log of the
 *    debug-buffer pool) after the INIT wait, which r says in the log.
 *
 * The RISC-V core reaches memory other than its code through the APU
 * IOMMU (M4U), which comes out of every APU power-on at its reset values,
 * with no page table. The RISC-V boot therefore programs the M4U normal bank
 * itself, after CG_EN and before the mailbox and the boot calls: control,
 * clock gating, interrupt enables, the redirect address for faulting
 * accesses (a zeroed buffer), the page table base and a full TLB
 * invalidate, then a readback. If the control register already shows the
 * set-up done, the registers are not written again. The hypervisor owns
 * the page table base: it walks its own copy of the table, and while its
 * type2 mode is on (asked once per r, before the set-up), the page table
 * base reads back as the hypervisor's table, whatever was written, and
 * the mapped range is pushed to the hypervisor with its sync call and
 * then invalidated in the normal bank. The readback accepts exactly the
 * hypervisor's table with type2 on, and the value written otherwise.
 * The tables and buffers stay out of the hypervisor's page-table window
 * 0xf9e00000-0xfdffffff, checked at run time. The M4U is only touched
 * while the power-ready reads 1.
 *
 * Banks 1 to 4 behind the normal bank belong to the secure side: the
 * driver never maps, reads or writes them. The only things done for them
 * are two firmware calls:
 *
 *  - the secure bank (bank 4) init, SiP 0x514 SECURE_BANK_INIT for the
 *    APU M4U, sent in the normal-bank set-up after the redirect address
 *    and before the page table base, once per boot. The firmware then
 *    sets up bank 4 itself, which the RISC-V core's code fetch goes
 *    through. A non-zero return stops r before the page table base is
 *    written;
 *  - the bank 4 fault dump, SiP 0x514 TF_DUMP for the same bank, in which
 *    the firmware reads the bank's fault registers, returns them and
 *    clears the fault, which releases the stalled access. It is sent on
 *    every interrupt of the bank 4 line, from the line's interrupt thread
 *    under rv_lock, once the boot calls have started, before any
 *    power-down answer and only while the power-ready reads 1; a full TLB
 *    invalidate of the normal bank follows each. The fault is logged raw
 *    and decoded, rate-limited (a new IOVA always, up to 8 of them): the
 *    IOVA among the buffers and the APU IOVA windows of the firmware, and
 *    the fault id in INT_ID bits 11:8, 7 being the RISC-V core or its
 *    logger. The line stays enabled; it is disabled, with nothing sent,
 *    when more than 50 interrupts come within 1 s (storm guard), when it
 *    fires before the boot calls, once the power-down answer has gone out
 *    or with the power-ready at 0.
 *
 * No other SiP 0x514 command is ever sent.
 *
 * The device attribute "m4u", read when r starts, picks the table:
 *
 *  - identity (the default): the config and share buffer pages mapped at
 *    IOVA = physical address with two 4 KiB small pages in one level-2
 *    table, and the log buffer with one 1 MiB section, nothing else; each
 *    of the two ranges pushed to the hypervisor with its own sync call
 *    and range invalidate; r goes on to INIT and deep idle as described;
 *  - empty: no valid entry and nothing pushed to the hypervisor (the
 *    config still names the log buffer), so the first access of the
 *    RISC-V core to memory faults and is redirected to the zeroed buffer;
 *    the faults of the 10 s after op 11 are logged and r then stops as on
 *    a failure.
 *
 * The config and IPI share buffers and the M4U tables come from a small
 * reserved-memory pool below 4 GiB (memory-region 0), not from the page
 * allocator: the mailbox takes a 32-bit address, the M4U maps IOVA =
 * physical address, the pool is mapped write-combined with no cacheable
 * alias for a device that does not snoop the CPU caches, and its pages
 * never go back to Linux, so a RISC-V core or M4U that still holds their
 * addresses after a failure cannot scribble on or walk reused memory. The
 * 1 MiB log buffer is a no-map region of its own (memory-region 1), 1 MiB
 * aligned, mapped write-combined by the driver, for the same reasons and
 * because its section maps the whole 1 MiB range. For the same reason
 * the buffers are never freed and the module pins itself once that boot
 * has started.
 */

#include <linux/arm-smccc.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-direct.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/ratelimit.h>
#include <linux/regmap.h>
#include <linux/sched/clock.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <clocksource/arm_arch_timer.h>

/* APU RPC registers, only read */
#define APU_RPC_STATUS			0x014
#define  APU_RPC_STATUS_SLEEP		BIT(0)
#define APU_RPC_STATUS_1		0x034
#define  APU_RPC_STATUS_1_ONOFF_STAGE	BIT(13)
#define APU_RPC_INTF_PWR_RDY		0x044
#define  APU_RPC_PWR_RDY		BIT(0)
#define APU_RPC_PWR_ACK			0x048
#define  APU_RPC_PWR_ACK_MASK		GENMASK(1, 0)

/* SPM2APU_CON in the SPM block, only read */
#define SPM2APU_CON			0x414
#define  SPM2APU_CON_APU_ACTIVE_STATE	BIT(9)

/* firmware APU control: a1 = the operation, a2 = its step (0 for RV ops) */
#define MTK_SIP_APUSYS_CONTROL		MTK_SIP_SMC_CMD(0x51e)
#define APUSYS_OP_DEVAPC_INIT_RCX	7
#define APUSYS_OP_RV_RESET_MP		9
#define APUSYS_OP_RV_SETUP_BOOT		10
#define APUSYS_OP_RV_START_MP		11
#define APUSYS_OP_RV_STOP_MP		12
#define APUSYS_OP_PWR_RCX		26
#define APUSYS_OP_CE_MASK_INIT		29
#define APUSYS_OP_RV_SETUP_APUMMU	30
#define RCX_PWR_AFC_EN			0
#define RCX_PWR_WAKEUP_RPC		1
/* only for the power-on, right after a wake from a fresh RPC */
#define RCX_PWR_CG_EN			2
#define RCX_PWR_NUM			3

#define APU_POLL_US			50
#define APU_POLL_TIMEOUT_US		10000
#define APU_OFF_RDY_TIMEOUT_US		500000
#define APU_OFF_SLEEP_TIMEOUT_US	10000

/*
 * APU RISC-V mailbox, RISC-V boot only: accessed after CG_EN and only while the
 * RPC power-ready reads 1.
 */
#define APU_MBOX_INBOX(n)		(0x00 + 4 * (n))
#define APU_MBOX_OUTBOX(n)		(0x20 + 4 * (n))
#define APU_MBOX_SLOTS			4
#define APU_MBOX_HOST_CONFIG_ADDR	0x048
#define APU_MBOX_RV_PWR_STA_FLG		0x050
#define APU_MBOX_INBOX_IRQ		0x0c0
#define APU_MBOX_OUTBOX_IRQ		0x0c4
#define  APU_MBOX_OUTBOX_IRQ_FULL	GENMASK(APU_MBOX_SLOTS - 1, 0)
#define APU_MBOX_INBOX_IRQ_MASK		0x0d0
/* only the last header slot raises the RISC-V interrupt */
#define  APU_MBOX_INBOX_IRQ_LAST	BIT(APU_MBOX_SLOTS - 1)
#define  APU_MBOX_INBOX_IRQ_MASK_VAL	((u32)~APU_MBOX_INBOX_IRQ_LAST)
/* spare registers read by the RISC-V power firmware */
#define APU_MBOX_D_ACX_LIMIT_OPP	0x428
#define APU_MBOX_ACX0_LIMIT_OPP		0x42c
#define  APU_MBOX_LIMIT_OPP_NONE	0xffffffff
#define APU_MBOX_DRV_CFG_SYNC		0x43c

/* IPI ids (the firmware's numbering) and the message buffers */
#define APU_IPI_INIT			0
#define APU_IPI_NS_SERVICE		1
#define APU_IPI_DEEP_IDLE		2
#define APU_IPI_TIMESYNC		10
#define APU_IPI_MAX			23
#define APU_IPI_BUF_SIZE		256
/* RISC-V -> AP at +0, AP -> RISC-V at +256 */
#define APU_SHARE_RX_OFS		0
#define APU_SHARE_TX_OFS		APU_IPI_BUF_SIZE
#define APU_SHARE_SIZE			PAGE_ALIGN(2 * (size_t)APU_IPI_BUF_SIZE)

/* DEEP_IDLE message: {cmd, ack}, both u32 */
#define APU_DPIDLE_MSG_LEN		8
#define APU_DPIDLE_LOCK_IPI		0x5a00
#define APU_DPIDLE_UNLOCK_IPI		0x5a01
#define APU_DPIDLE_PDN_UNLOCK		0x5a02
#define APU_DPIDLE_ACK_OK		0

/* NS_SERVICE announcement: char name[32], u32 address */
#define APU_NS_NAME_LEN			32
#define APU_NS_MSG_LEN			(APU_NS_NAME_LEN + 4)

#define APU_RV_SEND_TIMEOUT_US		3000000
#define APU_RV_INIT_TIMEOUT_MS		10000
#define APU_RV_DEEP_IDLE_TIMEOUT_MS	90000
/* consecutive mbox0 interrupts with nothing in the outbox before giving up */
#define APU_RV_SPURIOUS_MAX		16

/*
 * APU IOMMU (M4U) normal bank, RISC-V boot only: accessed after CG_EN and only
 * while the RPC power-ready reads 1. Banks 1 to 4 behind it are never
 * mapped, read or written; bank 4 is set up and its fault read only by
 * the firmware, through the secure control calls below. All accesses are
 * 32-bit.
 */
#define APU_M4U_PT_BASE			0x000
#define  APU_M4U_PT_BASE_PA_31_7	GENMASK(31, 7)
#define  APU_M4U_PT_BASE_PA_34_32	GENMASK(2, 0)
#define  APU_M4U_PT_BASE_HYP		0xf9f10000
#define APU_M4U_INVALIDATE		0x020
#define  APU_M4U_INVALIDATE_RANGE	BIT(0)
#define  APU_M4U_INVALIDATE_ALL		BIT(1)
#define APU_M4U_INVLD_START		0x024
#define APU_M4U_INVLD_END		0x028
#define APU_M4U_INV_SEL_GEN2		0x02c
#define  APU_M4U_INV_SEL_EN0_EN1	(BIT(0) | BIT(1))
#define APU_M4U_DCM_DIS			0x050
#define APU_M4U_CTRL			0x110
#define  APU_M4U_CTRL_MON_EN		BIT(1)
#define  APU_M4U_CTRL_SYNC_INVLDT_EN	BIT(3)
#define APU_M4U_IVRP_PADDR		0x114
#define APU_M4U_INT_CONTROL0		0x120
#define  APU_M4U_INT_CONTROL0_VAL	0x63
#define  APU_M4U_INT_CLR		BIT(12)
#define APU_M4U_INT_MAIN_CONTROL	0x124
#define  APU_M4U_INT_MAIN_CONTROL_VAL	0x1fbf
#define APU_M4U_CPE_DONE		0x12c
#define APU_M4U_FAULT_ST1		0x134
#define  APU_M4U_FAULT_ST1_MMU0_TF	BIT(0)
#define APU_M4U_MMU0_FAULT_VA		0x13c
#define  APU_M4U_FAULT_VA_31_12		GENMASK(31, 12)
#define  APU_M4U_FAULT_VA_34_32		GENMASK(11, 9)
#define  APU_M4U_FAULT_VA_WRITE		BIT(1)
#define  APU_M4U_FAULT_VA_LAYER		BIT(0)
#define APU_M4U_MMU0_INVLD_PA		0x140
#define  APU_M4U_INVLD_PA_34_32		GENMASK(8, 6)
#define APU_M4U_MMU0_INT_ID		0x150
#define  APU_M4U_INT_ID_PORT		GENMASK(6, 2)

#define APU_M4U_CPE_POLL_US		10
#define APU_M4U_CPE_TIMEOUT_US		1000
#define APU_M4U_FAULT_POLL_MS		10
/* distinct faults logged in one INIT wait; all are counted */
#define APU_M4U_FAULT_LOG_MAX		16

/*
 * ARMv7 short-descriptor tables with the MediaTek extensions: a 64 KiB
 * level-1 table indexed by IOVA bits 33:20 and 1 KiB level-2 tables
 * indexed by IOVA bits 19:12. Entries for physical addresses below 4 GiB
 * only, so the PA bits 34:32 fields stay 0.
 */
#define APU_M4U_L1_SIZE			SZ_64K
#define APU_M4U_L2_SIZE			SZ_1K
#define APU_M4U_L1_INDEX(iova)		(((iova) >> 20) & GENMASK(13, 0))
#define APU_M4U_L2_INDEX(iova)		(((iova) >> 12) & GENMASK(7, 0))
/* level-1 table pointer: level-2 PA bits 31:10, NS_TABLE, type 0b01 */
#define APU_M4U_L1_TABLE_ADDR		GENMASK(31, 10)
#define APU_M4U_L1_TABLE		0x9
/* small page: PA bits 31:12, attributes nG | S | TEX 1, type 0b10 */
#define APU_M4U_L2_PAGE_ADDR		GENMASK(31, 12)
#define APU_M4U_L2_PAGE			0xc42
/* 1 MiB section: PA bits 31:20, attributes nG | S | TEX 1, NS, type 0b10 */
#define APU_M4U_L1_SECTION_ADDR		GENMASK(31, 20)
#define APU_M4U_L1_SECTION		0x000b1002
/* redirect target of faulting accesses */
#define APU_M4U_IVRP_SIZE		512
#define APU_M4U_IVRP_ALIGN		256

/*
 * Firmware M4U secure control, only ever with SECURE_BANK_INIT and TF_DUMP
 * for the secure bank of the APU M4U: a1 = type << 24 | id << 16 |
 * bank << 8 | cmd, a2..a7 = 0; a0 = 0 is success.
 */
#define MTK_SIP_IOMMU_SECURE_CONTROL	MTK_SIP_SMC_CMD(0x514)
#define APU_M4U_SEC_ARG(type, id, bank, cmd) \
	(((type) << 24) | ((id) << 16) | ((bank) << 8) | (cmd))
#define APU_M4U_SEC_TYPE_APU		1
#define APU_M4U_SEC_ID			0
#define APU_M4U_SEC_BANK		4
#define APU_M4U_SEC_BANK_INIT		0
#define APU_M4U_SEC_INIT_ARG \
	APU_M4U_SEC_ARG(APU_M4U_SEC_TYPE_APU, APU_M4U_SEC_ID, \
			APU_M4U_SEC_BANK, APU_M4U_SEC_BANK_INIT)

static_assert(APU_M4U_SEC_INIT_ARG == 0x01000400);

/*
 * TF_DUMP returns the fault registers of the faulting MMU of the bank:
 * a1 FAULT_VA (IOVA bits 31:12 and 34:32, PA bits 34:32, write, layer),
 * a2 INVLD_PA (PA bits 31:0), a3 INT_ID, whose bits 11:8 are the fault id
 * of the APU M4U. The firmware then clears the fault, which releases the
 * stalled access.
 */
#define APU_M4U_SEC_TF_DUMP		5
#define APU_M4U_SEC_TF_DUMP_ARG \
	APU_M4U_SEC_ARG(APU_M4U_SEC_TYPE_APU, APU_M4U_SEC_ID, \
			APU_M4U_SEC_BANK, APU_M4U_SEC_TF_DUMP)
#define  APU_M4U_TF_VA_PA_34_32		GENMASK(8, 6)
#define  APU_M4U_TF_INT_ID_FAULT	GENMASK(11, 8)
#define  APU_M4U_TF_FAULT_UP_OR_LOGGER	7

static_assert(APU_M4U_SEC_TF_DUMP_ARG == 0x01000405);

/*
 * The bank 4 line is serviced on every interrupt, with a storm guard:
 * more than APU_M4U4_STORM_MAX interrupts within APU_M4U4_STORM_MS
 * disable it. The decoded faults are logged rate-limited, except that the
 * first APU_M4U4_SEEN_MAX distinct IOVAs are always logged.
 */
#define APU_M4U4_STORM_MAX		50
#define APU_M4U4_STORM_MS		1000
#define APU_M4U4_LOG_BURST		10
#define APU_M4U4_SEEN_MAX		8

/*
 * The APU IOVA windows the firmware keeps for the APU secure table, to
 * place a bank 4 fault: the firmware window (6 MiB mapped by the boot
 * loader, 28 MiB reserved), the three shared windows of the GZ hypervisor
 * and two windows of unknown owner. Everything below the firmware window
 * counts as near 0.
 */
static const struct mtk_apu_m4u_win {
	u64 start;
	u64 end;
	const char *what;
} mtk_apu_m4u_wins[] = {
	{ 0x00000000, 0x001fffff,
	  "near 0, below every window: a zero or garbage pointer" },
	{ 0x00200000, 0x007fffff,
	  "firmware window, inside the 6 MiB mapped: should be mapped" },
	{ 0x00800000, 0x01dfffff,
	  "firmware window beyond the 6 MiB mapped: the firmware wants more" },
	{ 0x01e00000, 0x01ffffff,
	  "GZ shared window 0, mapped only by the GZ hypervisor" },
	{ 0x03000000, 0x03ffffff,
	  "GZ shared window 1, mapped only by the GZ hypervisor" },
	{ 0x04000000, 0x04ffffff,
	  "GZ shared window 2, mapped only by the GZ hypervisor" },
	{ 0x07e00000, 0x07ffffff, "unknown window (2 MiB), owner unknown" },
	{ 0x0b000000, 0x0bffffff, "unknown window (16 MiB), owner unknown" },
};

/*
 * The hypervisor owns PT_BASE and walks its own copy of the table: with
 * its type2 mode on, PT_BASE reads back as the hypervisor's table and
 * every mapping is pushed to it with the sync call. a1..a3 of the sync
 * call: start, end (last byte) and the table (1 = APU), each address as
 * IOVA bits 31:12 | IOVA bits 63:32; a0 = 0 is success.
 */
#define APU_HYP_SMC_TYPE2_QUERY		0xbb00ffa4
#define APU_HYP_SMC_TYPE2_SYNC		0xbb00ffa7
#define APU_HYP_TYPE2_ON		1
#define APU_HYP_TAB_APU			1
/* the hypervisor's page-table window: no table or buffer of ours in it */
#define APU_HYP_WIN_START		0xf9e00000ULL
#define APU_HYP_WIN_END			0xfe000000ULL

/* config buffer (packed, little endian), its address goes to the mailbox */
#define APU_CONFIG_MAGIC		0xc0de0101
#define APU_CONFIG_REV			1
#define APU_CONFIG_ENTRIES		6
/* time fields: the system counter runs at 13 MHz */
#define APU_CONFIG_TICKS_PER_US		13

struct mtk_apu_rv_config {
	__le32 header_magic;
	__le32 header_rev;
	__le32 entry_offset;
	__le32 config_size;
	__le32 ramdump_offset;
	__le32 ramdump_type;
	__le32 ramdump_module;
	__le64 time_offset;
	__le64 time_diff;
	__le64 time_diff_cycle;
	__le32 entry[APU_CONFIG_ENTRIES];
	/* user 0: the IPI share buffers */
	__le64 ipi_in_buf_da;
	__le64 ipi_out_buf_da;
	/* users 1 to 5, all zero here */
	u8 vpu_init_info[120];
	__le32 chip_data[4];
	__le32 logger_init_info[6];
	__le32 reviser_boundary;
	__le64 reviser_addr[32];
	__le32 mvpu_preempt_data[20];
} __packed;

static_assert(offsetof(struct mtk_apu_rv_config, entry) == 52);
static_assert(offsetof(struct mtk_apu_rv_config, ipi_in_buf_da) == 76);
static_assert(offsetof(struct mtk_apu_rv_config, vpu_init_info) == 92);
static_assert(offsetof(struct mtk_apu_rv_config, chip_data) == 212);
static_assert(offsetof(struct mtk_apu_rv_config, logger_init_info) == 228);
static_assert(offsetof(struct mtk_apu_rv_config, reviser_boundary) == 252);
static_assert(offsetof(struct mtk_apu_rv_config, mvpu_preempt_data) == 512);
static_assert(sizeof(struct mtk_apu_rv_config) == 592);

#define APU_CONFIG_SIZE		PAGE_ALIGN(sizeof(struct mtk_apu_rv_config))

/*
 * The log buffer of the RISC-V core, named in config user 3: iova, iova_h,
 * aov_iova, aov_iova_h, aov_buf_sz, lbc_sz. 1 MiB from the second
 * memory-region, mapped whole by one section at IOVA = physical address;
 * no AOV log buffer.
 */
#define APU_LOG_SIZE			SZ_1M
#define APU_LOG_LBC_SZ			0x80000
enum {
	APU_LOG_F_IOVA,
	APU_LOG_F_IOVA_H,
	APU_LOG_F_AOV_IOVA,
	APU_LOG_F_AOV_IOVA_H,
	APU_LOG_F_AOV_BUF_SZ,
	APU_LOG_F_LBC_SZ,
	APU_LOG_F_NUM
};

static_assert(APU_LOG_F_NUM * sizeof(__le32) ==
	      sizeof_field(struct mtk_apu_rv_config, logger_init_info));

/* the firmware carveout the boot loader fills with the RISC-V image */
#define APU_RV_FW_COMPATIBLE	"mediatek,apu_apusys-rv_secure"

static bool boot_cycle;
module_param(boot_cycle, bool, 0444);
MODULE_PARM_DESC(boot_cycle,
		 "Ignored: see autostart and the device attribute \"stage\"");

/* the automatic run of w then r, see the top of the file */
static bool autostart;
module_param(autostart, bool, 0644);
MODULE_PARM_DESC(autostart,
		 "Power on the APU and boot its RISC-V core once per boot, autostart_delay s after the boot has completed (default 0; 0: stages from the attribute \"stage\" only; read when the run is due)");

static unsigned int autostart_delay = 20;
module_param(autostart_delay, uint, 0444);
MODULE_PARM_DESC(autostart_delay,
		 "Seconds from the end of the boot (SYSTEM_RUNNING) to the automatic run (default 20)");

enum apu_stage {
	APU_STAGE_NONE,
	APU_STAGE_A,
	APU_STAGE_B,
	APU_STAGE_W,
	APU_STAGE_R,
	/* s and S, sleep from the AP: always refused */
	APU_STAGE_RPC_SLEEP,
};

static const char mtk_apu_pwr_stage_name[] = {
	[APU_STAGE_NONE] = '-',
	[APU_STAGE_A] = 'a',
	[APU_STAGE_B] = 'b',
	[APU_STAGE_W] = 'w',
	[APU_STAGE_R] = 'r',
	[APU_STAGE_RPC_SLEEP] = 's',
};

/* the M4U page table, chosen with the attribute "m4u" */
enum apu_m4u_mode {
	/* config and share buffer pages at IOVA = physical address */
	APU_M4U_IDENTITY,
	/* no valid entry: log the faults of the INIT wait, then stop */
	APU_M4U_EMPTY,
};

static const char * const mtk_apu_m4u_mode_name[] = {
	[APU_M4U_IDENTITY] = "identity",
	[APU_M4U_EMPTY] = "empty",
};

/* the RISC-V boot calls, in this order, all with a2 = 0 */
static const struct mtk_apu_pwr_rv_op {
	unsigned long op;
	const char *name;
} mtk_apu_pwr_rv_boot_ops[] = {
	{ APUSYS_OP_CE_MASK_INIT, "CE_MASK_INIT" },
	{ APUSYS_OP_DEVAPC_INIT_RCX, "DEVAPC_INIT_RCX" },
	{ APUSYS_OP_RV_SETUP_APUMMU, "RV_SETUP_APUMMU" },
	{ APUSYS_OP_RV_RESET_MP, "RV_RESET_MP" },
	{ APUSYS_OP_RV_SETUP_BOOT, "RV_SETUP_BOOT" },
	{ APUSYS_OP_RV_START_MP, "RV_START_MP" },
};

/*
 * The interrupt lines the RISC-V boot only counts, by interrupt-names; all optional
 * in the DT. Their handler never reads or writes a register.
 */
/* the secure bank line, whose first interrupt asks for the fault dump */
#define APU_CNT_IRQ_M4U4		7

static const char * const mtk_apu_cnt_irq_names[] = {
	"mbox1", "wdt", "ce-exp", "m4u0", "m4u1", "m4u2", "m4u3",
	[APU_CNT_IRQ_M4U4] = "m4u4",
};

#define APU_CNT_IRQS			ARRAY_SIZE(mtk_apu_cnt_irq_names)

struct mtk_apu_cnt_irq {
	struct device *dev;
	const char *name;
	/* > 0 once requested, disabled, at probe */
	int irq;
	/* the GIC SPI number, for the log */
	unsigned long spi;
	atomic_t count;
	/* time of the first interrupt, valid once count is non-zero */
	ktime_t first;
};

/* state of the RISC-V core, as far as the driver knows it */
enum apu_rv_state {
	/* not started */
	APU_RV_NONE,
	/* boot calls sent, INIT awaited */
	APU_RV_BOOTING,
	/* INIT received, deep idle requests answered */
	APU_RV_RUNNING,
	/* power-down answered, the RISC-V core closes the RPC */
	APU_RV_OFF_PENDING,
	/* deep idle reached: power-ready 0, RPC asleep */
	APU_RV_OFF,
	/* stopped on a failure; the mailbox is no longer accessed */
	APU_RV_STOPPED,
};

static const char * const mtk_apu_pwr_rv_state_name[] = {
	[APU_RV_NONE] = "not started",
	[APU_RV_BOOTING] = "booting",
	[APU_RV_RUNNING] = "running",
	[APU_RV_OFF_PENDING] = "powering off",
	[APU_RV_OFF] = "deep idle",
	[APU_RV_STOPPED] = "stopped",
};

static const char * const mtk_apu_pwr_smc_name[RCX_PWR_NUM] = {
	[RCX_PWR_AFC_EN] = "AFC_EN",
	[RCX_PWR_WAKEUP_RPC] = "WAKEUP_RPC",
	[RCX_PWR_CG_EN] = "CG_EN",
};

static const char * const mtk_apu_pwr_smc_stop[RCX_PWR_NUM] = {
	[RCX_PWR_AFC_EN] = "AFC_EN SMC",
	[RCX_PWR_WAKEUP_RPC] = "WAKEUP_RPC SMC",
	[RCX_PWR_CG_EN] = "CG_EN SMC",
};

/* the three wake polls, in this order */
static const struct mtk_apu_pwr_wake_poll {
	u32 reg;
	u32 mask;
	const char *what;
} mtk_apu_pwr_wake_polls[] = {
	{ APU_RPC_INTF_PWR_RDY, APU_RPC_PWR_RDY, "PWR_RDY bit 0 = 1" },
	{ APU_RPC_STATUS_1, APU_RPC_STATUS_1_ONOFF_STAGE, "STATUS_1 bit 13 = 1" },
	{ APU_RPC_PWR_ACK, APU_RPC_PWR_ACK_MASK, "PWR_ACK bits 1:0 != 0" },
};

#define APU_WAKE_POLLS			ARRAY_SIZE(mtk_apu_pwr_wake_polls)

/* values kept for the summary line of a stage */
enum apu_val {
	V_SPM_BEFORE,
	V_RDY_BEFORE,
	V_RDY_WAKE,
	V_SPM_AFTER,
	V_RDY_AFTER,
	V_NUM
};

/* power-on: everything up to CG_EN, logged only after CG_EN has returned */
struct mtk_apu_pwr_w_rec {
	long a0[RCX_PWR_NUM];
	bool sent[RCX_PWR_NUM];
	u32 val[APU_WAKE_POLLS];
	int ret[APU_WAKE_POLLS];
	/* t[i]: start of poll i; t[npoll]: end of the last step */
	ktime_t t[APU_WAKE_POLLS + 1];
	unsigned int npoll;
};

struct mtk_apu_pwr {
	struct device *dev;
	void __iomem *rpc;
	struct regmap *spm;
	/* one stage at a time; also guards the fields below */
	struct mutex lock;
	char cur;
	enum apu_stage last;
	bool last_ok;
	bool locked;
	/* a power-on has sent its first SMC in this boot */
	bool w_used;
	/* a wake-up SMC has been sent in this boot, by b or w */
	bool wake_sent;
	/* a power-on has succeeded in this boot: CG_EN right after a wake */
	bool w_ok;
	/* a RISC-V boot has started in this boot */
	bool r_used;
	/* why the last stage stopped or was refused, NULL when it was done */
	const char *last_stop;
	u32 val[V_NUM];
	bool have[V_NUM];

	/*
	 * The automatic run. auto_due (the boot has completed, the delay
	 * runs) belongs to the work; auto_started (w has been started by the
	 * run) is guarded by lock; auto_active (from the start of w until the
	 * summary line, wakeup source held) is guarded by rv_lock and read
	 * without it by the PM prepare callback.
	 */
	struct delayed_work auto_work;
	struct wakeup_source *auto_ws;
	bool auto_due;
	bool auto_started;
	bool auto_active;
	ktime_t auto_t0;

	/* RISC-V boot; mbox, rv_irq and the pool are optional in the DT */
	void __iomem *mbox;
	int rv_irq;
	bool rv_pool;
	struct mtk_apu_cnt_irq cnt_irq[APU_CNT_IRQS];
	struct resource rv_fw;
	bool rv_have_fw;
	/*
	 * Guards the fields below. Held by the RISC-V boot around its mailbox and
	 * SiP accesses, by the interrupt thread while it handles a message
	 * and by the deep idle timeout; never held while waiting for INIT.
	 */
	struct mutex rv_lock;
	enum apu_rv_state rv_state;
	bool rv_irq_on;
	/* the boot calls have started: a failure sends op 12 */
	bool rv_booted;
	/* the power-down answer has gone out: the APU may be off */
	bool rv_pdn_sent;
	/* op 12 has been sent */
	bool rv_stop_sent;
	/* AP-initiated messages locked by a DEEP_IDLE LOCK_IPI */
	bool rv_ipi_locked;
	/* the final counts have been logged: the window is over */
	bool rv_window_done;
	unsigned int rv_spurious;
	unsigned int rv_ns_count;
	unsigned int rv_ts_req;
	unsigned int rv_ts_ans;
	u32 rv_tx_serial;
	u32 rv_rx_serial;
	ktime_t rv_t_start;
	struct mtk_apu_rv_config *rv_cfg;
	dma_addr_t rv_cfg_da;
	u8 *rv_shm;
	dma_addr_t rv_shm_da;
	u8 rv_msg[APU_IPI_BUF_SIZE];
	struct completion rv_init_done;
	struct delayed_work rv_di_work;

	/*
	 * RISC-V boot, the M4U normal bank (optional in the DT) and its tables,
	 * never freed. m4u_mode is guarded by lock, the rest by rv_lock.
	 */
	void __iomem *m4u;
	enum apu_m4u_mode m4u_mode;
	__le32 *m4u_l1;
	dma_addr_t m4u_l1_da;
	__le32 *m4u_l2;
	dma_addr_t m4u_l2_da;
	/* the log buffer region (memory-region 1) and its mapping */
	struct resource rv_log_res;
	bool rv_have_log;
	void *rv_log;
	dma_addr_t rv_log_da;
	void *m4u_ivrp;
	dma_addr_t m4u_ivrp_da;
	u32 m4u_ttbr;
	/* the type2 query returned 1: PT_BASE reads the hypervisor's table */
	bool m4u_type2;
	/* the power-ready read 0 in the INIT wait: no more M4U accesses */
	bool m4u_off;
	bool m4u_clr_logged;
	unsigned int m4u_faults;
	unsigned int m4u_logged;
	u32 m4u_last[3];

	/*
	 * The bank 4 line, serviced by its interrupt thread; guarded by
	 * rv_lock. m4u4_on: enabled, not yet disabled by the driver.
	 */
	bool m4u4_on;
	const char *m4u4_off_why;
	unsigned int m4u4_serviced;
	unsigned int m4u4_dump_err;
	unsigned int m4u4_inv_fail;
	unsigned int m4u4_logged;
	ktime_t m4u4_win_start;
	unsigned int m4u4_win_n;
	u64 m4u4_seen[APU_M4U4_SEEN_MAX];
	unsigned int m4u4_nseen;
	struct ratelimit_state m4u4_rs;
};

static void mtk_apu_pwr_keep(struct mtk_apu_pwr *apu, int v, u32 val)
{
	if (v < 0)
		return;
	apu->val[v] = val;
	apu->have[v] = true;
}

/* read one RPC register and log it before anything else is accessed */
static u32 mtk_apu_pwr_rd(struct mtk_apu_pwr *apu, u32 reg, const char *name,
			  int v)
{
	u32 val = readl(apu->rpc + reg);

	dev_dbg(apu->dev, "stage %c: %s (0x%03x) = 0x%08x\n",
		apu->cur, name, reg, val);
	mtk_apu_pwr_keep(apu, v, val);

	return val;
}

static void mtk_apu_pwr_rd_spm(struct mtk_apu_pwr *apu, int v)
{
	u32 val;
	int ret;

	if (!apu->spm) {
		dev_dbg(apu->dev, "stage %c: SPM2APU_CON not read, no SPM regmap\n",
			apu->cur);
		return;
	}

	ret = regmap_read(apu->spm, SPM2APU_CON, &val);
	if (ret) {
		dev_warn_ratelimited(apu->dev, "stage %c: SPM2APU_CON read failed: %d\n",
				     apu->cur, ret);
		return;
	}

	dev_dbg(apu->dev, "stage %c: SPM2APU_CON = 0x%08x\n", apu->cur, val);
	mtk_apu_pwr_keep(apu, v, val);
}

/* the SiP call alone, a3..a7 = 0: no log, no other access */
static long mtk_apu_pwr_sip(unsigned long op, unsigned long a2)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_APUSYS_CONTROL, op, a2, 0, 0, 0, 0, 0, &res);

	return (long)res.a0;
}

static long mtk_apu_pwr_smc_raw(unsigned long step)
{
	return mtk_apu_pwr_sip(APUSYS_OP_PWR_RCX, step);
}

static void mtk_apu_pwr_log_smc(struct mtk_apu_pwr *apu, unsigned long step,
				long ret)
{
	dev_dbg(apu->dev, "stage %c: SMC 0x51e (%d, %lu) %s returned %ld\n",
		apu->cur, APUSYS_OP_PWR_RCX, step, mtk_apu_pwr_smc_name[step],
		ret);
}

static int mtk_apu_pwr_smc(struct mtk_apu_pwr *apu, unsigned long step)
{
	long ret = mtk_apu_pwr_smc_raw(step);

	mtk_apu_pwr_log_smc(apu, step, ret);

	return ret < 0 ? -EIO : 0;
}

/* poll an RPC register until a bit of mask is set, without logging */
static int mtk_apu_pwr_poll_raw(struct mtk_apu_pwr *apu,
				const struct mtk_apu_pwr_wake_poll *p,
				u32 *val)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout(apu->rpc + p->reg, v, v & p->mask,
				 APU_POLL_US, APU_POLL_TIMEOUT_US);
	*val = v;

	return ret;
}

static void mtk_apu_pwr_log_poll(struct mtk_apu_pwr *apu,
				 const struct mtk_apu_pwr_wake_poll *p,
				 int ret, u32 val, s64 us, const char *incl)
{
	if (ret)
		dev_warn_ratelimited(apu->dev, "stage %c: %s: timeout after %u us, 0x%03x = 0x%08x\n",
				     apu->cur, p->what, APU_POLL_TIMEOUT_US, p->reg, val);
	else
		dev_dbg(apu->dev, "stage %c: %s: ok after %lld us%s, 0x%03x = 0x%08x\n",
			apu->cur, p->what, us, incl, p->reg, val);
}

/* poll and log the last value read either way */
static int mtk_apu_pwr_poll(struct mtk_apu_pwr *apu,
			    const struct mtk_apu_pwr_wake_poll *p, int v)
{
	ktime_t start = ktime_get();
	u32 val;
	int ret;

	ret = mtk_apu_pwr_poll_raw(apu, p, &val);
	mtk_apu_pwr_log_poll(apu, p, ret, val,
			     ktime_us_delta(ktime_get(), start), "");
	mtk_apu_pwr_keep(apu, v, val);

	return ret;
}

/* after a timeout; the RPC registers are readable in any state */
static void mtk_apu_pwr_dump(struct mtk_apu_pwr *apu)
{
	mtk_apu_pwr_rd(apu, APU_RPC_INTF_PWR_RDY, "PWR_RDY", -1);
	mtk_apu_pwr_rd(apu, APU_RPC_STATUS_1, "STATUS_1", -1);
	mtk_apu_pwr_rd(apu, APU_RPC_PWR_ACK, "PWR_ACK", -1);
	mtk_apu_pwr_rd(apu, APU_RPC_STATUS, "STATUS", -1);
}

/* status check: read only */
static void mtk_apu_pwr_stage_a(struct mtk_apu_pwr *apu)
{
	mtk_apu_pwr_rd_spm(apu, V_SPM_BEFORE);
	mtk_apu_pwr_rd(apu, APU_RPC_INTF_PWR_RDY, "PWR_RDY", V_RDY_BEFORE);
}

/*
 * Wake-up: wake the RPC through the firmware; nothing beyond it touched.
 * A wake request to an RPC that is already awake may restart its power-on
 * sequence, which the polls cannot see, so the wake is only sent while
 * the power-ready read by the status check is 0.
 */
static const char *mtk_apu_pwr_stage_b(struct mtk_apu_pwr *apu)
{
	unsigned int i;

	if (apu->val[V_RDY_BEFORE] & APU_RPC_PWR_RDY) {
		dev_dbg(apu->dev, "stage %c: wake skipped: PWR_RDY bit 0 = 1, the RPC is already awake\n",
			apu->cur);
	} else {
		apu->wake_sent = true;
		for (i = RCX_PWR_AFC_EN; i <= RCX_PWR_WAKEUP_RPC; i++)
			if (mtk_apu_pwr_smc(apu, i))
				return mtk_apu_pwr_smc_stop[i];
	}

	for (i = 0; i < APU_WAKE_POLLS; i++) {
		if (mtk_apu_pwr_poll(apu, &mtk_apu_pwr_wake_polls[i],
				     i ? -1 : V_RDY_WAKE)) {
			mtk_apu_pwr_dump(apu);
			return "wake poll";
		}
	}

	return NULL;
}

/*
 * Power-on: the wake-up, then CG_EN at once, for an RPC the status check read
 * asleep (power-ready 0). From the first SMC to the return of CG_EN only
 * the SiP calls and the poll reads run: no log, no sleep after the last
 * poll, no other access. The results are logged afterwards.
 */
static void mtk_apu_pwr_w_seq(struct mtk_apu_pwr *apu,
			      struct mtk_apu_pwr_w_rec *r)
{
	unsigned int i;

	for (i = RCX_PWR_AFC_EN; i <= RCX_PWR_WAKEUP_RPC; i++) {
		r->a0[i] = mtk_apu_pwr_smc_raw(i);
		r->sent[i] = true;
		if (r->a0[i] < 0)
			goto out;
	}

	for (i = 0; i < APU_WAKE_POLLS; i++) {
		r->t[i] = ktime_get();
		r->ret[i] = mtk_apu_pwr_poll_raw(apu,
						 &mtk_apu_pwr_wake_polls[i],
						 &r->val[i]);
		r->npoll = i + 1;
		if (r->ret[i])
			goto out;
	}

	r->a0[RCX_PWR_CG_EN] = mtk_apu_pwr_smc_raw(RCX_PWR_CG_EN);
	r->sent[RCX_PWR_CG_EN] = true;
out:
	r->t[r->npoll] = ktime_get();
}

static const char *mtk_apu_pwr_stage_w(struct mtk_apu_pwr *apu)
{
	struct mtk_apu_pwr_w_rec r = { };
	const char *stop = NULL;
	bool timeout = false;
	unsigned int i;
	bool last;

	apu->w_used = true;
	apu->wake_sent = true;
	mtk_apu_pwr_w_seq(apu, &r);

	for (i = RCX_PWR_AFC_EN; i <= RCX_PWR_WAKEUP_RPC; i++) {
		if (!r.sent[i])
			break;
		mtk_apu_pwr_log_smc(apu, i, r.a0[i]);
		if (r.a0[i] < 0)
			stop = mtk_apu_pwr_smc_stop[i];
	}

	for (i = 0; i < r.npoll; i++) {
		/* the time of the last poll before CG_EN includes CG_EN */
		last = i + 1 == r.npoll && r.sent[RCX_PWR_CG_EN];
		mtk_apu_pwr_log_poll(apu, &mtk_apu_pwr_wake_polls[i], r.ret[i],
				     r.val[i], ktime_us_delta(r.t[i + 1], r.t[i]),
				     last ? " (with CG_EN)" : "");
		if (r.ret[i]) {
			stop = "wake poll";
			timeout = true;
		}
	}
	if (r.npoll)
		mtk_apu_pwr_keep(apu, V_RDY_WAKE, r.val[0]);

	if (r.sent[RCX_PWR_CG_EN]) {
		mtk_apu_pwr_log_smc(apu, RCX_PWR_CG_EN, r.a0[RCX_PWR_CG_EN]);
		if (r.a0[RCX_PWR_CG_EN] < 0)
			stop = mtk_apu_pwr_smc_stop[RCX_PWR_CG_EN];
	} else {
		dev_dbg(apu->dev, "stage %c: CG_EN not sent\n", apu->cur);
	}

	if (timeout)
		mtk_apu_pwr_dump(apu);

	mtk_apu_pwr_rd_spm(apu, V_SPM_AFTER);
	mtk_apu_pwr_rd(apu, APU_RPC_INTF_PWR_RDY, "PWR_RDY", V_RDY_AFTER);

	if (r.sent[RCX_PWR_WAKEUP_RPC])
		dev_warn_ratelimited(apu->dev, "stage %c: APU left awake; deep sleep blocked until reboot\n",
				     apu->cur);

	return stop;
}

/*
 * The APU RISC-V boot and its deep idle. Messages from the
 * interrupt thread and the deep idle timeout are logged with "rv:".
 */

static const char * const mtk_apu_rv_ipi_names[] = {
	"INIT", "NS_SERVICE", "DEEP_IDLE", "CTRL_RPMSG", "MIDDLEWARE",
	"REVISER_RPMSG", "PWR_TX", "PWR_RX", "MDLA_TX", "MDLA_RX",
	"TIMESYNC", "EDMA_TX", "MNOC_TX", "MVPU_TX", "MVPU_RX", "LOG_LEVEL",
	"APS_TX", "APS_RX", "SAPU_LOCK", "SCP_MIDDLEWARE", "SCP_NP_RECOVER",
	"UT", "APUMMU_RPMSG",
};

static_assert(ARRAY_SIZE(mtk_apu_rv_ipi_names) == APU_IPI_MAX);

static const char *mtk_apu_rv_ipi_name(u32 id)
{
	return id < APU_IPI_MAX ? mtk_apu_rv_ipi_names[id] : "invalid";
}

/*
 * The message checksum, the same rule for both directions: the sum mod
 * 2^32 of the payload's little-endian u32 words, plus the len % 4 trailing
 * bytes packed little-endian into one u32 (byte i shifted left by 8 * i)
 * and added once. The header is not included.
 */
static u32 mtk_apu_rv_csum(const u8 *data, u32 len)
{
	u32 sum = 0, tail = 0;
	u32 i, j;

	for (i = 0; i + 4 <= len; i += 4)
		sum += get_unaligned_le32(data + i);
	for (j = 0; i < len; i++, j++)
		tail |= (u32)data[i] << (8 * j);

	return sum + tail;
}

static u32 mtk_apu_rv_rd(struct mtk_apu_pwr *apu, u32 reg, const char *name)
{
	u32 val = readl(apu->rpc + reg);

	dev_dbg(apu->dev, "rv: %s (0x%03x) = 0x%08x\n", name, reg, val);

	return val;
}

static void mtk_apu_rv_rd_spm(struct mtk_apu_pwr *apu)
{
	u32 val;
	int ret;

	if (!apu->spm) {
		dev_dbg(apu->dev, "rv: SPM2APU_CON not read, no SPM regmap\n");
		return;
	}

	ret = regmap_read(apu->spm, SPM2APU_CON, &val);
	if (ret) {
		dev_warn_ratelimited(apu->dev, "rv: SPM2APU_CON read failed: %d\n", ret);
		return;
	}

	dev_dbg(apu->dev, "rv: SPM2APU_CON = 0x%08x, bit 9 APU_ACTIVE_STATE = %u\n",
		val, !!(val & SPM2APU_CON_APU_ACTIVE_STATE));
}

/* poll an RPC register for bits of mask set or clear; reads only */
static int mtk_apu_rv_poll(struct mtk_apu_pwr *apu, u32 reg, u32 mask,
			   bool set, u32 timeout_us, const char *what)
{
	ktime_t start = ktime_get();
	u32 val;
	int ret;

	ret = readl_poll_timeout(apu->rpc + reg, val, !!(val & mask) == set,
				 APU_POLL_US, timeout_us);
	if (ret)
		dev_warn_ratelimited(apu->dev, "rv: %s: timeout after %u us, 0x%03x = 0x%08x\n",
				     what, timeout_us, reg, val);
	else
		dev_dbg(apu->dev, "rv: %s: ok after %lld us, 0x%03x = 0x%08x\n",
			what, ktime_us_delta(ktime_get(), start), reg, val);

	return ret;
}

/* rv_lock held; the interrupt may be the one running this */
static void mtk_apu_rv_irq_off(struct mtk_apu_pwr *apu)
{
	if (!apu->rv_irq_on)
		return;

	disable_irq_nosync(apu->rv_irq);
	apu->rv_irq_on = false;
	dev_dbg(apu->dev, "rv: mbox0 IRQ %d disabled\n", apu->rv_irq);
}

/* the bank 4 line; rv_lock held, maybe from the line's own thread */
static void mtk_apu_m4u4_off(struct mtk_apu_pwr *apu, const char *why)
{
	struct mtk_apu_cnt_irq *c = &apu->cnt_irq[APU_CNT_IRQ_M4U4];

	if (!apu->m4u4_on)
		return;

	disable_irq_nosync(c->irq);
	apu->m4u4_on = false;
	apu->m4u4_off_why = why;
	dev_dbg(apu->dev, "rv: m4u4 interrupt (SPI %lu, IRQ %d) disabled: %s\n",
		c->spi, c->irq, why);
}

/* the first half of a stop: no further mailbox access; rv_lock held */
static void mtk_apu_rv_halt(struct mtk_apu_pwr *apu, const char *why)
{
	dev_warn_ratelimited(apu->dev, "rv: stopping: %s\n", why);
	apu->rv_state = APU_RV_STOPPED;
	cancel_delayed_work(&apu->rv_di_work);
	mtk_apu_rv_irq_off(apu);
	complete(&apu->rv_init_done);
}

/*
 * The second half: once the boot calls have started, the RISC-V core held
 * with op 12 while the APU is awake. When the power-ready value rdy, read
 * just before, is 0, the core is not powered and op 12 is not sent. The
 * APU is left as it is. rv_lock held.
 */
static void mtk_apu_rv_stop_mp(struct mtk_apu_pwr *apu, u32 rdy)
{
	long a0;

	if (!apu->rv_booted)
		return;

	if (!(rdy & APU_RPC_PWR_RDY)) {
		dev_dbg(apu->dev, "rv: op 12 not sent: PWR_RDY bit 0 = 0, the APU is off\n");
		return;
	}

	a0 = mtk_apu_pwr_sip(APUSYS_OP_RV_STOP_MP, 0);
	apu->rv_stop_sent = true;
	dev_dbg(apu->dev, "rv: SMC 0x51e (%d, 0) RV_STOP_MP returned %ld\n",
		APUSYS_OP_RV_STOP_MP, a0);
	dev_warn_ratelimited(apu->dev, "rv: APU left awake; deep sleep blocked until reboot\n");
}

static void mtk_apu_cnt_irq_summary(struct mtk_apu_pwr *apu);

/*
 * The end of the automatic run, once per boot: the summary line, and the
 * wakeup source let go. stop is NULL for the deep idle. rv_lock held.
 */
static void mtk_apu_auto_end(struct mtk_apu_pwr *apu, const char *stage,
			     const char *stop)
{
	s64 ms;

	if (!apu->auto_active)
		return;
	WRITE_ONCE(apu->auto_active, false);

	ms = ktime_ms_delta(ktime_get(), apu->auto_t0);
	if (stop)
		dev_warn_ratelimited(apu->dev, "autostart: stopped at %s: %s, %lld ms after the start of w; system sleep allowed again\n",
				     stage, stop, ms);
	else
		dev_dbg(apu->dev, "autostart: deep idle done %lld ms after the start of w; system sleep allowed again\n",
			ms);
	__pm_relax(apu->auto_ws);
}

/*
 * The end of the window of the RISC-V boot, once per boot: the final interrupt
 * counts and message counts, after a stop or once the deep idle is
 * reached, not before. The counted lines go on counting until then.
 * rv_lock held.
 */
static void mtk_apu_rv_window_end(struct mtk_apu_pwr *apu, const char *how)
{
	if (apu->rv_window_done)
		return;
	apu->rv_window_done = true;

	if (apu->rv_t_start)
		dev_dbg(apu->dev, "rv: window over (%s), %lld ms after op 11: %u NS_SERVICE announcements, %u TIMESYNC requests, %u answered; final counts follow\n",
			how, ktime_ms_delta(ktime_get(), apu->rv_t_start),
			apu->rv_ns_count, apu->rv_ts_req, apu->rv_ts_ans);
	else
		dev_dbg(apu->dev, "rv: window over (%s), op 11 not sent; final counts follow\n",
			how);
	mtk_apu_cnt_irq_summary(apu);
	mtk_apu_auto_end(apu, "r", apu->rv_state == APU_RV_OFF ? NULL : how);
}

/* a failure: both halves, the power-ready read in between; rv_lock held */
static void mtk_apu_rv_stop(struct mtk_apu_pwr *apu, const char *why)
{
	mtk_apu_rv_halt(apu, why);
	if (apu->rv_booted)
		mtk_apu_rv_stop_mp(apu, mtk_apu_rv_rd(apu, APU_RPC_INTF_PWR_RDY,
						      "PWR_RDY"));
	mtk_apu_rv_window_end(apu, why);
}

/*
 * Send one message to the RISC-V core; rv_lock held, power-ready read 1
 * just before by the caller. Ids 0 and 1 are never sent.
 */
static int mtk_apu_rv_send(struct mtk_apu_pwr *apu, u32 id, const void *data,
			   u32 len)
{
	u32 csum = mtk_apu_rv_csum(data, len);
	ktime_t start;
	u32 val;
	int ret;

	writel(APU_MBOX_INBOX_IRQ_MASK_VAL,
	       apu->mbox + APU_MBOX_INBOX_IRQ_MASK);

	start = ktime_get();
	ret = readl_poll_timeout(apu->mbox + APU_MBOX_INBOX_IRQ, val,
				 !(val & APU_MBOX_INBOX_IRQ_LAST),
				 APU_POLL_US, APU_RV_SEND_TIMEOUT_US);
	if (ret) {
		dev_warn_ratelimited(apu->dev, "rv: IPI out: id %u: inbox busy after %u us, INBOX_IRQ = 0x%08x\n",
				     id, APU_RV_SEND_TIMEOUT_US, val);
		return ret;
	}

	memcpy(apu->rv_shm + APU_SHARE_TX_OFS, data, len);
	/* the payload is in place before the header; slot 3 raises the IRQ */
	writel(id, apu->mbox + APU_MBOX_INBOX(0));
	writel(len, apu->mbox + APU_MBOX_INBOX(1));
	writel(apu->rv_tx_serial, apu->mbox + APU_MBOX_INBOX(2));
	writel(csum, apu->mbox + APU_MBOX_INBOX(3));
	dev_dbg(apu->dev, "rv: IPI out: id %u (%s) len %u serial %u csum 0x%08x, inbox free after %lld us\n",
		id, mtk_apu_rv_ipi_name(id), len, apu->rv_tx_serial, csum,
		ktime_us_delta(ktime_get(), start));
	apu->rv_tx_serial++;

	return 0;
}

static int mtk_apu_rv_dpidle_answer(struct mtk_apu_pwr *apu, u32 cmd)
{
	__le32 ans[2] = {
		cpu_to_le32(cmd),
		cpu_to_le32(APU_DPIDLE_ACK_OK),
	};
	int ret;

	ret = mtk_apu_rv_send(apu, APU_IPI_DEEP_IDLE, ans, sizeof(ans));
	if (ret) {
		mtk_apu_rv_stop(apu, "DEEP_IDLE answer not sent");
		return ret;
	}
	dev_dbg(apu->dev, "rv: DEEP_IDLE 0x%04x answered, ack %u\n",
		cmd, APU_DPIDLE_ACK_OK);

	return 0;
}

/*
 * After the power-down answer: the AP side of the APU off. The M4U is no
 * longer read after INIT and there is no runtime PM chain here, so it
 * reduces to letting go of the mailbox and waiting, with reads only, until
 * the RISC-V core has closed the RPC. rv_lock held, from the interrupt
 * thread.
 */
static void mtk_apu_rv_power_off(struct mtk_apu_pwr *apu)
{
	const char *fail = NULL;
	u32 rdy, sta;

	apu->rv_state = APU_RV_OFF_PENDING;
	apu->rv_pdn_sent = true;
	cancel_delayed_work(&apu->rv_di_work);
	mtk_apu_rv_irq_off(apu);
	mtk_apu_m4u4_off(apu, "power-down answered");
	dev_dbg(apu->dev, "rv: APU allowed off; the mailbox and the M4U are no longer accessed\n");

	if (mtk_apu_rv_poll(apu, APU_RPC_INTF_PWR_RDY, APU_RPC_PWR_RDY, false,
			    APU_OFF_RDY_TIMEOUT_US, "PWR_RDY bit 0 = 0"))
		fail = "PWR_RDY did not drop";
	else if (mtk_apu_rv_poll(apu, APU_RPC_STATUS, APU_RPC_STATUS_SLEEP, true,
				 APU_OFF_SLEEP_TIMEOUT_US, "STATUS bit 0 = 1"))
		fail = "STATUS bit 0 did not rise";

	mtk_apu_rv_rd_spm(apu);
	rdy = mtk_apu_rv_rd(apu, APU_RPC_INTF_PWR_RDY, "PWR_RDY");
	sta = mtk_apu_rv_rd(apu, APU_RPC_STATUS, "STATUS");

	if (fail) {
		mtk_apu_rv_rd(apu, APU_RPC_STATUS_1, "STATUS_1");
		mtk_apu_rv_rd(apu, APU_RPC_PWR_ACK, "PWR_ACK");
		mtk_apu_rv_stop(apu, fail);
		return;
	}

	apu->rv_ipi_locked = false;
	dev_dbg(apu->dev, "rv: IPI sending unlocked\n");
	apu->rv_state = APU_RV_OFF;
	dev_dbg(apu->dev, "rv: deep idle done: PWR_RDY 0x%08x, STATUS 0x%08x\n",
		rdy, sta);
	mtk_apu_rv_window_end(apu, "deep idle done");
}

static void mtk_apu_rv_deep_idle(struct mtk_apu_pwr *apu, const u8 *msg,
				 u32 len)
{
	u32 cmd, ack;

	if (len != APU_DPIDLE_MSG_LEN) {
		dev_warn_ratelimited(apu->dev, "rv: DEEP_IDLE with len %u, not %u: dropped\n",
				     len, APU_DPIDLE_MSG_LEN);
		return;
	}

	cmd = get_unaligned_le32(msg);
	ack = get_unaligned_le32(msg + 4);

	switch (cmd) {
	case APU_DPIDLE_LOCK_IPI:
		dev_dbg(apu->dev, "rv: DEEP_IDLE LOCK_IPI (0x%04x, ack field %u)\n",
			cmd, ack);
		/* nothing AP-initiated is ever outstanding: the lock is free */
		apu->rv_ipi_locked = true;
		dev_dbg(apu->dev, "rv: IPI sending locked\n");
		mtk_apu_rv_dpidle_answer(apu, cmd);
		break;
	case APU_DPIDLE_UNLOCK_IPI:
		dev_dbg(apu->dev, "rv: DEEP_IDLE UNLOCK_IPI (0x%04x, ack field %u)\n",
			cmd, ack);
		apu->rv_ipi_locked = false;
		dev_dbg(apu->dev, "rv: IPI sending unlocked\n");
		mtk_apu_rv_dpidle_answer(apu, cmd);
		break;
	case APU_DPIDLE_PDN_UNLOCK:
		dev_dbg(apu->dev, "rv: DEEP_IDLE PDN_UNLOCK (0x%04x, ack field %u), IPI sending %slocked\n",
			cmd, ack, apu->rv_ipi_locked ? "" : "not ");
		if (!mtk_apu_rv_dpidle_answer(apu, cmd))
			mtk_apu_rv_power_off(apu);
		break;
	default:
		dev_warn_ratelimited(apu->dev, "rv: DEEP_IDLE unknown cmd 0x%08x (ack field %u): dropped\n",
				     cmd, ack);
		break;
	}
}

/* a channel announcement: logged, no channel is made; no answer */
static void mtk_apu_rv_ns_service(struct mtk_apu_pwr *apu, const u8 *msg,
				  u32 len)
{
	int n = strnlen(msg, min_t(u32, len, APU_NS_NAME_LEN));

	apu->rv_ns_count++;
	if (len < APU_NS_MSG_LEN) {
		dev_warn_ratelimited(apu->dev, "rv: NS_SERVICE %u: \"%*pE\" (%u bytes, no address): dropped\n",
				     apu->rv_ns_count, n, msg, len);
		return;
	}

	dev_dbg(apu->dev, "rv: NS_SERVICE %u: \"%*pE\" address 0x%x (%u bytes)\n",
		apu->rv_ns_count, n, msg,
		get_unaligned_le32(msg + APU_NS_NAME_LEN), len);
}

/*
 * A time sync request: answered on the same id with the AP time, an
 * 8-byte little-endian u64 of sched_clock() in ns. rv_lock held, the
 * power-ready read 1 just before. Not answered while a DEEP_IDLE lock
 * holds AP messages back.
 */
static void mtk_apu_rv_timesync(struct mtk_apu_pwr *apu, const u8 *msg,
				u32 len)
{
	__le64 ans;
	u64 ns;

	apu->rv_ts_req++;
	if (len == sizeof(u64))
		dev_dbg(apu->dev, "rv: TIMESYNC request %u: payload 0x%016llx\n",
			apu->rv_ts_req, get_unaligned_le64(msg));
	else
		dev_dbg(apu->dev, "rv: TIMESYNC request %u: %u bytes\n",
			apu->rv_ts_req, len);

	if (apu->rv_ipi_locked) {
		dev_dbg(apu->dev, "rv: TIMESYNC not answered: IPI sending locked\n");
		return;
	}

	ns = sched_clock();
	ans = cpu_to_le64(ns);
	if (mtk_apu_rv_send(apu, APU_IPI_TIMESYNC, &ans, sizeof(ans))) {
		dev_dbg(apu->dev, "rv: TIMESYNC answer not sent\n");
		return;
	}
	apu->rv_ts_ans++;
	dev_dbg(apu->dev, "rv: TIMESYNC answered: %llu ns\n", ns);
}

static void mtk_apu_rv_init_msg(struct mtk_apu_pwr *apu, const u8 *msg,
				u32 len)
{
	int n = strnlen(msg, len);

	dev_dbg(apu->dev, "rv: INIT: firmware version \"%*pE\" (%u bytes)\n",
		n, msg, len);

	if (apu->rv_state != APU_RV_BOOTING) {
		dev_dbg(apu->dev, "rv: INIT while %s: ignored\n",
			mtk_apu_pwr_rv_state_name[apu->rv_state]);
		return;
	}

	apu->rv_state = APU_RV_RUNNING;
	dev_dbg(apu->dev, "rv: boot done %lld us after op 11\n",
		ktime_us_delta(ktime_get(), apu->rv_t_start));
	schedule_delayed_work(&apu->rv_di_work,
			      msecs_to_jiffies(APU_RV_DEEP_IDLE_TIMEOUT_MS));
	dev_dbg(apu->dev, "rv: waiting up to %u s for DEEP_IDLE PDN_UNLOCK\n",
		APU_RV_DEEP_IDLE_TIMEOUT_MS / 1000);
	complete(&apu->rv_init_done);
}

/* one message from the outbox; rv_lock held, power-ready read 1 */
static void mtk_apu_rv_recv(struct mtk_apu_pwr *apu, u32 pending)
{
	u32 hdr[APU_MBOX_SLOTS];
	u32 id, len, serial, csum, sum;
	bool take = false;
	unsigned int i;

	for (i = 0; i < APU_MBOX_SLOTS; i++)
		hdr[i] = readl(apu->mbox + APU_MBOX_OUTBOX(i));
	id = hdr[0];
	len = hdr[1];
	serial = hdr[2];
	csum = hdr[3];
	dev_dbg(apu->dev, "rv: IPI in: OUTBOX_IRQ 0x%x, id %u (%s) len %u serial %u csum 0x%08x\n",
		pending, id, mtk_apu_rv_ipi_name(id), len, serial, csum);

	if (pending != APU_MBOX_OUTBOX_IRQ_FULL) {
		dev_warn_ratelimited(apu->dev, "rv: IPI in: incomplete header, dropped\n");
	} else if (id >= APU_IPI_MAX || len > APU_IPI_BUF_SIZE) {
		dev_warn_ratelimited(apu->dev, "rv: IPI in: id or len out of range, dropped\n");
	} else {
		if (serial != apu->rv_rx_serial)
			dev_dbg(apu->dev, "rv: IPI in: serial %u, expected %u: resynchronised\n",
				serial, apu->rv_rx_serial);
		apu->rv_rx_serial = serial + 1;
		memcpy(apu->rv_msg, apu->rv_shm + APU_SHARE_RX_OFS, len);
		take = true;
	}

	/* the outbox is acknowledged for every message, taken or not */
	writel(pending, apu->mbox + APU_MBOX_OUTBOX_IRQ);
	dev_dbg(apu->dev, "rv: outbox acknowledged (0x%x written back)\n",
		pending);

	if (!take)
		return;

	sum = mtk_apu_rv_csum(apu->rv_msg, len);
	if (sum != csum) {
		dev_dbg(apu->dev, "rv: IPI in: id %u checksum 0x%08x, header says 0x%08x%s\n",
			id, sum, csum,
			id == APU_IPI_DEEP_IDLE ? ": dropped" : "");
		if (id == APU_IPI_DEEP_IDLE)
			return;
	}

	switch (id) {
	case APU_IPI_INIT:
		mtk_apu_rv_init_msg(apu, apu->rv_msg, len);
		break;
	case APU_IPI_NS_SERVICE:
		mtk_apu_rv_ns_service(apu, apu->rv_msg, len);
		break;
	case APU_IPI_TIMESYNC:
		mtk_apu_rv_timesync(apu, apu->rv_msg, len);
		break;
	case APU_IPI_DEEP_IDLE:
		if (apu->rv_state == APU_RV_RUNNING)
			mtk_apu_rv_deep_idle(apu, apu->rv_msg, len);
		else
			dev_warn_ratelimited(apu->dev, "rv: DEEP_IDLE while %s: dropped\n",
					     mtk_apu_pwr_rv_state_name[apu->rv_state]);
		break;
	default:
		dev_warn_ratelimited(apu->dev, "rv: IPI %u (%s) not handled: dropped\n",
				     id, mtk_apu_rv_ipi_name(id));
		break;
	}
}

static irqreturn_t mtk_apu_rv_irq_thread(int irq, void *data)
{
	struct mtk_apu_pwr *apu = data;
	irqreturn_t ret = IRQ_HANDLED;
	u32 rdy, pending;

	mutex_lock(&apu->rv_lock);

	if (apu->rv_state != APU_RV_BOOTING &&
	    apu->rv_state != APU_RV_RUNNING) {
		mtk_apu_rv_irq_off(apu);
		goto out;
	}

	/* never read the mailbox of a powered-off APU */
	rdy = readl(apu->rpc + APU_RPC_INTF_PWR_RDY);
	if (!(rdy & APU_RPC_PWR_RDY)) {
		dev_dbg(apu->dev, "rv: mbox0 IRQ with PWR_RDY = 0x%08x: mailbox not read\n",
			rdy);
		mtk_apu_rv_stop(apu, "mbox0 IRQ with the APU off");
		goto out;
	}

	pending = readl(apu->mbox + APU_MBOX_OUTBOX_IRQ);
	if (!pending) {
		if (!apu->rv_spurious)
			dev_dbg(apu->dev, "rv: mbox0 IRQ with OUTBOX_IRQ 0\n");
		if (++apu->rv_spurious >= APU_RV_SPURIOUS_MAX)
			mtk_apu_rv_stop(apu, "mbox0 IRQ keeps firing with OUTBOX_IRQ 0");
		ret = IRQ_NONE;
		goto out;
	}
	apu->rv_spurious = 0;

	mtk_apu_rv_recv(apu, pending);
out:
	mutex_unlock(&apu->rv_lock);

	return ret;
}

static void mtk_apu_rv_di_timeout(struct work_struct *work)
{
	struct mtk_apu_pwr *apu = container_of(to_delayed_work(work),
					       struct mtk_apu_pwr, rv_di_work);

	mutex_lock(&apu->rv_lock);
	if (apu->rv_state == APU_RV_RUNNING) {
		dev_warn_ratelimited(apu->dev, "rv: no DEEP_IDLE PDN_UNLOCK within %u s of INIT, IPI sending %slocked\n",
				     APU_RV_DEEP_IDLE_TIMEOUT_MS / 1000,
				     apu->rv_ipi_locked ? "" : "not ");
		mtk_apu_rv_stop(apu, "deep idle wait");
	}
	mutex_unlock(&apu->rv_lock);
}

/* the two buffers, from the reserved pool; never freed (see the top) */
static int mtk_apu_rv_alloc(struct mtk_apu_pwr *apu)
{
	/* a pool allocation that fails prints nothing by itself */
	apu->rv_cfg = dma_alloc_coherent(apu->dev, APU_CONFIG_SIZE,
					 &apu->rv_cfg_da, GFP_KERNEL);
	dev_dbg(apu->dev, "RISC-V boot: config buffer: %zu bytes at %pad%s\n",
		APU_CONFIG_SIZE, &apu->rv_cfg_da,
		apu->rv_cfg ? "" : ": allocation failed");

	apu->rv_shm = dma_alloc_coherent(apu->dev, APU_SHARE_SIZE,
					 &apu->rv_shm_da, GFP_KERNEL);
	dev_dbg(apu->dev, "RISC-V boot: share buffer: %zu bytes at %pad (RX +0x%x, TX +0x%x)%s\n",
		APU_SHARE_SIZE, &apu->rv_shm_da, APU_SHARE_RX_OFS,
		APU_SHARE_TX_OFS, apu->rv_shm ? "" : ": allocation failed");

	if (!apu->rv_cfg || !apu->rv_shm)
		return -ENOMEM;

	if (upper_32_bits(apu->rv_cfg_da + APU_CONFIG_SIZE - 1) ||
	    upper_32_bits(apu->rv_shm_da + APU_SHARE_SIZE - 1)) {
		dev_dbg(apu->dev, "RISC-V boot: a buffer is above 4 GiB\n");
		return -ERANGE;
	}

	memset(apu->rv_cfg, 0, APU_CONFIG_SIZE);
	memset(apu->rv_shm, 0, APU_SHARE_SIZE);

	return 0;
}

static void mtk_apu_rv_fill_config(struct mtk_apu_pwr *apu)
{
	static const u32 entry[APU_CONFIG_ENTRIES] = {
		offsetof(struct mtk_apu_rv_config, ipi_in_buf_da),
		offsetof(struct mtk_apu_rv_config, vpu_init_info),
		offsetof(struct mtk_apu_rv_config, chip_data),
		offsetof(struct mtk_apu_rv_config, logger_init_info),
		offsetof(struct mtk_apu_rv_config, reviser_boundary),
		offsetof(struct mtk_apu_rv_config, mvpu_preempt_data),
	};
	struct mtk_apu_rv_config *cfg = apu->rv_cfg;
	__le32 *log = cfg->logger_init_info;
	u64 ns, ticks, diff, diff_cycle;
	dma_addr_t in_da, out_da;
	unsigned int i;

	cfg->header_magic = cpu_to_le32(APU_CONFIG_MAGIC);
	cfg->header_rev = cpu_to_le32(APU_CONFIG_REV);
	cfg->entry_offset = cpu_to_le32(offsetof(struct mtk_apu_rv_config,
						 entry));
	cfg->config_size = cpu_to_le32(sizeof(*cfg));
	for (i = 0; i < APU_CONFIG_ENTRIES; i++)
		cfg->entry[i] = cpu_to_le32(entry[i]);

	in_da = apu->rv_shm_da + APU_SHARE_TX_OFS;
	out_da = apu->rv_shm_da + APU_SHARE_RX_OFS;
	cfg->ipi_in_buf_da = cpu_to_le64(in_da);
	cfg->ipi_out_buf_da = cpu_to_le64(out_da);

	ns = sched_clock();
	ticks = arch_timer_read_counter();
	diff = div_u64(ticks * NSEC_PER_USEC, APU_CONFIG_TICKS_PER_US) - ns;
	diff_cycle = ticks - div_u64(ns * APU_CONFIG_TICKS_PER_US,
				     NSEC_PER_USEC);
	cfg->time_offset = cpu_to_le64(ns);
	cfg->time_diff = cpu_to_le64(diff);
	cfg->time_diff_cycle = cpu_to_le64(diff_cycle);

	/* the AOV fields stay 0: no AOV log buffer */
	log[APU_LOG_F_IOVA] = cpu_to_le32(lower_32_bits(apu->rv_log_da));
	log[APU_LOG_F_IOVA_H] = cpu_to_le32(upper_32_bits(apu->rv_log_da));
	log[APU_LOG_F_LBC_SZ] = cpu_to_le32(APU_LOG_LBC_SZ);

	dev_dbg(apu->dev, "RISC-V boot: config header: magic 0x%08x rev %u entry_offset %u size %zu\n",
		APU_CONFIG_MAGIC, APU_CONFIG_REV,
		(u32)offsetof(struct mtk_apu_rv_config, entry), sizeof(*cfg));
	dev_dbg(apu->dev, "RISC-V boot: config entries: %u %u %u %u %u %u\n",
		entry[0], entry[1], entry[2], entry[3], entry[4], entry[5]);
	dev_dbg(apu->dev, "RISC-V boot: config time: offset %llu ns, diff %llu, diff_cycle %llu (counter %llu at %u Hz)\n",
		ns, diff, diff_cycle, ticks, arch_timer_get_rate());
	dev_dbg(apu->dev, "RISC-V boot: config IPI: in_buf_da %pad, out_buf_da %pad\n",
		&in_da, &out_da);
	dev_dbg(apu->dev, "RISC-V boot: config logger (+%zu): iova 0x%08x iova_h 0x%08x aov_iova 0x%08x aov_iova_h 0x%08x aov_buf_sz 0x%x lbc_sz 0x%x\n",
		offsetof(struct mtk_apu_rv_config, logger_init_info),
		le32_to_cpu(log[APU_LOG_F_IOVA]),
		le32_to_cpu(log[APU_LOG_F_IOVA_H]),
		le32_to_cpu(log[APU_LOG_F_AOV_IOVA]),
		le32_to_cpu(log[APU_LOG_F_AOV_IOVA_H]),
		le32_to_cpu(log[APU_LOG_F_AOV_BUF_SZ]),
		le32_to_cpu(log[APU_LOG_F_LBC_SZ]));
}

/*
 * Below 4 GiB, aligned, at DMA address = physical address = IOVA, and
 * outside the hypervisor's page-table window.
 */
static bool mtk_apu_m4u_da_ok(struct mtk_apu_pwr *apu, const char *what,
			      dma_addr_t da, size_t size, size_t align)
{
	phys_addr_t pa = dma_to_phys(apu->dev, da);
	u64 end = (u64)da + size;

	if (pa != da || upper_32_bits(end - 1) || !IS_ALIGNED(da, align)) {
		dev_dbg(apu->dev, "RISC-V boot: %s at %pad (PA %pa): not below 4 GiB, %zu-byte aligned and at IOVA = PA\n",
			what, &da, &pa, align);
		return false;
	}

	if (end > APU_HYP_WIN_START && da < APU_HYP_WIN_END) {
		dev_dbg(apu->dev, "RISC-V boot: %s at %pad, %zu bytes: inside the hypervisor window 0x%08llx-0x%08llx\n",
			what, &da, size, APU_HYP_WIN_START,
			APU_HYP_WIN_END - 1);
		return false;
	}

	return true;
}

/*
 * The M4U tables, from the pool of the buffers; never freed. The pool
 * allocator aligns each block to its size rounded up to a power of two
 * pages, inside a pool the DT aligns to its own size, so the level-1
 * table comes 64 KiB aligned and the level-2 table and the redirect
 * buffer page aligned. Checked anyway.
 */
static int mtk_apu_m4u_alloc(struct mtk_apu_pwr *apu)
{
	struct device *dev = apu->dev;

	apu->m4u_l1 = dma_alloc_coherent(dev, APU_M4U_L1_SIZE,
					 &apu->m4u_l1_da, GFP_KERNEL);
	dev_dbg(dev, "RISC-V boot: M4U level-1 table: %u bytes at %pad%s\n",
		APU_M4U_L1_SIZE, &apu->m4u_l1_da,
		apu->m4u_l1 ? "" : ": allocation failed");

	apu->m4u_l2 = dma_alloc_coherent(dev, APU_M4U_L2_SIZE,
					 &apu->m4u_l2_da, GFP_KERNEL);
	dev_dbg(dev, "RISC-V boot: M4U level-2 table: %u bytes at %pad%s\n",
		APU_M4U_L2_SIZE, &apu->m4u_l2_da,
		apu->m4u_l2 ? "" : ": allocation failed");

	apu->m4u_ivrp = dma_alloc_coherent(dev, APU_M4U_IVRP_SIZE,
					   &apu->m4u_ivrp_da, GFP_KERNEL);
	dev_dbg(dev, "RISC-V boot: M4U redirect buffer: %u bytes at %pad%s\n",
		APU_M4U_IVRP_SIZE, &apu->m4u_ivrp_da,
		apu->m4u_ivrp ? "" : ": allocation failed");

	if (!apu->m4u_l1 || !apu->m4u_l2 || !apu->m4u_ivrp)
		return -ENOMEM;

	if (!mtk_apu_m4u_da_ok(apu, "config buffer", apu->rv_cfg_da,
			       APU_CONFIG_SIZE, SZ_4K) ||
	    !mtk_apu_m4u_da_ok(apu, "share buffer", apu->rv_shm_da,
			       APU_SHARE_SIZE, SZ_4K) ||
	    !mtk_apu_m4u_da_ok(apu, "M4U level-1 table", apu->m4u_l1_da,
			       APU_M4U_L1_SIZE, APU_M4U_L1_SIZE) ||
	    !mtk_apu_m4u_da_ok(apu, "M4U level-2 table", apu->m4u_l2_da,
			       APU_M4U_L2_SIZE, APU_M4U_L2_SIZE) ||
	    !mtk_apu_m4u_da_ok(apu, "M4U redirect buffer", apu->m4u_ivrp_da,
			       APU_M4U_IVRP_SIZE, APU_M4U_IVRP_ALIGN))
		return -ERANGE;

	memset(apu->m4u_l1, 0, APU_M4U_L1_SIZE);
	memset(apu->m4u_l2, 0, APU_M4U_L2_SIZE);
	memset(apu->m4u_ivrp, 0, APU_M4U_IVRP_SIZE);

	return 0;
}

/*
 * The log buffer: the first 1 MiB of memory-region 1, a no-map region of
 * its own, mapped write-combined like the pool and zeroed. It must be
 * 1 MiB aligned, below 4 GiB, out of the hypervisor's window and in a
 * 1 MiB range of its own, since one section maps that range whole. Never
 * unmapped (see the top).
 */
static int mtk_apu_rv_log_alloc(struct mtk_apu_pwr *apu)
{
	struct resource *res = &apu->rv_log_res;
	struct device *dev = apu->dev;

	dev_dbg(dev, "RISC-V boot: log buffer region %pR\n", res);
	if (resource_size(res) < APU_LOG_SIZE) {
		dev_dbg(dev, "RISC-V boot: log buffer region smaller than %u bytes\n",
			APU_LOG_SIZE);
		return -ERANGE;
	}

	apu->rv_log_da = res->start;
	if (!mtk_apu_m4u_da_ok(apu, "log buffer", apu->rv_log_da, APU_LOG_SIZE,
			       APU_LOG_SIZE))
		return -ERANGE;
	if (APU_M4U_L1_INDEX(lower_32_bits(apu->rv_log_da)) ==
	    APU_M4U_L1_INDEX(lower_32_bits(apu->rv_cfg_da))) {
		dev_dbg(dev, "RISC-V boot: log buffer %pad in the 1 MiB range of the config buffer %pad\n",
			&apu->rv_log_da, &apu->rv_cfg_da);
		return -ERANGE;
	}

	apu->rv_log = devm_memremap(dev, res->start, APU_LOG_SIZE, MEMREMAP_WC);
	if (IS_ERR(apu->rv_log)) {
		dev_warn_ratelimited(dev, "RISC-V boot: log buffer not mapped: %ld\n",
				     PTR_ERR(apu->rv_log));
		apu->rv_log = NULL;
		return -ENOMEM;
	}
	memset(apu->rv_log, 0, APU_LOG_SIZE);
	dev_dbg(dev, "RISC-V boot: log buffer: %u bytes at %pad, zeroed\n",
		APU_LOG_SIZE, &apu->rv_log_da);

	return 0;
}

static u32 mtk_apu_m4u_page(dma_addr_t pa)
{
	return (lower_32_bits(pa) & APU_M4U_L2_PAGE_ADDR) | APU_M4U_L2_PAGE;
}

static void mtk_apu_m4u_map(struct mtk_apu_pwr *apu, dma_addr_t da,
			    const char *what)
{
	u32 i = APU_M4U_L2_INDEX(lower_32_bits(da));
	u32 pte = mtk_apu_m4u_page(da);

	apu->m4u_l2[i] = cpu_to_le32(pte);
	dev_dbg(apu->dev, "RISC-V boot: M4U L2[0x%02x] (+0x%03zx) = 0x%08x: IOVA %pad -> PA %pad (%s)\n",
		i, i * sizeof(*apu->m4u_l2), pte, &da, &da, what);
}

/*
 * The table contents and the two register values that point at the
 * tables. The entries are written through the write-combined mapping of
 * the pool; mtk_apu_m4u_init() completes them before PT_BASE.
 */
static int mtk_apu_m4u_fill(struct mtk_apu_pwr *apu, enum apu_m4u_mode mode)
{
	u32 cfg = lower_32_bits(apu->rv_cfg_da);
	u32 shm = lower_32_bits(apu->rv_shm_da);
	u32 i = APU_M4U_L1_INDEX(cfg);
	u32 l1e;

	apu->m4u_ttbr = (lower_32_bits(apu->m4u_l1_da) &
			 APU_M4U_PT_BASE_PA_31_7) |
			FIELD_PREP(APU_M4U_PT_BASE_PA_34_32,
				   upper_32_bits(apu->m4u_l1_da));
	dev_dbg(apu->dev, "RISC-V boot: M4U PT_BASE value 0x%08x, IVRP_PADDR value 0x%08x\n",
		apu->m4u_ttbr, lower_32_bits(apu->m4u_ivrp_da) |
		upper_32_bits(apu->m4u_ivrp_da));

	if (mode == APU_M4U_EMPTY) {
		dev_dbg(apu->dev, "RISC-V boot: m4u=empty: every level-1 entry 0, the level-2 table not linked\n");
		return 0;
	}

	if (APU_M4U_L1_INDEX(shm) != i) {
		dev_dbg(apu->dev, "RISC-V boot: config 0x%08x and share buffer 0x%08x are not in one 1 MiB range\n",
			cfg, shm);
		return -ERANGE;
	}

	l1e = (lower_32_bits(apu->m4u_l2_da) & APU_M4U_L1_TABLE_ADDR) |
	      APU_M4U_L1_TABLE;
	apu->m4u_l1[i] = cpu_to_le32(l1e);
	dev_dbg(apu->dev, "RISC-V boot: M4U L1[0x%03x] (+0x%04zx) = 0x%08x: level-2 table at %pad\n",
		i, i * sizeof(*apu->m4u_l1), l1e, &apu->m4u_l2_da);

	mtk_apu_m4u_map(apu, apu->rv_cfg_da, "config");
	mtk_apu_m4u_map(apu, apu->rv_shm_da, "share buffer");

	i = APU_M4U_L1_INDEX(lower_32_bits(apu->rv_log_da));
	l1e = (lower_32_bits(apu->rv_log_da) & APU_M4U_L1_SECTION_ADDR) |
	      APU_M4U_L1_SECTION;
	apu->m4u_l1[i] = cpu_to_le32(l1e);
	dev_dbg(apu->dev, "RISC-V boot: M4U L1[0x%03x] (+0x%04zx) = 0x%08x: 1 MiB section, IOVA %pad -> PA %pad (log buffer)\n",
		i, i * sizeof(*apu->m4u_l1), l1e, &apu->rv_log_da,
		&apu->rv_log_da);

	return 0;
}

static u32 mtk_apu_m4u_rd(struct mtk_apu_pwr *apu, u32 reg, const char *name)
{
	u32 val = readl(apu->m4u + reg);

	dev_dbg(apu->dev, "RISC-V boot: M4U %s (0x%03x) = 0x%08x\n",
		name, reg, val);

	return val;
}

static void mtk_apu_m4u_wr(struct mtk_apu_pwr *apu, u32 reg, const char *name,
			   u32 val)
{
	writel(val, apu->m4u + reg);
	dev_dbg(apu->dev, "RISC-V boot: M4U %s (0x%03x) <- 0x%08x\n",
		name, reg, val);
}

/* an address as the hypervisor and the range invalidate take it */
static u32 mtk_apu_m4u_hyp_addr(u64 iova)
{
	return (lower_32_bits(iova) & APU_M4U_L2_PAGE_ADDR) |
	       upper_32_bits(iova);
}

/* the wait for an invalidate with SYNC_INVLDT_EN set; 0 or -ETIMEDOUT */
static int mtk_apu_m4u_cpe_wait(struct mtk_apu_pwr *apu, const char *what)
{
	ktime_t start;
	u32 val;
	int ret;

	/* the invalidate request is out before CPE_DONE is polled */
	wmb();
	start = ktime_get();
	ret = readl_poll_timeout(apu->m4u + APU_M4U_CPE_DONE, val, val,
				 APU_M4U_CPE_POLL_US, APU_M4U_CPE_TIMEOUT_US);
	if (ret) {
		dev_warn_ratelimited(apu->dev, "RISC-V boot: M4U %s: CPE_DONE (0x%03x) != 0: timeout after %u us, 0x%08x\n",
				     what, APU_M4U_CPE_DONE, APU_M4U_CPE_TIMEOUT_US, val);
		return ret;
	}
	dev_dbg(apu->dev, "RISC-V boot: M4U %s: CPE_DONE (0x%03x) != 0: ok after %lld us, 0x%08x\n",
		what, APU_M4U_CPE_DONE, ktime_us_delta(ktime_get(), start),
		val);
	mtk_apu_m4u_wr(apu, APU_M4U_CPE_DONE, "CPE_DONE", 0);

	return 0;
}

/*
 * The hypervisor's type2 query, a1..a7 = 0, once per RISC-V boot before the
 * M4U set-up. Only a return of 1 means the hypervisor holds PT_BASE.
 */
static void mtk_apu_m4u_type2_query(struct mtk_apu_pwr *apu)
{
	struct arm_smccc_res res;

	arm_smccc_smc(APU_HYP_SMC_TYPE2_QUERY, 0, 0, 0, 0, 0, 0, 0, &res);
	apu->m4u_type2 = res.a0 == APU_HYP_TYPE2_ON;
	dev_dbg(apu->dev, "RISC-V boot: SMC 0x%08x (hyp-mmu type2 query) returned 0x%lx: type2 %s\n",
		APU_HYP_SMC_TYPE2_QUERY, res.a0,
		apu->m4u_type2 ? "on" : "off");
}

/*
 * Push one IOVA range, lo to hi (its last byte), to the hypervisor, then
 * invalidate that range in the normal bank. Only with type2 on.
 */
static const char *mtk_apu_m4u_sync_range(struct mtk_apu_pwr *apu, u64 lo,
					  u64 hi, const char *what)
{
	u32 start = mtk_apu_m4u_hyp_addr(lo);
	u32 end = mtk_apu_m4u_hyp_addr(hi);
	struct arm_smccc_res res;

	if (!apu->m4u_type2) {
		dev_dbg(apu->dev, "RISC-V boot: type2 off: no SMC 0x%08x, IOVA 0x%09llx-0x%09llx (%s) not pushed\n",
			APU_HYP_SMC_TYPE2_SYNC, lo, hi, what);
		return NULL;
	}

	arm_smccc_smc(APU_HYP_SMC_TYPE2_SYNC, start, end, APU_HYP_TAB_APU,
		      0, 0, 0, 0, &res);
	dev_dbg(apu->dev, "RISC-V boot: SMC 0x%08x (hyp-mmu type2 sync) a1 0x%08x a2 0x%08x a3 %u (IOVA 0x%09llx-0x%09llx, %s) returned 0x%lx\n",
		APU_HYP_SMC_TYPE2_SYNC, start, end, APU_HYP_TAB_APU, lo, hi,
		what, res.a0);
	if (res.a0)
		return "M4U hypervisor sync";

	mtk_apu_m4u_wr(apu, APU_M4U_INV_SEL_GEN2, "INV_SEL_GEN2",
		       APU_M4U_INV_SEL_EN0_EN1);
	mtk_apu_m4u_wr(apu, APU_M4U_INVLD_START, "INVLD_START", start);
	mtk_apu_m4u_wr(apu, APU_M4U_INVLD_END, "INVLD_END", end);
	mtk_apu_m4u_wr(apu, APU_M4U_INVALIDATE, "INVALIDATE",
		       APU_M4U_INVALIDATE_RANGE);
	if (mtk_apu_m4u_cpe_wait(apu, "range invalidate"))
		return "M4U range invalidate";

	return NULL;
}

/*
 * m4u=identity: push the two mapped ranges, the config and share buffer
 * pages and the log buffer section, each with its own sync call and range
 * invalidate: they are far apart, and one range over both would make the
 * hypervisor read all the table between them. After the entries are
 * written and before op 11.
 */
static const char *mtk_apu_m4u_sync(struct mtk_apu_pwr *apu)
{
	u64 lo = min_t(u64, apu->rv_cfg_da, apu->rv_shm_da);
	u64 hi = max_t(u64, apu->rv_cfg_da, apu->rv_shm_da) + SZ_4K - 1;
	const char *stop;

	stop = mtk_apu_m4u_sync_range(apu, lo, hi, "config and share buffer");
	if (stop)
		return stop;

	return mtk_apu_m4u_sync_range(apu, apu->rv_log_da,
				      (u64)apu->rv_log_da + APU_LOG_SIZE - 1,
				      "log buffer");
}

/*
 * The secure bank (bank 4) init, done by the firmware: SiP 0x514
 * SECURE_BANK_INIT for the APU M4U, with the APU awake. A firmware call
 * only; banks 1 to 4 are never read or written here. Returns NULL, or what
 * failed when a0 is not 0.
 */
static const char *mtk_apu_m4u_sec_init(struct mtk_apu_pwr *apu)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_IOMMU_SECURE_CONTROL, APU_M4U_SEC_INIT_ARG,
		      0, 0, 0, 0, 0, 0, &res);
	dev_dbg(apu->dev, "RISC-V boot: SMC 0x%08x (M4U secure control) a1 0x%08x (APU, id %u, bank %u, SECURE_BANK_INIT) returned %ld (0x%lx)\n",
		(u32)MTK_SIP_IOMMU_SECURE_CONTROL, APU_M4U_SEC_INIT_ARG,
		APU_M4U_SEC_ID, APU_M4U_SEC_BANK, (long)res.a0, res.a0);

	return res.a0 ? "M4U secure bank init" : NULL;
}

/*
 * The normal-bank set-up, after CG_EN and the type2 query, with rv_lock
 * held and the power-ready read 1 just before. A control register with
 * bit 3 (SYNC_INVLDT_EN) already set means the set-up has been done: the
 * registers are not written again and the secure bank init is not asked
 * again. Otherwise the secure bank init follows the redirect address and
 * comes before the page table base; a failure stops the set-up there,
 * with the page table base not written. The mappings are pushed to the
 * hypervisor either way (m4u=identity), then the whole TLB is
 * invalidated and the registers are read back: PT_BASE must read the
 * hypervisor's table with type2 on, else this driver's value. Returns
 * NULL, or what failed.
 */
static const char *mtk_apu_m4u_init(struct mtk_apu_pwr *apu,
				    enum apu_m4u_mode mode)
{
	u32 ivrp = lower_32_bits(apu->m4u_ivrp_da) |
		   upper_32_bits(apu->m4u_ivrp_da);
	struct {
		u32 reg;
		const char *name;
		u32 exp;
	} rb[] = {
		{ APU_M4U_PT_BASE, "PT_BASE", apu->m4u_ttbr },
		{ APU_M4U_CTRL, "CTRL", 0 },
		{ APU_M4U_INT_CONTROL0, "INT_CONTROL0",
		  APU_M4U_INT_CONTROL0_VAL },
		{ APU_M4U_INT_MAIN_CONTROL, "INT_MAIN_CONTROL",
		  APU_M4U_INT_MAIN_CONTROL_VAL },
		{ APU_M4U_IVRP_PADDR, "IVRP_PADDR", ivrp },
	};
	const char *stop;
	bool bad = false;
	unsigned int i;
	u32 ctrl, val;

	ctrl = mtk_apu_m4u_rd(apu, APU_M4U_CTRL, "CTRL");
	if (ctrl & APU_M4U_CTRL_SYNC_INVLDT_EN) {
		dev_dbg(apu->dev, "RISC-V boot: M4U CTRL bit 3 set: already set up, registers not written, no secure bank init\n");
	} else {
		ctrl |= APU_M4U_CTRL_MON_EN | APU_M4U_CTRL_SYNC_INVLDT_EN;
		mtk_apu_m4u_wr(apu, APU_M4U_CTRL, "CTRL", ctrl);
		mtk_apu_m4u_wr(apu, APU_M4U_DCM_DIS, "DCM_DIS", 0);
		mtk_apu_m4u_wr(apu, APU_M4U_INT_CONTROL0, "INT_CONTROL0",
			       APU_M4U_INT_CONTROL0_VAL);
		mtk_apu_m4u_wr(apu, APU_M4U_INT_MAIN_CONTROL,
			       "INT_MAIN_CONTROL",
			       APU_M4U_INT_MAIN_CONTROL_VAL);
		mtk_apu_m4u_wr(apu, APU_M4U_IVRP_PADDR, "IVRP_PADDR", ivrp);
		stop = mtk_apu_m4u_sec_init(apu);
		if (stop)
			return stop;
		/*
		 * The pool is no-map and mapped write-combined: no cache
		 * holds a line of the tables, so there is nothing to clean,
		 * only buffered writes to complete before the M4U may walk.
		 */
		wmb();
		mtk_apu_m4u_wr(apu, APU_M4U_PT_BASE, "PT_BASE", apu->m4u_ttbr);
	}
	rb[1].exp = ctrl;

	if (mode == APU_M4U_EMPTY) {
		dev_dbg(apu->dev, "RISC-V boot: m4u=empty: no SMC 0x%08x, no range invalidate\n",
			APU_HYP_SMC_TYPE2_SYNC);
	} else {
		/* the entries are out before the hypervisor reads them */
		wmb();
		stop = mtk_apu_m4u_sync(apu);
		if (stop)
			return stop;
	}

	mtk_apu_m4u_wr(apu, APU_M4U_INV_SEL_GEN2, "INV_SEL_GEN2",
		       APU_M4U_INV_SEL_EN0_EN1);
	mtk_apu_m4u_wr(apu, APU_M4U_INVALIDATE, "INVALIDATE",
		       APU_M4U_INVALIDATE_ALL);
	if (mtk_apu_m4u_cpe_wait(apu, "TLB invalidate all"))
		return "M4U TLB invalidate";

	if (apu->m4u_type2) {
		rb[0].exp = APU_M4U_PT_BASE_HYP;
		dev_dbg(apu->dev, "RISC-V boot: M4U PT_BASE readback rule: type2 on, the hypervisor's table 0x%08x (written 0x%08x)\n",
			APU_M4U_PT_BASE_HYP, apu->m4u_ttbr);
	} else {
		dev_dbg(apu->dev, "RISC-V boot: M4U PT_BASE readback rule: type2 off, the value written 0x%08x\n",
			apu->m4u_ttbr);
	}

	for (i = 0; i < ARRAY_SIZE(rb); i++) {
		val = readl(apu->m4u + rb[i].reg);
		dev_dbg(apu->dev, "RISC-V boot: M4U readback %s (0x%03x) = 0x%08x, expected 0x%08x%s\n",
			rb[i].name, rb[i].reg, val, rb[i].exp,
			val == rb[i].exp ? "" : ": unexpected");
		if (val != rb[i].exp)
			bad = true;
	}
	mtk_apu_m4u_rd(apu, APU_M4U_FAULT_ST1, "FAULT_ST1");
	mtk_apu_m4u_rd(apu, APU_M4U_MMU0_FAULT_VA, "FAULT_VA");
	mtk_apu_m4u_rd(apu, APU_M4U_MMU0_INT_ID, "INT_ID");

	return bad ? "M4U readback" : NULL;
}

static void mtk_apu_m4u_log_fault(struct mtk_apu_pwr *apu, u32 st, u32 va,
				  u32 pa, u32 id)
{
	u64 iova = (va & APU_M4U_FAULT_VA_31_12) |
		   ((u64)FIELD_GET(APU_M4U_FAULT_VA_34_32, va) << 32);
	const char *what = "outside the mapped buffers";

	if (iova >> 12 == (u64)apu->rv_cfg_da >> 12)
		what = "config";
	else if (iova >> 12 == (u64)apu->rv_shm_da >> 12)
		what = "share buffer";
	else if (apu->rv_log && iova >> 20 == (u64)apu->rv_log_da >> 20)
		what = "log buffer";

	dev_warn_ratelimited(apu->dev, "RISC-V boot: M4U fault %u, %lld us after op 11: FAULT_ST1 (0x%03x) = 0x%08x, FAULT_VA (0x%03x) = 0x%08x, INVLD_PA (0x%03x) = 0x%08x, INT_ID (0x%03x) = 0x%08x\n",
			     apu->m4u_logged, ktime_us_delta(ktime_get(), apu->rv_t_start),
			     APU_M4U_FAULT_ST1, st, APU_M4U_MMU0_FAULT_VA, va,
			     APU_M4U_MMU0_INVLD_PA, pa, APU_M4U_MMU0_INT_ID, id);
	dev_dbg(apu->dev, "RISC-V boot: M4U fault %u: MMU0 translation fault %s, IOVA 0x%09llx (%s), %s, layer %u, PA bits 34:32 = %lu, port %lu\n",
		apu->m4u_logged,
		st & APU_M4U_FAULT_ST1_MMU0_TF ? "yes" : "no", iova, what,
		va & APU_M4U_FAULT_VA_WRITE ? "write" : "read",
		va & APU_M4U_FAULT_VA_LAYER ? 1 : 0,
		FIELD_GET(APU_M4U_INVLD_PA_34_32, pa),
		FIELD_GET(APU_M4U_INT_ID_PORT, id));
}

/*
 * One look at the fault registers in the INIT wait; rv_lock held. Only
 * while the core is booting or running: until the power-down answer,
 * which is sent under rv_lock, the APU stays on. A fault is logged when
 * it differs from the last one logged, and cleared either way.
 */
static void mtk_apu_m4u_check(struct mtk_apu_pwr *apu)
{
	u32 rdy, st, va, pa, id, ctl, clr;

	if (apu->m4u_off || (apu->rv_state != APU_RV_BOOTING &&
			     apu->rv_state != APU_RV_RUNNING))
		return;

	rdy = readl(apu->rpc + APU_RPC_INTF_PWR_RDY);
	if (!(rdy & APU_RPC_PWR_RDY)) {
		apu->m4u_off = true;
		dev_dbg(apu->dev, "RISC-V boot: PWR_RDY = 0x%08x in the INIT wait: the M4U is no longer read\n",
			rdy);
		return;
	}

	st = readl(apu->m4u + APU_M4U_FAULT_ST1);
	if (!st)
		return;
	va = readl(apu->m4u + APU_M4U_MMU0_FAULT_VA);
	pa = readl(apu->m4u + APU_M4U_MMU0_INVLD_PA);
	id = readl(apu->m4u + APU_M4U_MMU0_INT_ID);
	apu->m4u_faults++;

	if (apu->m4u_logged < APU_M4U_FAULT_LOG_MAX &&
	    (!apu->m4u_logged || st != apu->m4u_last[0] ||
	     va != apu->m4u_last[1] || id != apu->m4u_last[2])) {
		apu->m4u_logged++;
		apu->m4u_last[0] = st;
		apu->m4u_last[1] = va;
		apu->m4u_last[2] = id;
		mtk_apu_m4u_log_fault(apu, st, va, pa, id);
	}

	ctl = readl(apu->m4u + APU_M4U_INT_CONTROL0);
	clr = ctl | APU_M4U_INT_CLR;
	writel(clr, apu->m4u + APU_M4U_INT_CONTROL0);
	if (!apu->m4u_clr_logged) {
		apu->m4u_clr_logged = true;
		dev_dbg(apu->dev, "RISC-V boot: M4U fault cleared: INT_CONTROL0 (0x%03x) 0x%08x <- 0x%08x, reads 0x%08x\n",
			APU_M4U_INT_CONTROL0, ctl, clr,
			readl(apu->m4u + APU_M4U_INT_CONTROL0));
	}
}

/* where a bank 4 fault IOVA lies: our buffers, then the windows */
static const char *mtk_apu_m4u_tf_where(struct mtk_apu_pwr *apu, u64 iova)
{
	unsigned int i;

	if (iova >> 12 == (u64)apu->rv_cfg_da >> 12)
		return "our config buffer: the data path is secure";
	if (iova >> 12 == (u64)apu->rv_shm_da >> 12)
		return "our share buffer: the data path is secure";
	if (apu->rv_log && iova >> 20 == (u64)apu->rv_log_da >> 20)
		return "our log buffer: normal buffers go through the secure bank";

	for (i = 0; i < ARRAY_SIZE(mtk_apu_m4u_wins); i++)
		if (iova >= mtk_apu_m4u_wins[i].start &&
		    iova <= mtk_apu_m4u_wins[i].end)
			return mtk_apu_m4u_wins[i].what;

	return "outside every known window";
}

static const char *mtk_apu_m4u_tf_fault_name(unsigned long fault)
{
	return fault == APU_M4U_TF_FAULT_UP_OR_LOGGER ?
	       "the RISC-V core or its logger" : "unknown";
}

/*
 * A full TLB invalidate of the normal bank without a log line per access;
 * 0 or -ETIMEDOUT. rv_lock held, the power-ready read 1 just before.
 */
static int mtk_apu_m4u_inv_all(struct mtk_apu_pwr *apu)
{
	u32 val;
	int ret;

	writel(APU_M4U_INV_SEL_EN0_EN1, apu->m4u + APU_M4U_INV_SEL_GEN2);
	writel(APU_M4U_INVALIDATE_ALL, apu->m4u + APU_M4U_INVALIDATE);
	/* the invalidate request is out before CPE_DONE is polled */
	wmb();
	ret = readl_poll_timeout(apu->m4u + APU_M4U_CPE_DONE, val, val,
				 APU_M4U_CPE_POLL_US, APU_M4U_CPE_TIMEOUT_US);
	if (!ret)
		writel(0, apu->m4u + APU_M4U_CPE_DONE);

	return ret;
}

/*
 * The decoded result of one TF_DUMP: rate-limited, but a new IOVA among
 * the first APU_M4U4_SEEN_MAX distinct ones is always logged.
 */
static void mtk_apu_m4u4_log(struct mtk_apu_pwr *apu, ktime_t t,
			     const struct arm_smccc_res *res, u32 rdy, int inv)
{
	u32 va = lower_32_bits(res->a1);
	u32 pa = lower_32_bits(res->a2);
	u32 id = lower_32_bits(res->a3);
	unsigned long fault = FIELD_GET(APU_M4U_TF_INT_ID_FAULT, id);
	bool new = true;
	unsigned int i;
	u64 iova, phys;

	iova = (va & APU_M4U_FAULT_VA_31_12) |
	       ((u64)FIELD_GET(APU_M4U_FAULT_VA_34_32, va) << 32);
	phys = pa | ((u64)FIELD_GET(APU_M4U_TF_VA_PA_34_32, va) << 32);

	for (i = 0; i < apu->m4u4_nseen; i++)
		if (apu->m4u4_seen[i] == iova)
			new = false;
	if (new && apu->m4u4_nseen < APU_M4U4_SEEN_MAX)
		apu->m4u4_seen[apu->m4u4_nseen++] = iova;
	else
		new = false;

	if (!new && !__ratelimit(&apu->m4u4_rs))
		return;
	apu->m4u4_logged++;

	dev_warn_ratelimited(apu->dev, "rv: m4u4 fault %u, %lld us after op 11%s, PWR_RDY 0x%08x: SMC 0x%08x a1 0x%08x (TF_DUMP): a0 %ld (0x%lx) a1 0x%lx a2 0x%lx a3 0x%lx; TLB invalidate all %s\n",
			     apu->m4u4_serviced, ktime_us_delta(t, apu->rv_t_start),
			     apu->rv_stop_sent ? " (op 12 sent)" : "", rdy,
			     (u32)MTK_SIP_IOMMU_SECURE_CONTROL, APU_M4U_SEC_TF_DUMP_ARG,
			     (long)res->a0, res->a0, res->a1, res->a2, res->a3,
			     inv ? "timed out" : "done");
	dev_dbg(apu->dev, "rv: m4u4 fault %u%s: IOVA 0x%09llx%s, PA 0x%09llx, %s, layer %u, INT_ID 0x%08x: fault id %lu (%s); %s\n",
		apu->m4u4_serviced,
		res->a0 ? " (a0 not 0: the values may mean nothing)" : "",
		iova, new ? " (new)" : "", phys,
		va & APU_M4U_FAULT_VA_WRITE ? "write" : "read",
		va & APU_M4U_FAULT_VA_LAYER ? 1 : 0, id, fault,
		mtk_apu_m4u_tf_fault_name(fault),
		mtk_apu_m4u_tf_where(apu, iova));
}

/*
 * One bank 4 interrupt, rv_lock held (see the top): the storm guard, then,
 * once the boot calls have started, before any power-down answer and with
 * the power-ready read 1, TF_DUMP, which reads and clears the fault, and a
 * full TLB invalidate of the normal bank, then the log. In any other case
 * the line is disabled and nothing is sent.
 */
static void mtk_apu_m4u4_service(struct mtk_apu_pwr *apu, ktime_t now)
{
	struct arm_smccc_res res;
	u32 rdy;
	int inv;

	if (!apu->m4u4_on)
		return;

	if (!apu->m4u4_win_n ||
	    ktime_ms_delta(now, apu->m4u4_win_start) >= APU_M4U4_STORM_MS) {
		apu->m4u4_win_start = now;
		apu->m4u4_win_n = 0;
	}
	if (++apu->m4u4_win_n > APU_M4U4_STORM_MAX) {
		dev_dbg(apu->dev, "rv: m4u4: more than %u interrupts within %u ms, %u serviced in all\n",
			APU_M4U4_STORM_MAX, APU_M4U4_STORM_MS,
			apu->m4u4_serviced);
		mtk_apu_m4u4_off(apu, "storm guard");
		return;
	}

	if (!apu->rv_booted) {
		mtk_apu_m4u4_off(apu, "interrupt before the boot calls, not serviced");
		return;
	}
	if (apu->rv_pdn_sent) {
		mtk_apu_m4u4_off(apu, "the power-down answer has gone out, not serviced");
		return;
	}
	if (apu->m4u_off) {
		mtk_apu_m4u4_off(apu, "PWR_RDY read 0 before, not serviced");
		return;
	}
	rdy = readl(apu->rpc + APU_RPC_INTF_PWR_RDY);
	if (!(rdy & APU_RPC_PWR_RDY)) {
		apu->m4u_off = true;
		dev_dbg(apu->dev, "rv: m4u4 interrupt with PWR_RDY = 0x%08x\n",
			rdy);
		mtk_apu_m4u4_off(apu, "the APU is off, not serviced");
		return;
	}

	arm_smccc_smc(MTK_SIP_IOMMU_SECURE_CONTROL, APU_M4U_SEC_TF_DUMP_ARG,
		      0, 0, 0, 0, 0, 0, &res);
	inv = mtk_apu_m4u_inv_all(apu);

	apu->m4u4_serviced++;
	if (res.a0)
		apu->m4u4_dump_err++;
	if (inv)
		apu->m4u4_inv_fail++;
	mtk_apu_m4u4_log(apu, now, &res, rdy, inv);
}

/*
 * The bank 4 line, threaded: the service takes rv_lock, a mutex, to be
 * ordered against the boot calls and the power-down answer, and its TLB
 * invalidate sleeps while it polls. The line is level-triggered and stays
 * masked until this returns; the TF_DUMP clears the fault behind it.
 */
static irqreturn_t mtk_apu_m4u4_irq_thread(int irq, void *data)
{
	struct mtk_apu_pwr *apu = data;
	struct mtk_apu_cnt_irq *c = &apu->cnt_irq[APU_CNT_IRQ_M4U4];
	ktime_t now = ktime_get();

	if (!atomic_read(&c->count)) {
		WRITE_ONCE(c->first, now);
		dev_dbg(c->dev, "rv: m4u4 interrupt (SPI %lu, IRQ %d) fired; serviced on every interrupt\n",
			c->spi, irq);
	}
	/* first is out before the count that makes it valid */
	smp_mb__before_atomic();
	atomic_inc(&c->count);

	mutex_lock(&apu->rv_lock);
	mtk_apu_m4u4_service(apu, now);
	mutex_unlock(&apu->rv_lock);

	return IRQ_HANDLED;
}

/* the bank 4 line at the end of a wait or window; rv_lock held */
static void mtk_apu_m4u4_summary(struct mtk_apu_pwr *apu)
{
	struct mtk_apu_cnt_irq *c = &apu->cnt_irq[APU_CNT_IRQ_M4U4];
	unsigned int i, n;

	n = atomic_read(&c->count);
	/* pairs with the thread: first is read after the count */
	smp_rmb();
	if (!n) {
		dev_dbg(apu->dev, "RISC-V boot: m4u4 interrupt (SPI %lu): count 0, line %s\n",
			c->spi, apu->m4u4_on ? "enabled" : "disabled");
		return;
	}

	dev_dbg(apu->dev, "RISC-V boot: m4u4 interrupt (SPI %lu): count %u, first at %lld us from op 11, %u serviced (TF_DUMP a0 not 0: %u, invalidate timeouts: %u), %u logged, %u distinct IOVAs, line %s%s\n",
		c->spi, n, ktime_us_delta(READ_ONCE(c->first), apu->rv_t_start),
		apu->m4u4_serviced, apu->m4u4_dump_err, apu->m4u4_inv_fail,
		apu->m4u4_logged, apu->m4u4_nseen,
		apu->m4u4_on ? "enabled" : "disabled: ",
		apu->m4u4_on ? "" : apu->m4u4_off_why);
	for (i = 0; i < apu->m4u4_nseen; i++)
		dev_dbg(apu->dev, "RISC-V boot: m4u4 IOVA %u: 0x%09llx, %s\n",
			i, apu->m4u4_seen[i],
			mtk_apu_m4u_tf_where(apu, apu->m4u4_seen[i]));
}

/*
 * The INIT wait: up to 10 s after op 11, ended early by INIT or by a stop
 * from the interrupt thread, with the fault registers read every 10 ms.
 * The bank 4 line is serviced by its own thread meanwhile. Called and
 * returns without rv_lock.
 */
static void mtk_apu_m4u_watch(struct mtk_apu_pwr *apu)
{
	ktime_t end = ktime_add_ms(apu->rv_t_start, APU_RV_INIT_TIMEOUT_MS);
	unsigned long left;

	do {
		left = wait_for_completion_timeout(&apu->rv_init_done,
						   msecs_to_jiffies(APU_M4U_FAULT_POLL_MS));
		mutex_lock(&apu->rv_lock);
		mtk_apu_m4u_check(apu);
		mutex_unlock(&apu->rv_lock);
	} while (!left && ktime_before(ktime_get(), end));
}

/* after the INIT wait, rv_lock held */
static void mtk_apu_m4u_summary(struct mtk_apu_pwr *apu)
{
	u32 rdy;

	dev_dbg(apu->dev, "RISC-V boot: M4U: %u fault reads in %lld us after op 11, %u logged\n",
		apu->m4u_faults, ktime_us_delta(ktime_get(), apu->rv_t_start),
		apu->m4u_logged);

	if (apu->m4u_off || (apu->rv_state != APU_RV_BOOTING &&
			     apu->rv_state != APU_RV_RUNNING))
		return;

	rdy = mtk_apu_pwr_rd(apu, APU_RPC_INTF_PWR_RDY, "PWR_RDY", -1);
	if (!(rdy & APU_RPC_PWR_RDY))
		return;
	mtk_apu_m4u_rd(apu, APU_M4U_FAULT_ST1, "FAULT_ST1");
	mtk_apu_m4u_rd(apu, APU_M4U_MMU0_FAULT_VA, "FAULT_VA");
	mtk_apu_m4u_rd(apu, APU_M4U_MMU0_INT_ID, "INT_ID");
}

/*
 * A counted line: count, log the first time, disable the line. No register
 * is read or written, so the line stays asserted for all this handler
 * cares; disabling it is what stops it.
 */
static irqreturn_t mtk_apu_cnt_irq_handler(int irq, void *data)
{
	struct mtk_apu_cnt_irq *c = data;

	disable_irq_nosync(irq);
	if (!atomic_read(&c->count)) {
		WRITE_ONCE(c->first, ktime_get());
		dev_dbg(c->dev, "rv: %s interrupt (SPI %lu, IRQ %d) fired; line disabled, nothing read\n",
			c->name, c->spi, irq);
	}
	/* first is out before the count that makes it valid */
	smp_mb__before_atomic();
	atomic_inc(&c->count);

	return IRQ_HANDLED;
}

/* when the RISC-V boot starts, rv_lock held; touches the interrupt controller only */
static void mtk_apu_cnt_irq_enable(struct mtk_apu_pwr *apu)
{
	struct mtk_apu_cnt_irq *c;
	unsigned int i;

	for (i = 0; i < APU_CNT_IRQS; i++) {
		c = &apu->cnt_irq[i];
		if (c->irq <= 0)
			continue;
		if (i == APU_CNT_IRQ_M4U4)
			apu->m4u4_on = true;
		enable_irq(c->irq);
		dev_dbg(apu->dev, "RISC-V boot: %s interrupt (SPI %lu, IRQ %d) enabled, %s\n",
			c->name, c->spi, c->irq,
			i == APU_CNT_IRQ_M4U4 ? "serviced on every interrupt" :
			"counted only");
	}
}

/* at the end of the window, rv_lock held; no APU access */
static void mtk_apu_cnt_irq_summary(struct mtk_apu_pwr *apu)
{
	struct mtk_apu_cnt_irq *c;
	unsigned int i, n;

	for (i = 0; i < APU_CNT_IRQS; i++) {
		c = &apu->cnt_irq[i];
		if (c->irq <= 0) {
			dev_dbg(apu->dev, "RISC-V boot: %s interrupt: not counted, not in the device tree\n",
				c->name);
			continue;
		}
		if (i == APU_CNT_IRQ_M4U4) {
			mtk_apu_m4u4_summary(apu);
			continue;
		}
		n = atomic_read(&c->count);
		/* pairs with the handler: first is read after the count */
		smp_rmb();
		if (n)
			dev_dbg(apu->dev, "RISC-V boot: %s interrupt (SPI %lu): count %u, first at %lld us from op 11, line disabled\n",
				c->name, c->spi, n,
				ktime_us_delta(READ_ONCE(c->first),
						apu->rv_t_start));
		else
			dev_dbg(apu->dev, "RISC-V boot: %s interrupt (SPI %lu): count 0\n",
				c->name, c->spi);
	}
}

/*
 * The spare registers the RISC-V power firmware reads: no OPP limit, and a
 * zero driver config. After CG_EN, rv_lock held, the power-ready read 1
 * just before. Each is read back once after its write.
 */
static void mtk_apu_rv_mbox_spare(struct mtk_apu_pwr *apu)
{
	static const struct {
		u32 reg;
		const char *name;
		u32 val;
	} spare[] = {
		{ APU_MBOX_D_ACX_LIMIT_OPP, "D_ACX_LIMIT_OPP",
		  APU_MBOX_LIMIT_OPP_NONE },
		{ APU_MBOX_ACX0_LIMIT_OPP, "ACX0_LIMIT_OPP",
		  APU_MBOX_LIMIT_OPP_NONE },
		{ APU_MBOX_DRV_CFG_SYNC, "DRV_CFG_SYNC", 0 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(spare); i++) {
		writel(spare[i].val, apu->mbox + spare[i].reg);
		dev_dbg(apu->dev, "RISC-V boot: MBOX %s (0x%03x) <- 0x%08x, reads 0x%08x\n",
			spare[i].name, spare[i].reg, spare[i].val,
			readl(apu->mbox + spare[i].reg));
	}
}

/*
 * The RISC-V boot, after the status check read the power-ready at 1, following
 * a successful power-on. rv_lock is held over the mailbox set-up and the
 * boot calls, and released while INIT is awaited.
 */
static const char *mtk_apu_pwr_stage_r(struct mtk_apu_pwr *apu)
{
	enum apu_m4u_mode mode = apu->m4u_mode;
	const struct mtk_apu_pwr_rv_op *op;
	const char *why = NULL;
	const char *stop = NULL;
	unsigned int i;
	long a0;
	u32 val;

	apu->r_used = true;
	/* the RISC-V core and the M4U may keep the addresses: never unload */
	__module_get(THIS_MODULE);

	dev_dbg(apu->dev, "RISC-V boot: firmware carveout %pR\n", &apu->rv_fw);
	dev_dbg(apu->dev, "RISC-V boot: m4u=%s\n", mtk_apu_m4u_mode_name[mode]);

	if (mtk_apu_rv_alloc(apu) || mtk_apu_m4u_alloc(apu) ||
	    mtk_apu_rv_log_alloc(apu))
		return "buffer allocation";
	mtk_apu_rv_fill_config(apu);
	if (mtk_apu_m4u_fill(apu, mode))
		return "M4U table";

	mutex_lock(&apu->rv_lock);

	mtk_apu_m4u_type2_query(apu);

	val = mtk_apu_pwr_rd(apu, APU_RPC_INTF_PWR_RDY, "PWR_RDY", -1);
	if (!(val & APU_RPC_PWR_RDY)) {
		stop = "PWR_RDY 0 before the M4U";
		goto out;
	}

	mtk_apu_cnt_irq_enable(apu);
	mtk_apu_rv_mbox_spare(apu);

	stop = mtk_apu_m4u_init(apu, mode);
	if (stop) {
		mtk_apu_rv_stop(apu, "M4U set-up failed");
		goto out;
	}

	writel(lower_32_bits(apu->rv_cfg_da),
	       apu->mbox + APU_MBOX_HOST_CONFIG_ADDR);
	dev_dbg(apu->dev, "RISC-V boot: MBOX_HOST_CONFIG_ADDR (0x%03x) <- 0x%08x\n",
		APU_MBOX_HOST_CONFIG_ADDR, lower_32_bits(apu->rv_cfg_da));

	writel(APU_MBOX_INBOX_IRQ_MASK_VAL,
	       apu->mbox + APU_MBOX_INBOX_IRQ_MASK);
	dev_dbg(apu->dev, "RISC-V boot: INBOX_IRQ_MASK (0x%03x) <- 0x%08x\n",
		APU_MBOX_INBOX_IRQ_MASK, APU_MBOX_INBOX_IRQ_MASK_VAL);

	val = readl(apu->mbox + APU_MBOX_OUTBOX_IRQ);
	dev_dbg(apu->dev, "RISC-V boot: OUTBOX_IRQ (0x%03x) = 0x%08x\n",
		APU_MBOX_OUTBOX_IRQ, val);
	writel(val, apu->mbox + APU_MBOX_OUTBOX_IRQ);
	dev_dbg(apu->dev, "RISC-V boot: OUTBOX_IRQ (0x%03x) <- 0x%08x (acknowledge)\n",
		APU_MBOX_OUTBOX_IRQ, val);

	apu->rv_state = APU_RV_BOOTING;
	apu->rv_irq_on = true;
	enable_irq(apu->rv_irq);
	dev_dbg(apu->dev, "RISC-V boot: mbox0 IRQ %d enabled\n", apu->rv_irq);

	apu->rv_booted = true;
	for (i = 0; i < ARRAY_SIZE(mtk_apu_pwr_rv_boot_ops); i++) {
		op = &mtk_apu_pwr_rv_boot_ops[i];
		if (op->op == APUSYS_OP_RV_START_MP) {
			/*
			 * The config, its logger fields included, and the
			 * tables are written through write-combined mappings
			 * of no-map memory: no cache holds a line of them, so
			 * there is nothing to clean, only buffered writes to
			 * complete before the core starts.
			 */
			wmb();
		}
		a0 = mtk_apu_pwr_sip(op->op, 0);
		if (op->op == APUSYS_OP_RV_START_MP)
			apu->rv_t_start = ktime_get();
		dev_dbg(apu->dev, "RISC-V boot: SMC 0x51e (%lu, 0) %s returned %ld\n",
			op->op, op->name, a0);
		if (a0 < 0) {
			stop = op->name;
			mtk_apu_rv_stop(apu, "boot SMC failed");
			goto out;
		}
	}

	dev_dbg(apu->dev, "RISC-V boot: waiting up to %u s for the INIT IPI, M4U fault registers read every %u ms\n",
		APU_RV_INIT_TIMEOUT_MS / 1000, APU_M4U_FAULT_POLL_MS);
	mutex_unlock(&apu->rv_lock);

	mtk_apu_m4u_watch(apu);

	mutex_lock(&apu->rv_lock);
	mtk_apu_m4u_summary(apu);
	switch (apu->rv_state) {
	case APU_RV_BOOTING:
		dev_warn_ratelimited(apu->dev, "RISC-V boot: no INIT IPI within %u s of op 11\n",
				     APU_RV_INIT_TIMEOUT_MS / 1000);
		val = mtk_apu_pwr_rd(apu, APU_RPC_INTF_PWR_RDY, "PWR_RDY", -1);
		if (val & APU_RPC_PWR_RDY) {
			dev_dbg(apu->dev, "RISC-V boot: INBOX_IRQ (0x%03x) = 0x%08x\n",
				APU_MBOX_INBOX_IRQ,
				readl(apu->mbox + APU_MBOX_INBOX_IRQ));
			dev_dbg(apu->dev, "RISC-V boot: OUTBOX_IRQ (0x%03x) = 0x%08x\n",
				APU_MBOX_OUTBOX_IRQ,
				readl(apu->mbox + APU_MBOX_OUTBOX_IRQ));
			dev_dbg(apu->dev, "RISC-V boot: RV_PWR_STA_FLG (0x%03x) = 0x%08x\n",
				APU_MBOX_RV_PWR_STA_FLG,
				readl(apu->mbox + APU_MBOX_RV_PWR_STA_FLG));
		}
		stop = "INIT wait";
		why = "no INIT IPI";
		break;
	case APU_RV_STOPPED:
		stop = "INIT wait";
		break;
	default:
		if (mode == APU_M4U_EMPTY) {
			stop = "m4u=empty diagnosis";
			why = "m4u=empty: diagnosis done";
			break;
		}
		dev_dbg(apu->dev, "RISC-V boot: RISC-V %s; deep idle is answered when the firmware asks, the final counts are logged at the end of the window (deep idle done, or %u s after INIT)\n",
			mtk_apu_pwr_rv_state_name[apu->rv_state],
			APU_RV_DEEP_IDLE_TIMEOUT_MS / 1000);
		break;
	}

	dev_dbg(apu->dev, "RISC-V boot: INIT wait over: read the BL31 log now, /sys/kernel/debug/mtk-atf-log and /sys/kernel/debug/mtk-atf-log-runtime\n");
	if (why)
		mtk_apu_rv_stop(apu, why);
out:
	mutex_unlock(&apu->rv_lock);

	return stop;
}

static void mtk_apu_pwr_summary(struct mtk_apu_pwr *apu, const char *stop)
{
	char v[V_NUM][11];
	int i;

	for (i = 0; i < V_NUM; i++) {
		if (apu->have[i])
			snprintf(v[i], sizeof(v[i]), "0x%08x", apu->val[i]);
		else
			strscpy(v[i], "-");
	}

	dev_dbg(apu->dev,
		"stage %c %s%s: SPM2APU_CON before %s after %s; PWR_RDY before %s, wake %s, after %s\n",
		apu->cur, stop ? "stopped at " : "done", stop ?: "",
		v[V_SPM_BEFORE], v[V_SPM_AFTER], v[V_RDY_BEFORE],
		v[V_RDY_WAKE], v[V_RDY_AFTER]);
}

static int mtk_apu_pwr_run(struct mtk_apu_pwr *apu, enum apu_stage stage)
{
	const char *stop = NULL;

	apu->cur = mtk_apu_pwr_stage_name[stage];
	apu->last_stop = NULL;
	memset(apu->have, 0, sizeof(apu->have));
	dev_dbg(apu->dev, "stage %c: start\n", apu->cur);

	mtk_apu_pwr_stage_a(apu);
	if (stage == APU_STAGE_B) {
		stop = mtk_apu_pwr_stage_b(apu);
	} else if (stage == APU_STAGE_W) {
		if (apu->val[V_RDY_BEFORE] & APU_RPC_PWR_RDY) {
			dev_dbg(apu->dev, "power-on refused: PWR_RDY bit 0 = 1; it needs a fresh RPC, not woken in this boot\n");
			apu->last_stop = "refused, PWR_RDY bit 0 = 1";
			return -EPERM;
		}
		if (apu->wake_sent) {
			dev_dbg(apu->dev, "power-on refused: a wake was already sent in this boot; it needs a fresh RPC\n");
			apu->last_stop = "refused, a wake was already sent";
			return -EPERM;
		}
		stop = mtk_apu_pwr_stage_w(apu);
		if (!stop)
			apu->w_ok = true;
	} else if (stage == APU_STAGE_R) {
		if (!(apu->val[V_RDY_BEFORE] & APU_RPC_PWR_RDY)) {
			dev_dbg(apu->dev, "RISC-V boot refused: PWR_RDY bit 0 = 0, the APU is asleep\n");
			apu->last_stop = "refused, PWR_RDY bit 0 = 0";
			return -EPERM;
		}
		stop = mtk_apu_pwr_stage_r(apu);
	}

	mtk_apu_pwr_summary(apu, stop);
	apu->last_stop = stop;

	apu->last = stage;
	apu->last_ok = !stop;
	if (stage == APU_STAGE_A)
		apu->locked = false;
	else if (stop)
		apu->locked = true;

	return stop ? -EIO : 0;
}

static ssize_t stage_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct mtk_apu_pwr *apu = dev_get_drvdata(dev);
	enum apu_rv_state rv;
	ssize_t ret;

	if (!mutex_trylock(&apu->lock))
		return sysfs_emit(buf, "busy\n");
	rv = READ_ONCE(apu->rv_state);
	if (apu->last == APU_STAGE_NONE)
		ret = sysfs_emit(buf, "none%s\n",
				 apu->w_used ? ", w used" : "");
	else
		ret = sysfs_emit(buf, "%c %s%s%s%s%s%s\n",
				 mtk_apu_pwr_stage_name[apu->last],
				 apu->last_ok ? "done" : "stopped",
				 apu->locked ? ", b, w and r refused until a" : "",
				 apu->w_used ? ", w used" : "",
				 apu->r_used ? ", r used, RISC-V " : "",
				 apu->r_used ? mtk_apu_pwr_rv_state_name[rv] : "",
				 apu->auto_started ? ", automatic run" : "");
	mutex_unlock(&apu->lock);

	return ret;
}

static const char * const mtk_apu_pwr_stage_args[] = {
	"a", "b", "w", "r", "1", "2", "A", "B", "s", "S", "4",
};

static const enum apu_stage mtk_apu_pwr_stage_of_arg[] = {
	APU_STAGE_A, APU_STAGE_B, APU_STAGE_W, APU_STAGE_R,
	APU_STAGE_A, APU_STAGE_B,
	APU_STAGE_A, APU_STAGE_B,
	APU_STAGE_RPC_SLEEP, APU_STAGE_RPC_SLEEP, APU_STAGE_RPC_SLEEP,
};

static_assert(ARRAY_SIZE(mtk_apu_pwr_stage_args) ==
	      ARRAY_SIZE(mtk_apu_pwr_stage_of_arg));

/* what the RISC-V boot needs from the device tree and the boot loader */
static int mtk_apu_pwr_r_resources(struct mtk_apu_pwr *apu)
{
	struct device *dev = apu->dev;

	if (!apu->mbox || !apu->m4u || apu->rv_irq <= 0 ||
	    !apu->rv_pool || !apu->rv_have_log) {
		dev_dbg(dev, "RISC-V boot refused: the device tree gives no%s%s%s%s%s\n",
			apu->mbox ? "" : " mailbox,",
			apu->m4u ? "" : " M4U normal bank,",
			apu->rv_irq > 0 ? "" : " mbox0 interrupt,",
			apu->rv_pool ? "" : " memory-region,",
			apu->rv_have_log ? "" : " log buffer memory-region");
		return -ENODEV;
	}
	if (!apu->rv_have_fw) {
		dev_dbg(dev, "RISC-V boot refused: no %s carveout, the boot loader has not preloaded the RISC-V firmware\n",
			APU_RV_FW_COMPATIBLE);
		return -ENODEV;
	}

	return 0;
}

/* the checks that need no APU access; apu->lock held */
static int mtk_apu_pwr_refuse(struct mtk_apu_pwr *apu, enum apu_stage stage,
			      const char *arg)
{
	struct device *dev = apu->dev;
	int ret;

	if (stage == APU_STAGE_W && apu->w_used) {
		dev_dbg(dev, "power-on refused: it runs once per boot and has already run\n");
		return -EPERM;
	}

	if ((stage == APU_STAGE_B || stage == APU_STAGE_W) && apu->r_used) {
		dev_dbg(dev, "stage %s refused: the RISC-V boot has started, the RISC-V firmware owns the APU power\n",
			arg);
		return -EPERM;
	}

	if (stage == APU_STAGE_R) {
		if (apu->r_used) {
			dev_dbg(dev, "RISC-V boot refused: it runs once per boot and has already run\n");
			return -EPERM;
		}
		ret = mtk_apu_pwr_r_resources(apu);
		if (ret)
			return ret;
		if (!apu->w_ok) {
			dev_dbg(dev, "RISC-V boot refused: needs a successful power-on in this boot (CG_EN right after a fresh wake)\n");
			return -EPERM;
		}
	}

	if (stage != APU_STAGE_A && apu->locked) {
		dev_dbg(dev, "stage %s refused: stage %c stopped on a failure, run the status check (a) first\n",
			arg, mtk_apu_pwr_stage_name[apu->last]);
		return -EPERM;
	}

	return 0;
}

static ssize_t stage_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct mtk_apu_pwr *apu = dev_get_drvdata(dev);
	enum apu_stage stage;
	const char *arg;
	int ret;

	ret = sysfs_match_string(mtk_apu_pwr_stage_args, buf);
	if (ret < 0)
		return -EINVAL;
	arg = mtk_apu_pwr_stage_args[ret];
	stage = mtk_apu_pwr_stage_of_arg[ret];

	if (stage == APU_STAGE_RPC_SLEEP) {
		dev_dbg(dev, "stage %s refused: removed, it wrote the RPC directly; RPC writes are secure-only\n",
			arg);
		return -EPERM;
	}

	if (system_state != SYSTEM_RUNNING)
		return -EAGAIN;

	if (!mutex_trylock(&apu->lock)) {
		dev_dbg(dev, "stage %s refused: another stage is running\n",
			arg);
		return -EBUSY;
	}

	if (stage != APU_STAGE_A && apu->auto_started) {
		dev_dbg(dev, "stage %s refused: the automatic run (autostart) has powered the APU on in this boot\n",
			arg);
		ret = -EPERM;
	} else {
		ret = mtk_apu_pwr_refuse(apu, stage, arg);
	}
	if (!ret)
		ret = mtk_apu_pwr_run(apu, stage);
	mutex_unlock(&apu->lock);

	return ret ?: count;
}
static DEVICE_ATTR_RW(stage);

/*
 * The automatic run, see the top of the file. The work first waits, in
 * steps of 1 s, for the end of the boot, then autostart_delay seconds,
 * then runs w and r with lock held, so that "stage" refuses with -EBUSY
 * meanwhile. A run whose r reached INIT ends from the interrupt thread or
 * the deep idle timeout (mtk_apu_rv_window_end()); any other run ends
 * here.
 */
static void mtk_apu_auto_work(struct work_struct *work)
{
	struct mtk_apu_pwr *apu = container_of(to_delayed_work(work),
					       struct mtk_apu_pwr, auto_work);
	struct device *dev = apu->dev;
	const char *stage = "w";
	u32 rdy;
	int ret;

	if (!apu->auto_due) {
		if (system_state != SYSTEM_RUNNING) {
			queue_delayed_work(system_freezable_wq, &apu->auto_work,
					   HZ);
			return;
		}
		apu->auto_due = true;
		dev_dbg(dev, "autostart: boot complete, power-on and RISC-V boot in %u s\n",
			autostart_delay);
		queue_delayed_work(system_freezable_wq, &apu->auto_work,
				   (unsigned long)autostart_delay * HZ);
		return;
	}

	mutex_lock(&apu->lock);

	if (!READ_ONCE(autostart)) {
		dev_dbg(dev, "autostart: switched off (autostart=0): nothing run\n");
		goto unlock;
	}

	/* the once-per-boot rules of "stage", and what r will need */
	if (mtk_apu_pwr_refuse(apu, APU_STAGE_W, "w") ||
	    mtk_apu_pwr_r_resources(apu)) {
		dev_dbg(dev, "autostart: skipped, see the refusal above: nothing run\n");
		goto unlock;
	}

	/* the RPC registers are readable in any state */
	rdy = readl(apu->rpc + APU_RPC_INTF_PWR_RDY);
	if ((rdy & APU_RPC_PWR_RDY) || apu->wake_sent) {
		dev_dbg(dev, "autostart: skipped, PWR_RDY 0x%08x%s; the run needs an APU never woken in this boot: nothing run\n",
			rdy, apu->wake_sent ? ", a wake was sent in this boot" : "");
		goto unlock;
	}

	apu->auto_started = true;
	mutex_lock(&apu->rv_lock);
	apu->auto_t0 = ktime_get();
	WRITE_ONCE(apu->auto_active, true);
	__pm_stay_awake(apu->auto_ws);
	mutex_unlock(&apu->rv_lock);
	dev_dbg(dev, "autostart: power-on and RISC-V boot; system sleep held off until the deep idle is done or the run stops\n");

	ret = mtk_apu_pwr_run(apu, APU_STAGE_W);
	if (!ret) {
		stage = "r";
		ret = mtk_apu_pwr_run(apu, APU_STAGE_R);
	}

	/*
	 * A failed r that reached its window has ended the run already; one
	 * that stopped before it, or a failed w, ends it here. A successful
	 * r leaves it to the end of its window.
	 */
	if (ret) {
		mutex_lock(&apu->rv_lock);
		mtk_apu_auto_end(apu, stage, apu->last_stop ?: "refused");
		mutex_unlock(&apu->rv_lock);
	}
unlock:
	mutex_unlock(&apu->lock);
}

/*
 * No system sleep while the automatic run is on: the wakeup source stops
 * a suspend that checks the wakeup events (wakeup_count, autosleep), this
 * also one written straight to /sys/power/state.
 */
static int mtk_apu_pwr_prepare(struct device *dev)
{
	struct mtk_apu_pwr *apu = dev_get_drvdata(dev);

	if (!READ_ONCE(apu->auto_active))
		return 0;

	dev_warn_ratelimited(dev, "autostart: the run is not over (no deep idle yet): system sleep refused\n");
	return -EBUSY;
}

static const struct dev_pm_ops mtk_apu_pwr_pm_ops = {
	.prepare = mtk_apu_pwr_prepare,
};

static ssize_t m4u_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct mtk_apu_pwr *apu = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n",
			  mtk_apu_m4u_mode_name[READ_ONCE(apu->m4u_mode)]);
}

/* read when the RISC-V boot starts, once per boot */
static ssize_t m4u_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct mtk_apu_pwr *apu = dev_get_drvdata(dev);
	int ret;

	ret = sysfs_match_string(mtk_apu_m4u_mode_name, buf);
	if (ret < 0)
		return -EINVAL;

	if (!mutex_trylock(&apu->lock))
		return -EBUSY;
	WRITE_ONCE(apu->m4u_mode, ret);
	dev_dbg(dev, "m4u=%s%s\n", mtk_apu_m4u_mode_name[ret],
		apu->r_used ? " (the RISC-V core was already started in this boot)" : "");
	mutex_unlock(&apu->lock);

	return count;
}
static DEVICE_ATTR_RW(m4u);

static struct attribute *mtk_apu_pwr_attrs[] = {
	&dev_attr_stage.attr,
	&dev_attr_m4u.attr,
	NULL
};
ATTRIBUTE_GROUPS(mtk_apu_pwr);

static void mtk_apu_rv_release_mem(void *data)
{
	of_reserved_mem_device_release(data);
}

static void mtk_apu_rv_cancel_work(void *data)
{
	struct mtk_apu_pwr *apu = data;

	cancel_delayed_work_sync(&apu->rv_di_work);
}

static void mtk_apu_auto_cancel(void *data)
{
	struct mtk_apu_pwr *apu = data;

	cancel_delayed_work_sync(&apu->auto_work);
}

static void mtk_apu_auto_ws_unregister(void *data)
{
	wakeup_source_unregister(data);
}

/* the automatic run: its wakeup source and work; after everything else */
static int mtk_apu_auto_probe(struct mtk_apu_pwr *apu)
{
	struct device *dev = apu->dev;
	int ret;

	if (!autostart) {
		dev_dbg(dev, "APU not touched; autostart=0: write a, b, w or r to \"stage\" to run a stage\n");
		return 0;
	}

	apu->auto_ws = wakeup_source_register(dev, "mtk-apu-autostart");
	if (!apu->auto_ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, mtk_apu_auto_ws_unregister,
				       apu->auto_ws);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&apu->auto_work, mtk_apu_auto_work);
	ret = devm_add_action_or_reset(dev, mtk_apu_auto_cancel, apu);
	if (ret)
		return ret;
	queue_delayed_work(system_freezable_wq, &apu->auto_work, 0);

	dev_dbg(dev, "APU not touched yet; autostart: power-on and RISC-V boot %u s after the boot has completed\n",
		autostart_delay);

	return 0;
}

/*
 * The counted lines, each requested disabled. A line that is missing or
 * cannot be requested is logged and left out: they are diagnostics only.
 * Returns the number requested, or -EPROBE_DEFER.
 */
static int mtk_apu_cnt_irq_probe(struct platform_device *pdev,
				 struct mtk_apu_pwr *apu)
{
	struct device *dev = &pdev->dev;
	struct mtk_apu_cnt_irq *c;
	struct irq_data *d;
	unsigned int i, n = 0;
	const char *label;
	int irq, ret;

	for (i = 0; i < APU_CNT_IRQS; i++) {
		c = &apu->cnt_irq[i];
		c->dev = dev;
		c->name = mtk_apu_cnt_irq_names[i];
		atomic_set(&c->count, 0);

		irq = platform_get_irq_byname_optional(pdev, c->name);
		if (irq == -EPROBE_DEFER)
			return irq;
		if (irq <= 0) {
			if (irq != -ENXIO)
				dev_dbg(dev, "RISC-V boot: %s interrupt not counted: %d\n",
					c->name, irq);
			continue;
		}

		d = irq_get_irq_data(irq);
		/* GIC SPIs start at hardware interrupt 32 */
		c->spi = d && irqd_to_hwirq(d) >= 32 ? irqd_to_hwirq(d) - 32 : 0;

		label = devm_kasprintf(dev, GFP_KERNEL, "mtk-apu-%s", c->name);
		if (!label)
			return -ENOMEM;
		if (i == APU_CNT_IRQ_M4U4)
			ret = devm_request_threaded_irq(dev, irq, NULL,
							mtk_apu_m4u4_irq_thread,
							IRQF_ONESHOT |
							IRQF_NO_AUTOEN,
							label, apu);
		else
			ret = devm_request_irq(dev, irq,
					       mtk_apu_cnt_irq_handler,
					       IRQF_NO_AUTOEN, label, c);
		if (ret) {
			dev_dbg(dev, "RISC-V boot: %s interrupt (SPI %lu, IRQ %d) not requested: %d\n",
				c->name, c->spi, irq, ret);
			continue;
		}
		c->irq = irq;
		n++;
	}

	return n;
}

/*
 * The resources of the RISC-V boot, all optional: the mailbox mapping, the mbox0
 * interrupt and the counted lines (requested disabled), the buffer pool
 * and the firmware carveout. Nothing here accesses the APU.
 */
static int mtk_apu_rv_probe(struct platform_device *pdev,
			    struct mtk_apu_pwr *apu)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct resource *res;
	int ret, ncnt;

	ret = devm_mutex_init(dev, &apu->rv_lock);
	if (ret)
		return ret;
	init_completion(&apu->rv_init_done);
	INIT_DELAYED_WORK(&apu->rv_di_work, mtk_apu_rv_di_timeout);
	ratelimit_state_init(&apu->m4u4_rs, HZ, APU_M4U4_LOG_BURST);
	ratelimit_set_flags(&apu->m4u4_rs, RATELIMIT_MSG_ON_RELEASE);
	ret = devm_add_action_or_reset(dev, mtk_apu_rv_cancel_work, apu);
	if (ret)
		return ret;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mbox");
	if (res) {
		apu->mbox = devm_ioremap_resource(dev, res);
		if (IS_ERR(apu->mbox))
			return PTR_ERR(apu->mbox);
	}

	/*
	 * The normal bank only: banks 1 to 4 behind it are never mapped, read
	 * or written; only the firmware sets up bank 4.
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "m4u");
	if (res) {
		apu->m4u = devm_ioremap_resource(dev, res);
		if (IS_ERR(apu->m4u))
			return PTR_ERR(apu->m4u);
	}

	apu->rv_irq = platform_get_irq_byname_optional(pdev, "mbox0");
	if (apu->rv_irq > 0) {
		ret = devm_request_threaded_irq(dev, apu->rv_irq, NULL,
						mtk_apu_rv_irq_thread,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						"mtk-apu-rv", apu);
		if (ret)
			return ret;
	} else if (apu->rv_irq != -ENXIO) {
		return apu->rv_irq;
	}

	ncnt = mtk_apu_cnt_irq_probe(pdev, apu);
	if (ncnt < 0)
		return ncnt;

	ret = of_reserved_mem_device_init(dev);
	if (!ret) {
		apu->rv_pool = true;
		ret = devm_add_action_or_reset(dev, mtk_apu_rv_release_mem, dev);
		if (ret)
			return ret;
	} else if (ret != -ENODEV) {
		return ret;
	}

	/* the log buffer region: only looked up here, mapped by the RISC-V boot */
	apu->rv_have_log =
		!of_reserved_mem_region_to_resource(dev->of_node, 1,
						    &apu->rv_log_res);

	np = of_find_compatible_node(NULL, NULL, APU_RV_FW_COMPATIBLE);
	if (np) {
		apu->rv_have_fw = of_device_is_available(np) &&
				  !of_address_to_resource(np, 0, &apu->rv_fw);
		of_node_put(np);
	}

	dev_dbg(dev, "RISC-V boot: mailbox %s, M4U normal bank %s, mbox0 IRQ %d, buffer pool %s, log buffer region %s, firmware carveout %s\n",
		apu->mbox ? "mapped" : "not described",
		apu->m4u ? "mapped" : "not described", apu->rv_irq,
		apu->rv_pool ? "attached" : "not described",
		apu->rv_have_log ? "found" : "not described",
		apu->rv_have_fw ? "found" : "not found");
	dev_dbg(dev, "RISC-V boot: %d of %zu counted interrupts requested\n",
		ncnt, APU_CNT_IRQS);

	return 0;
}

/* no APU register is read or written here */
static int mtk_apu_pwr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_apu_pwr *apu;
	int ret;

	apu = devm_kzalloc(dev, sizeof(*apu), GFP_KERNEL);
	if (!apu)
		return -ENOMEM;
	apu->dev = dev;

	ret = devm_mutex_init(dev, &apu->lock);
	if (ret)
		return ret;

	apu->rpc = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(apu->rpc))
		return PTR_ERR(apu->rpc);

	apu->spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(apu->spm)) {
		dev_dbg(dev, "no SPM regmap (%ld), SPM2APU_CON will not be read\n",
			PTR_ERR(apu->spm));
		apu->spm = NULL;
	}

	ret = mtk_apu_rv_probe(pdev, apu);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, apu);

	if (boot_cycle)
		dev_dbg(dev, "boot_cycle ignored: see autostart and \"stage\"\n");

	return mtk_apu_auto_probe(apu);
}

static const struct of_device_id mtk_apu_pwr_of_match[] = {
	{ .compatible = "mediatek,mt6878-apu-rpc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_apu_pwr_of_match);

static struct platform_driver mtk_apu_pwr_driver = {
	.probe = mtk_apu_pwr_probe,
	.driver = {
		.name = "mtk-apu-pwr",
		.of_match_table = mtk_apu_pwr_of_match,
		.dev_groups = mtk_apu_pwr_groups,
		.pm = pm_sleep_ptr(&mtk_apu_pwr_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mtk_apu_pwr_driver);

MODULE_DESCRIPTION("MediaTek MT6878 APU power controller stages");
MODULE_LICENSE("GPL");
