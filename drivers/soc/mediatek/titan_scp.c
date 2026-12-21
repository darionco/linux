// SPDX-License-Identifier: GPL-2.0-only
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_reserved_mem.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/titan_scp.h>
#include "titan_scp_clock.h"
#include "titan_scp_logger.h"

static unsigned int enable;
static bool initialized;
static bool attempted;
static bool logger_ack;
static bool logger_mismatch;
static struct titan_logger logger;

static int layout_set(const char *val, const struct kernel_param *kp)
{
	char *copy __free(kfree) = NULL;
	u32 layout[4];
	char *next;
	unsigned int i;

	if (attempted || logger_ack)
		return -EBUSY;
	if (!val || strlen(val) > 64)
		return -EINVAL;
	copy = kstrdup(val, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	next = copy;
	for (i = 0; i < ARRAY_SIZE(layout); i++) {
		char *token = strsep(&next, ",");

		if (!token || kstrtou32(token, 0, &layout[i]))
			return -EINVAL;
	}
	if (next || !titan_log_layout_valid(layout))
		return -EINVAL;
	memcpy(logger.layout, layout, sizeof(layout));
	return 0;
}

static int layout_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%#x,%#x,%#x,%#x\n", logger.layout[0], logger.layout[1],
			  logger.layout[2], logger.layout[3]);
}

static int logger_set(const char *val, const struct kernel_param *kp)
{
	bool requested;

	if (attempted)
		return -EBUSY;
	if (!val || kstrtobool(val, &requested) ||
	    (requested && !titan_log_layout_valid(logger.layout)))
		return -EINVAL;
	logger_ack = requested;
	return 0;
}

static int logger_state_get(char *buf, const struct kernel_param *kp)
{
	if (READ_ONCE(logger_mismatch))
		return sysfs_emit(buf, "mismatch\n");
	return sysfs_emit(buf, "%s\n", READ_ONCE(logger.sent) ? "acked" : "off");
}

static const struct kernel_param_ops logger_state_ops = { .get = logger_state_get };
module_param_cb(logger_state, &logger_state_ops, NULL, 0444);

static const struct kernel_param_ops layout_ops = { .set = layout_set, .get = layout_get };
static const struct kernel_param_ops logger_ops = { .set = logger_set, .get = param_get_bool };
module_param_cb(expected_layout, &layout_ops, NULL, 0600);
module_param_cb(logger_ack, &logger_ops, &logger_ack, 0600);

static phys_addr_t region_base[20];
static u32 region_size[20];

static bool titan_scp_region(struct device_node *scp, int index,
			     phys_addr_t base, phys_addr_t size)
{
	struct device_node *node __free(device_node) =
		of_parse_phandle(scp, "memory-region", index);
	struct reserved_mem *mem;

	if (!node || !of_property_read_bool(node, "no-map"))
		return false;
	mem = of_reserved_mem_lookup(node);
	return mem && mem->base == base && mem->size == size;
}

static int titan_scp_validate(void)
{
	static const u32 sizes[20] = {
		[1] = 0xca700, [2] = 0x100000, [3] = 0x180000,
		[5] = 0xa000, [7] = 0x1a000, [8] = 0x10000,
		[9] = 0x1000, [10] = 0x2000, [11] = 0x100,
		[12] = 0x100, [19] = 0x200,
	};
	struct device_node *scp __free(device_node) = of_find_node_by_path("/scp@1c400000");
	u32 table[36], used = 0;
	unsigned int i, id;

	if (!scp || of_device_is_available(scp) ||
	    !titan_scp_region(scp, 0, 0x8f000000, 0x3a0000) ||
	    !titan_scp_region(scp, 1, 0xb8000000, 0x2300000) ||
	    of_property_match_string(scp, "secure-dump", "enable") != 0 ||
	    of_property_match_string(scp, "scp-skip-coredump", "enable") != 0 ||
	    of_property_count_u32_elems(scp, "scp-mem-tbl") != ARRAY_SIZE(table) ||
	    of_property_read_u32_array(scp, "scp-mem-tbl", table, ARRAY_SIZE(table)))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(table); i += 3) {
		id = table[i];
		if (id >= ARRAY_SIZE(sizes) || (i && id <= table[i - 3]) ||
		    table[i + 1] != sizes[id] || table[i + 2] ||
		    sizes[id] > 0x3a0000 - used)
			return -EINVAL;
		region_base[id] = 0x8f000000 + used;
		region_size[id] = sizes[id];
		used += sizes[id];
	}
	if (table[0] || used != 0x381b00)
		return -EINVAL;

	pr_info("titan_scp: share 0x8f000000+0x3a0000 used %#x firmware 0xb8000000+0x2300000\n",
		used);
	return 0;
}

enum host_phase { OFF, ARMED, WAIT_READY, READY, WAIT_ACK, ACK, ONLINE, DEAD };

static atomic_t phase = ATOMIC_INIT(OFF);
static DECLARE_COMPLETION(ready);
static DECLARE_COMPLETION(boot_event);
static enum titan_transport_state transport_state;
static struct notifier_block *transport_owner;
static u64 calibration_sent_ns;
static DEFINE_MUTEX(tx_lock);
static DEFINE_SPINLOCK(state_lock);
static ATOMIC_NOTIFIER_HEAD(sensor_events);
static struct titan_scp_clock clock_data;
static int lines[6];
static void __iomem *infra, *cfg_ap;

struct mailbox {
	void __iomem *data;
	void __iomem *set;
	void __iomem *clear;
};

static struct mailbox boxes[4];

static void host_dead(int error)
{
	int previous;

	scoped_guard(spinlock_irqsave, &state_lock) {
		previous = atomic_xchg(&phase, DEAD);
		WRITE_ONCE(transport_state, TITAN_FAILED);
	}
	if (previous != DEAD) {
		WRITE_ONCE(enable, 0);
		pr_err("titan_scp: host dead (%d); no retry\n", error);
		complete_all(&ready);
		complete_all(&boot_event);
	}
}

static bool online(void)
{
	return atomic_read_acquire(&phase) == ONLINE;
}

enum titan_transport_state titan_scp_transport_state(void)
{
	return READ_ONCE(transport_state);
}
EXPORT_SYMBOL_GPL(titan_scp_transport_state);

static int state_get(char *buf, const struct kernel_param *kp)
{
	static const char * const names[] = { "unclaimed", "claimed", "active", "failed" };

	return sysfs_emit(buf, "%s\n", names[titan_scp_transport_state()]);
}

static const struct kernel_param_ops state_ops = { .get = state_get };
module_param_cb(transport_state, &state_ops, NULL, 0444);

static bool transport_available(void)
{
	enum titan_transport_state state = titan_scp_transport_state();

	return online() && (state == TITAN_CLAIMED || state == TITAN_ACTIVE);
}

int titan_scp_claim(struct notifier_block *nb)
{
	int ret;

	if (!nb || !nb->notifier_call)
		return -EINVAL;
	guard(mutex)(&tx_lock);
	scoped_guard(spinlock_irqsave, &state_lock) {
		if (!online())
			return -ENODEV;
		if (transport_state == TITAN_FAILED)
			return -EALREADY;
		if (transport_state != TITAN_UNCLAIMED)
			return -EBUSY;
		transport_owner = nb;
		WRITE_ONCE(transport_state, TITAN_CLAIMED);
	}
	ret = atomic_notifier_chain_register(&sensor_events, nb);
	if (ret || !online()) {
		if (!ret)
			atomic_notifier_chain_unregister(&sensor_events, nb);
		guard(spinlock_irqsave)(&state_lock);
		transport_owner = NULL;
		WRITE_ONCE(transport_state, TITAN_FAILED);
		return ret ?: -ENODEV;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(titan_scp_claim);

int titan_scp_activate(struct notifier_block *nb)
{
	guard(spinlock_irqsave)(&state_lock);
	if (!online() || transport_state != TITAN_CLAIMED || !nb || nb != transport_owner)
		return -ENODEV;
	WRITE_ONCE(transport_state, TITAN_ACTIVE);
	return 0;
}
EXPORT_SYMBOL_GPL(titan_scp_activate);

void titan_scp_fail(struct notifier_block *nb)
{
	guard(spinlock_irqsave)(&state_lock);
	if (nb && nb == transport_owner)
		WRITE_ONCE(transport_state, TITAN_FAILED);
}
EXPORT_SYMBOL_GPL(titan_scp_fail);

int titan_scp_register(struct notifier_block *nb)
{
	return titan_scp_claim(nb);
}
EXPORT_SYMBOL_GPL(titan_scp_register);

int titan_scp_unregister(struct notifier_block *nb)
{
	guard(mutex)(&tx_lock);
	scoped_guard(spinlock_irqsave, &state_lock) {
		if (!nb || nb != transport_owner)
			return -ENOENT;
		transport_owner = NULL;
		WRITE_ONCE(transport_state, TITAN_FAILED);
	}
	return atomic_notifier_chain_unregister(&sensor_events, nb);
}
EXPORT_SYMBOL_GPL(titan_scp_unregister);

int titan_scp_sensor_region(unsigned int id, phys_addr_t *base, size_t *size)
{
	if (!transport_available())
		return -ENODEV;
	if (!base || !size || (id != 2 && (id < 8 || id > 12)))
		return -EINVAL;
	*base = region_base[id];
	*size = region_size[id];
	return 0;
}
EXPORT_SYMBOL_GPL(titan_scp_sensor_region);

static int awake(u32 bit)
{
	bool pending;
	u32 value;
	int i;

	if (atomic_read(&phase) == DEAD)
		return -EIO;
	writel(0xa0 | bit, infra + 0xb14);
	for (i = 1; i < 30000; i++) {
		if (atomic_read(&phase) == DEAD ||
		    irq_get_irqchip_state(lines[0], IRQCHIP_STATE_PENDING, &pending) || pending)
			return -EIO;
		value = readl(infra + 0xb14);
		if ((value & 0xa0) != 0xa0)
			return -EIO;
		if (!(value & bit)) {
			writel(0xa0 | bit, infra + 0xb18);
			return 0;
		}
		udelay(10);
	}
	return -ETIMEDOUT;
}

static void publish_logger_slot(void)
{
	lockdep_assert_held(&state_lock);
	writel(TITAN_LOG_BASE, logger.tcm + TITAN_LOG_SLOT);
	dsb(sy);
	WRITE_ONCE(logger.pending, true);
	pr_debug("titan_scp: logger TCM slot published at %llu ns\n", ktime_get_ns());
}

static int capture_logger(struct mailbox *box, u64 now)
{
	u32 msg[6];
	unsigned int i;
	int state;

	for (i = 0; i < ARRAY_SIZE(msg); i++)
		msg[i] = readl(box->data + 22 * 8 + i * 4);
	if (msg[0] != TITAN_LOG_INIT)
		return 0;
	guard(spinlock_irqsave)(&state_lock);
	state = atomic_read(&phase);
	if (logger.captured)
		return logger_ack ? -EALREADY : 0;
	pr_debug("titan_scp: logger at %llu ns cmd %#x slot %#x layout=%#x,%#x,%#x,%#x\n",
		now, msg[0], msg[1], msg[2], msg[3], msg[4], msg[5]);
	if (!logger_ack) {
		logger.captured = true;
		return 0;
	}
	if ((state != READY && state != WAIT_ACK) || msg[1] != TITAN_LOG_SLOT)
		return -EPROTO;
	logger.captured = true;
	if (!titan_log_layout_valid(msg + 2) ||
	    memcmp(msg + 2, logger.layout, sizeof(logger.layout))) {
		WRITE_ONCE(logger_ack, false);
		WRITE_ONCE(logger_mismatch, true);
		pr_warn("titan_scp: logger layout mismatch; no slot or reply, waiting for calibration ACK only\n");
		return 0;
	}
	if (state == WAIT_ACK)
		publish_logger_slot();
	return 0;
}

static int reply_logger(void)
{
	static const u32 reply[] = { TITAN_LOG_INIT, TITAN_LOG_BASE, TITAN_LOG_SIZE, 0, 0, 0 };
	struct mailbox *box = &boxes[1];
	unsigned int i;

	guard(spinlock_irqsave)(&state_lock);
	if ((atomic_read(&phase) != WAIT_ACK && atomic_read(&phase) != ACK) ||
	    !logger_ack || !logger.pending || logger.sent)
		return -EPROTO;
	if (readl(box->set) & BIT(0))
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(reply); i++)
		writel(reply[i], box->data + i * 4);
	/* The firmware may read the reply as soon as the pin rings. */
	mb();
	writel(BIT(0), box->set);
	writel(1, logger.dram + 8);
	/* The slot release must not pass the reply words. */
	wmb();
	WRITE_ONCE(logger.pending, false);
	WRITE_ONCE(logger.sent, true);
	pr_debug("titan_scp: logger channel 17 submitted at %llu ns\n", ktime_get_ns());
	return 0;
}

static int send_words(struct mailbox *box, int pin, const u32 *data, unsigned int words)
{
	unsigned int i;
	int ret;

	if (pin * 8 + words * sizeof(u32) > 0x100)
		return -EINVAL;
	ret = awake(BIT(0));
	if (ret)
		return ret;
	if (readl(box->set) & BIT(pin)) {
		awake(BIT(1));
		return -EBUSY;
	}
	guard(spinlock_irqsave)(&state_lock);
	if (box == &boxes[2]) {
		if (atomic_cmpxchg(&phase, READY, WAIT_ACK) != READY)
			return -EIO;
		if (logger_ack && logger.captured)
			publish_logger_slot();
	} else if (!transport_available()) {
		return -EIO;
	}
	for (i = 0; i < words; i++)
		writel(data[i], box->data + pin * 8 + i * 4);
	/* The firmware may read the slot as soon as the pin rings. */
	mb();
	if (box == &boxes[2])
		WRITE_ONCE(calibration_sent_ns, ktime_get_ns());
	writel(BIT(pin), box->set);
	return 0;
}

int titan_scp_send(unsigned int channel, const u32 *data, unsigned int words)
{
	int ret;

	if (!data || !words || (channel != 29 && channel != 31) ||
	    words > (channel == 29 ? 16 : 7))
		return -EINVAL;
	guard(mutex)(&tx_lock);
	if (!transport_available())
		return -ENODEV;
	ret = send_words(&boxes[1], channel == 29 ? 5 : 13, data, words);
	if (!ret)
		ret = awake(BIT(1));
	if (ret)
		host_dead(ret);
	return ret;
}
EXPORT_SYMBOL_GPL(titan_scp_send);

static void deliver(unsigned int channel, unsigned int pin, unsigned int words)
{
	struct titan_scp_message msg = { .words = words };
	unsigned int i;

	for (i = 0; i < words; i++)
		msg.data[i] = readl(boxes[1].data + pin * 8 + i * 4);
	atomic_notifier_call_chain(&sensor_events, channel, &msg);
}

static irqreturn_t host_irq(int irq, void *arg)
{
	static const u32 receive_masks[] = { 0x1800600, 0xe420000, 0x21800, 0x159c000 };
	int n = (int *)arg - lines;
	struct mailbox *box;
	u32 bits = 0;
	u64 now = ktime_get_ns();
	bool got_ready = false, got_ack = false;

	if (n < 2 || atomic_read(&phase) <= ARMED || atomic_read(&phase) == DEAD)
		goto fault;
	box = &boxes[n - 2];
	bits = readl(box->clear);
	if (!bits || (bits & ~receive_masks[n - 2]) ||
	    (n == 3 && (bits & BIT(17))) || (n == 4 && (bits & BIT(12))))
		goto fault;
	if (n == 3 && (bits & BIT(25))) {
		if (readl(box->data + 25 * 8) != SZ_1M ||
		    atomic_cmpxchg(&phase, WAIT_READY, READY) != WAIT_READY)
			goto fault;
		got_ready = true;
	}
	if (n == 3 && (bits & BIT(22)) && !online() && capture_logger(box, now))
		goto fault;
	if (n == 4 && (bits & BIT(11))) {
		u64 sent;

		scoped_guard(spinlock_irqsave, &state_lock) {
			sent = READ_ONCE(calibration_sent_ns);
			if (!sent || now < sent ||
			    atomic_cmpxchg(&phase, WAIT_ACK, ACK) != WAIT_ACK)
				goto fault;
		}
		pr_debug("titan_scp: calibration ACK ch5 line4 pin11 value %#x after %llu us\n",
			readl(box->data + 11 * 8), div_u64(now - sent, NSEC_PER_USEC));
		got_ack = true;
	}
	if (n == 3 && transport_available()) {
		if (bits & BIT(26))
			deliver(30, 26, 2);
		if (bits & BIT(27))
			deliver(32, 27, 7);
	}
	writel(1, cfg_ap + 0x18);
	writel(bits, box->clear);
	if (got_ready)
		complete(&ready);
	if (got_ack || (n == 3 && (bits & BIT(22)) && logger_ack))
		complete(&boot_event);
	return IRQ_HANDLED;
fault:
	disable_irq_nosync(irq);
	pr_err("titan_scp: unexpected IRQ %d line %d phase %d sampled bits %#x\n",
	       irq, n, atomic_read(&phase), bits);
	host_dead(-EIO);
	return IRQ_HANDLED;
}

static void __iomem *map_bank(struct device_node *node, int index, u32 address, u32 length)
{
	struct resource res;

	if (!node || index < 0 || of_address_to_resource(node, index, &res) ||
	    res.start != address || resource_size(&res) != length)
		return NULL;
	return of_iomap(node, index);
}

static int setup_mailboxes(struct device_node *scp)
{
	struct device_node *ao __free(device_node) = of_find_node_by_path("/scp-infracfg-ao");
	int i, ret;

	infra = map_bank(ao, 0, 0x10001000, 0x1000);
	cfg_ap = map_bank(scp, 28, 0x1cb50000, 0x1000);
	if (!infra || !cfg_ap)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(boxes); i++) {
		u32 base = 0x1cba0000 + i * 0x10000;
		struct mailbox *box = &boxes[i];

		box->data = map_bank(scp, 8 + i * 4, base, 0x100);
		box->set = map_bank(scp, 9 + i * 4, base + 0x100, 4);
		box->clear = map_bank(scp, 10 + i * 4, base + 0x10c, 4);
		if (!box->data || !box->set || !box->clear)
			return -EINVAL;
		if (readl(box->clear) || readl(box->set))
			return -EBUSY;
	}
	for (i = 0; i < ARRAY_SIZE(lines); i++) {
		lines[i] = of_irq_get(scp, i);
		if (lines[i] <= 0) {
			ret = -ENODEV;
			goto fail;
		}
		ret = request_irq(lines[i], host_irq, IRQF_NO_AUTOEN, "titan_scp", &lines[i]);
		if (ret)
			goto fail;
	}
	atomic_set(&phase, ARMED);
	for (i = 0; i < ARRAY_SIZE(lines); i++)
		enable_irq(lines[i]);
	return 0;
fail:
	while (i--)
		free_irq(lines[i], &lines[i]);
	return ret;
}

static int wait_calibration(void)
{
	unsigned long start = jiffies;
	unsigned long deadline = start + msecs_to_jiffies(500);
	bool grace = false;
	int ret;

	for (;;) {
		long left = deadline - jiffies;

		if (left <= 0 || !wait_for_completion_timeout(&boot_event, left)) {
			if (grace)
				return -ETIMEDOUT;
			if (atomic_read(&phase) == WAIT_ACK)
				pr_debug("titan_scp: 500 ms checkpoint mbox2 set %#x clear %#x\n",
					  readl(boxes[2].set), readl(boxes[2].clear));
			deadline = start + msecs_to_jiffies(1500);
			grace = true;
			continue;
		}
		if (atomic_read(&phase) == DEAD)
			return -EIO;
		if (READ_ONCE(logger.pending)) {
			ret = reply_logger();
			if (ret)
				return ret;
			continue;
		}
		if (atomic_read(&phase) == ACK)
			return READ_ONCE(logger_ack) && !logger.sent ? -EPROTO : 0;
	}
}

static int boot_once(void)
{
	u32 calibration[2] = { 7, 800 | ((u32)clock_data.trim << 16) };
	int ret;
	bool pending;

	ret = irq_get_irqchip_state(lines[0], IRQCHIP_STATE_PENDING, &pending);
	if (ret || pending)
		return ret ?: -EBUSY;
	pr_info("titan_scp: mailboxes idle, WDT not pending, single secure release\n");
	if (atomic_cmpxchg(&phase, ARMED, WAIT_READY) != ARMED)
		return -EBUSY;
	ret = titan_scp_smc(0xc2000528, 3, 0);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&ready, msecs_to_jiffies(3000)))
		return -ETIMEDOUT;
	if (atomic_read(&phase) != READY)
		return -EIO;
	pr_info("titan_scp: READY; sending calibration\n");
	writel(0xff, cfg_ap + 0x18);
	ret = send_words(&boxes[2], 1, calibration, ARRAY_SIZE(calibration));
	if (ret)
		return ret;
	pr_debug("titan_scp: calibration TX ch5 pin1 at %llu ns\n",
		READ_ONCE(calibration_sent_ns));
	ret = wait_calibration();
	if (ret)
		return ret;
	return awake(BIT(1));
}

static int titan_scp_start(void)
{
	struct device_node *scp __free(device_node) = of_find_node_by_path("/scp@1c400000");
	int ret, release;

	if (logger_ack) {
		void __iomem *tcm = map_bank(scp, 0, 0x1c400000, SZ_1M);

		ret = titan_log_prepare(&logger, tcm, region_base[3], region_size[3]);
		if (ret)
			goto dead;
	}
	ret = titan_scp_clock_init(&clock_data, scp);
	if (ret)
		goto dead;
	ret = titan_scp_clock_enable(&clock_data);
	if (ret)
		goto dead;
	ret = titan_scp_smc(0xc2000232, 1, 1);
	if (ret) {
		titan_scp_clock_disable(&clock_data);
		goto dead;
	}
	ret = setup_mailboxes(scp);
	titan_scp_clock_disable(&clock_data);
	if (!ret) {
		ret = titan_scp_clock_enable(&clock_data);
		if (!ret) {
			ret = boot_once();
			if (ret)
				host_dead(ret);
			titan_scp_clock_disable(&clock_data);
		}
	}
	if (!ret && atomic_read(&phase) == ACK)
		ret = titan_scp_smc(0xc2000528, 11, 0);
	release = titan_scp_smc(0xc2000232, 1, 0);
	ret = ret ?: release;
	if (!ret) {
		guard(spinlock_irqsave)(&state_lock);
		if (atomic_cmpxchg(&phase, ACK, ONLINE) != ACK)
			return -EIO;
		WRITE_ONCE(enable, 2);
		if (logger.sent)
			schedule_delayed_work(&logger.snapshot, msecs_to_jiffies(2500));
		pr_info("titan_scp: READY and calibration ACK; sensors idle\n");
		return 0;
	}
dead:
	host_dead(ret);
	return ret;
}

static int titan_scp_set(const char *val, const struct kernel_param *kp)
{
	unsigned int requested;
	int ret = kstrtouint(val, 0, &requested);

	if (ret || requested > 2 || (!initialized && requested == 2))
		return -EINVAL;
	if (attempted)
		return -EBUSY;
	if (!initialized || !requested) {
		enable = requested;
		return 0;
	}
	ret = titan_scp_validate();
	if (ret)
		return ret;
	if (requested == 1) {
		pr_info("titan_scp: validation only, no release\n");
		return -EBUSY;
	}
	attempted = true;
	return titan_scp_start();
}

static int titan_scp_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(enable));
}

static const struct kernel_param_ops titan_scp_ops = {
	.set = titan_scp_set,
	.get = titan_scp_get,
};
module_param_cb(enable, &titan_scp_ops, &enable, 0600);

static int __init titan_scp_init(void)
{
	initialized = true;
	if (!enable)
		return 0;
	enable = 0;
	return titan_scp_validate() ?: -EBUSY;
}
late_initcall(titan_scp_init);
