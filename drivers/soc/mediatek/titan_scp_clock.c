// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include "titan_scp_clock.h"

#define VLP_UPDATE 0x004
#define VLP_MUX 0x008
#define VLP_SET 0x00c
#define VLP_CLEAR 0x010
#define ULPOSC_CON0 0x210
#define ULPOSC_CON1 0x214
#define ULPOSC_CON2 0x218
#define METER_CON0 0x230
#define METER_CON1 0x234
#define SCP_GATE BIT(7)
#define SCP_PARENT GENMASK(3, 0)
#define OSC_TARGET (800 * 512 / 26)

static void meter_write(u32 value, void __iomem *reg)
{
	writel(value, reg);
	dsb(st);
}

static u32 measure(void __iomem *vlp)
{
	void __iomem *ctrl = vlp + METER_CON0;
	void __iomem *count = vlp + METER_CON1;
	u32 sample, khz;

	meter_write(readl(ctrl) & ~BIT(15), ctrl);
	meter_write(readl(ctrl) | BIT(15), ctrl);
	meter_write((readl(ctrl) & ~GENMASK(20, 16)) | (25 << 16), ctrl);
	meter_write((readl(count) & ~GENMASK(25, 16)) | (511 << 16), count);
	meter_write((readl(ctrl) & GENMASK(23, 0)) | (3 << 24), ctrl);
	meter_write((readl(ctrl) & 0xffff8007) | BIT(12), ctrl);
	meter_write(readl(ctrl) | BIT(4), ctrl);
	udelay(40);
	sample = readl(count) & 0xffff;
	meter_write(BIT(15), ctrl);
	khz = (sample * 26000 / 512) * 4;
	return div_u64((u64)khz * 512, 26000);
}

static void trim_set(void __iomem *vlp, unsigned int shift, u32 mask, u32 value)
{
	void __iomem *reg = vlp + ULPOSC_CON0;
	u32 old = readl(reg);
	u32 next = (old & ~(mask << shift)) | (value << shift);

	if (old != next)
		writel(next, reg);
	udelay(50);
}

static int trim_search(void __iomem *vlp, u32 shift, u32 mask, int high)
{
	int low = 0, middle, first, second;

	while (high - low > 1) {
		middle = (low + high) / 2;
		trim_set(vlp, shift, mask, middle);
		first = measure(vlp);
		if (!first)
			return -EIO;
		if (first > OSC_TARGET)
			high = middle;
		else
			low = middle;
	}
	trim_set(vlp, shift, mask, low);
	first = measure(vlp);
	trim_set(vlp, shift, mask, high);
	second = measure(vlp);
	if (!first || !second)
		return -EIO;
	middle = abs(first - OSC_TARGET) < abs(second - OSC_TARGET) ? low : high;
	trim_set(vlp, shift, mask, middle);
	return middle;
}

static int oscillator(bool on)
{
	int ret = titan_scp_smc(0xc2000232, on ? 2 : 3, 0);

	udelay(50);
	return ret;
}

static int calibrate(struct titan_scp_clock *clock)
{
	void __iomem *vlp = clock->vlp;
	int ret, coarse, fine, sample;

	ret = oscillator(false);
	if (ret)
		return ret;
	writel(clock->config[0], vlp + ULPOSC_CON0);
	writel(clock->config[1], vlp + ULPOSC_CON1);
	writel(clock->config[2], vlp + ULPOSC_CON2);
	ret = oscillator(true);
	if (ret)
		return ret;
	trim_set(vlp, 0, 0x7f, 64);
	coarse = trim_search(vlp, 7, 3, 2);
	if (coarse < 0)
		goto fail;
	fine = trim_search(vlp, 0, 0x7f, 127);
	if (fine < 0)
		goto fail;
	sample = measure(vlp);
	if (sample <= OSC_TARGET * 960 / 1000 || sample >= OSC_TARGET * 1040 / 1000)
		goto fail;
	clock->trim = (coarse << 7) | fine;
	pr_debug("titan_scp: ULPOSC %d MHz trim %#x\n", sample * 26 / 512, clock->trim);
	ret = oscillator(false);
	if (ret)
		return ret;
	return titan_scp_smc(0xc2000232, 5, 0);
fail:
	oscillator(false);
	return -ERANGE;
}

int titan_scp_clock_init(struct titan_scp_clock *clock, struct device_node *scp)
{
	struct device_node *node __free(device_node) = of_parse_phandle(scp, "ulposc-clksys", 0);
	struct resource res;
	u32 target;

	if (!node || of_address_to_resource(node, 0, &res) || res.start != 0x1c012000 ||
	    resource_size(&res) != 0x1000 || METER_CON1 + sizeof(u32) > resource_size(&res) ||
	    of_property_match_string(scp, "ulposc-cali-ver", "v2") ||
	    of_property_read_u32(scp, "ulposc-cali-target", &target) || target != 800 ||
	    of_property_read_u32_array(scp, "ulposc-cali-config", clock->config, 3) ||
	    clock->config[0] != 0x41692c0 || clock->config[1] != 0x2400 ||
	    clock->config[2] != 0xc)
		return -EINVAL;
	clock->parent = of_clk_get_by_name(scp, "clk_pll_0");
	if (IS_ERR(clock->parent))
		return PTR_ERR(clock->parent);
	if (clk_get_rate(clock->parent) != 26000000)
		return -ERANGE;
	clock->vlp = of_iomap(node, 0);
	if (!clock->vlp)
		return -ENOMEM;
	return calibrate(clock);
}

int titan_scp_clock_enable(struct titan_scp_clock *clock)
{
	void __iomem *vlp = clock->vlp;
	int ret = clk_prepare_enable(clock->parent);

	if (ret)
		return ret;
	writel(SCP_GATE, vlp + VLP_CLEAR);
	if (readl(vlp + VLP_MUX) & SCP_PARENT) {
		writel(SCP_PARENT, vlp + VLP_CLEAR);
		writel(0, vlp + VLP_SET);
		writel(BIT(0), vlp + VLP_UPDATE);
	}
	if (readl(vlp + VLP_MUX) & (SCP_GATE | SCP_PARENT)) {
		titan_scp_clock_disable(clock);
		return -EIO;
	}
	return 0;
}

void titan_scp_clock_disable(struct titan_scp_clock *clock)
{
	writel(SCP_GATE, clock->vlp + VLP_SET);
	clk_disable_unprepare(clock->parent);
}
