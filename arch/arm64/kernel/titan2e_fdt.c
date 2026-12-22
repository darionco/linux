// SPDX-License-Identifier: GPL-2.0-only
/*
 * Choose between the device tree of the boot loader and the built-in one of
 * the Unihertz Titan 2 Elite.
 *
 * The stock boot loader of that phone always passes the Android device tree
 * from its own partitions, which describes the hardware to MediaTek's drivers
 * only. A kernel shared with other devices must leave their trees alone, so
 * the built-in tree is used for that one stock tree and when there is no
 * usable tree at all.
 */

#include <linux/cache.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/libfdt.h>
#include <linux/mm.h>
#include <linux/printk.h>
#include <linux/string.h>

#include <asm/mmu.h>
#include <asm/setup.h>

extern const char titan2e_dtb[];

/*
 * The root node of the stock tree only names the SoC ("MT6878") and the
 * design house ("agold,hw_info"), which other phones share. Its touchscreen
 * node, with the 1080x1200 pixels of the display, tells the Elite apart; the
 * Titan 2 has a different controller.
 */
static bool __init titan2e_is_stock_fdt(const void *fdt)
{
	static const __be32 coords[] __initconst = {
		cpu_to_be32(0), cpu_to_be32(0),
		cpu_to_be32(1080), cpu_to_be32(1200),
	};
	const void *prop;
	int node, len;

	if (fdt_node_check_compatible(fdt, 0, "agold,hw_info"))
		return false;

	node = fdt_node_offset_by_compatible(fdt, 0, "focaltech,fts");
	if (node < 0)
		return false;

	prop = fdt_getprop(fdt, node, "focaltech,display-coords", &len);

	return prop && len == sizeof(coords) && !memcmp(prop, coords, len);
}

/**
 * titan2e_builtin_fdt - get the built-in device tree if it is to be used
 * @dt_phys: physical address the boot loader passed
 *
 * Needs the early fixmap. It leaves the tree of the boot loader mapped at
 * FIX_FDT, where nothing else may be mapped afterwards. The built-in tree
 * does not need that, it is part of the kernel image.
 *
 * Return: the built-in tree, or NULL to use the one of the boot loader.
 */
void *__init titan2e_builtin_fdt(phys_addr_t dt_phys)
{
	const char *reason = "the boot loader passed the stock Android one";
	int size = 0;
	void *fdt;

	/* Checks the address, the magic number and the size */
	fdt = fixmap_remap_fdt(dt_phys, &size, PAGE_KERNEL);
	if (!fdt || fdt_check_header(fdt)) {
		reason = "the boot loader passed no valid one";
	} else if (!titan2e_is_stock_fdt(fdt)) {
		pr_info("Device tree: using the one from the boot loader\n");
		return NULL;
	}

	pr_info("Device tree: using the built-in one of the Titan 2 Elite, %s (at %pa, %d bytes)\n",
		reason, &dt_phys, size);

	return (void *)titan2e_dtb;
}
