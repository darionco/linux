// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech fingerprint reader control
 *
 * The TEE owns the SPI bus and everything that is read from the sensor. This
 * driver only switches the sensor's supply and reset line and passes its
 * interrupt on to user space.
 *
 * Copyright (c) 2017-2022, FocalTech Systems, Ltd., all rights reserved.
 */

#include <linux/cdev.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/tee_fp.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "ff_core.h"

#define FF_DRV_VERSION "V3.2.0-20230225"
#define FF_DRV_NAME "focaltech_fp"
#define FF_WAKELOCK_TIMEOUT_MS 2000

#define FF_VDD_UV 3000000

#define FF_CHIP_ID 0x9399

struct ff_context {
	struct device *dev;
	struct cdev cdev;
	struct class *class;
	struct device *fp_dev;

	/* serializes opening, closing and the ioctls */
	struct mutex lock;
	unsigned int users;

	struct regulator *vdd;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_reset_high;
	struct pinctrl_state *pins_reset_low;
	struct pinctrl_state *pins_irq;
	int irq;

	/* the sensor is in use, and its interrupt requested */
	bool claimed;
	bool irq_enabled;
	bool power_on;
	u16 chip_id;

	struct work_struct event_work;
	wait_queue_head_t wait_queue;
	int event_type;
	int poll_event;

	struct wakeup_source *ws;
	struct wakeup_source *ws_ctl;
};

/* The numbers and structure sizes that existing clients use */
static_assert(FF_IOC_RESET_DEVICE_HL == 0x40046602);
static_assert(FF_IOC_GET_VERSION == 0x8001660b);
static_assert(FF_IOC_GET_FEATURE == 0x80886611);
static_assert(FF_IOC_SET_EVENT_TYPE == 0x40046612);
static_assert(FF_IOC_GET_EVENT_TYPE == 0x80046612);
static_assert(FF_IOC_GET_EVENT_INFO == 0x80046613);

static int ff_set_reset(struct ff_context *ctx, bool high)
{
	return pinctrl_select_state(ctx->pinctrl, high ? ctx->pins_reset_high :
							 ctx->pins_reset_low);
}

static int ff_set_power(struct ff_context *ctx, bool on)
{
	int ret;

	if (ctx->power_on == on)
		return 0;

	ret = on ? regulator_enable(ctx->vdd) : regulator_disable(ctx->vdd);
	if (ret) {
		dev_err(ctx->dev, "cannot switch power %s: %d\n",
			on ? "on" : "off", ret);
		return ret;
	}

	ctx->power_on = on;

	return 0;
}

static void ff_power_down(struct ff_context *ctx)
{
	ff_set_reset(ctx, false);
	msleep(5);
	ff_set_power(ctx, false);
}

static void ff_event_work(struct work_struct *work)
{
	struct ff_context *ctx =
		container_of(work, struct ff_context, event_work);
	char *envp[] = { "FF_INTERRUPT", NULL };

	/* Give user space time to react */
	__pm_wakeup_event(ctx->ws, FF_WAKELOCK_TIMEOUT_MS);

	switch (READ_ONCE(ctx->event_type)) {
	case FF_EVENT_POLL:
		xchg(&ctx->poll_event, FF_POLLEVT_INTERRUPT);
		wake_up_interruptible(&ctx->wait_queue);
		break;
	case FF_EVENT_NETLINK:
		kobject_uevent_env(&ctx->fp_dev->kobj, KOBJ_CHANGE, envp);
		break;
	}
}

static irqreturn_t ff_irq_handler(int irq, void *data)
{
	struct ff_context *ctx = data;

	schedule_work(&ctx->event_work);

	return IRQ_HANDLED;
}

static int ff_set_irq(struct ff_context *ctx, bool enable)
{
	if (ctx->irq_enabled == enable)
		return 0;

	if (enable)
		enable_irq(ctx->irq);
	else
		disable_irq(ctx->irq);

	ctx->irq_enabled = enable;

	return 0;
}

static int ff_claim(struct ff_context *ctx)
{
	int ret;

	ret = pinctrl_select_state(ctx->pinctrl, ctx->pins_irq);
	if (ret)
		return ret;

	ret = request_irq(ctx->irq, ff_irq_handler, 0, FF_DRV_NAME, ctx);
	if (ret) {
		dev_err(ctx->dev, "cannot request the interrupt: %d\n", ret);
		return ret;
	}

	ctx->irq_enabled = true;
	enable_irq_wake(ctx->irq);

	ctx->claimed = true;

	return 0;
}

static void ff_release(struct ff_context *ctx)
{
	if (!ctx->claimed)
		return;

	disable_irq_wake(ctx->irq);
	free_irq(ctx->irq, ctx);
	ctx->irq_enabled = false;

	if (ctx->power_on) {
		ff_power_down(ctx);
		msleep(10);
	}

	ctx->claimed = false;
}

static int ff_get_version(void __user *argp)
{
	char version[FF_DRV_VERSION_LEN] = FF_DRV_VERSION;

	return copy_to_user(argp, version, sizeof(version)) ? -EFAULT : 0;
}

static int ff_get_feature(void __user *argp)
{
	struct ff_feature feature = {
		.ver = 0x0101,
		.flags = FF_FEATURE_WAKELOCK | FF_FEATURE_POLLEVT |
			 FF_FEATURE_RESET_HL,
	};

	return copy_to_user(argp, &feature, sizeof(feature)) ? -EFAULT : 0;
}

static int ff_acquire_wakelock(struct ff_context *ctx, u32 __user *argp)
{
	u32 ms;

	if (get_user(ms, argp))
		return -EFAULT;

	if (ms)
		__pm_wakeup_event(ctx->ws_ctl, ms);
	else
		__pm_stay_awake(ctx->ws_ctl);

	return 0;
}

static int ff_reset(struct ff_context *ctx)
{
	int ret;

	ret = ff_set_reset(ctx, false);
	if (ret)
		return ret;

	msleep(10);

	return ff_set_reset(ctx, true);
}

static long ff_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct ff_context *ctx = filp->private_data;
	void __user *argp = (void __user *)arg;
	int __user *intp = argp;
	int value;

	guard(mutex)(&ctx->lock);

	switch (cmd) {
	case FF_IOC_INIT_DRIVER:
		ff_release(ctx);
		return ff_claim(ctx);
	case FF_IOC_FREE_DRIVER:
		ff_release(ctx);
		return 0;
	case FF_IOC_GET_EVENT_INFO:
		return put_user(xchg(&ctx->poll_event, FF_POLLEVT_NONE), intp);
	case FF_IOC_GET_EVENT_TYPE:
		return put_user(ctx->event_type, intp);
	case FF_IOC_SET_EVENT_TYPE:
		if (get_user(value, intp))
			return -EFAULT;
		WRITE_ONCE(ctx->event_type, value);
		return 0;
	case FF_IOC_GET_VERSION:
		return ff_get_version(argp);
	case FF_IOC_GET_FEATURE:
		return ff_get_feature(argp);
	case FF_IOC_WAKELOCK_ACQUIRE:
		return ff_acquire_wakelock(ctx, argp);
	case FF_IOC_WAKELOCK_RELEASE:
		__pm_relax(ctx->ws_ctl);
		return 0;
	case FF_IOC_ENABLE_SPI_CLK:
	case FF_IOC_DISABLE_SPI_CLK:
		/* The TEE takes care of that */
		return -EOPNOTSUPP;
	}

	/* The others need the sensor */
	if (!ctx->claimed)
		return -EINVAL;

	switch (cmd) {
	case FF_IOC_RESET_DEVICE:
		return ff_reset(ctx);
	case FF_IOC_RESET_DEVICE_HL:
		return ff_set_reset(ctx, arg);
	case FF_IOC_ENABLE_IRQ:
		return ff_set_irq(ctx, true);
	case FF_IOC_DISABLE_IRQ:
		return ff_set_irq(ctx, false);
	case FF_IOC_ENABLE_POWER:
		return ff_set_power(ctx, true);
	case FF_IOC_DISABLE_POWER:
		return ff_set_power(ctx, false);
	default:
		return -EINVAL;
	}
}

static __poll_t ff_poll(struct file *filp, struct poll_table_struct *wait)
{
	struct ff_context *ctx = filp->private_data;

	poll_wait(filp, &ctx->wait_queue, wait);

	return READ_ONCE(ctx->poll_event) ? EPOLLIN | EPOLLRDNORM : 0;
}

static int ff_open(struct inode *inode, struct file *filp)
{
	struct ff_context *ctx =
		container_of(inode->i_cdev, struct ff_context, cdev);

	guard(mutex)(&ctx->lock);

	ctx->users++;
	filp->private_data = ctx;

	return 0;
}

/* Leave nothing running when the last user is gone, however it ended */
static int ff_close(struct inode *inode, struct file *filp)
{
	struct ff_context *ctx = filp->private_data;

	guard(mutex)(&ctx->lock);

	if (--ctx->users)
		return 0;

	ff_release(ctx);
	cancel_work_sync(&ctx->event_work);
	WRITE_ONCE(ctx->poll_event, FF_POLLEVT_NONE);
	WRITE_ONCE(ctx->event_type, FF_EVENT_NETLINK);
	__pm_relax(ctx->ws_ctl);

	return 0;
}

static const struct file_operations ff_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ff_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.poll = ff_poll,
	.open = ff_open,
	.release = ff_close,
};

/* The vendor's format, including what is fixed here; user space parses it */
static ssize_t ff_info_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct ff_context *ctx = dev_get_drvdata(dev);

	guard(mutex)(&ctx->lock);

	return sysfs_emit(buf,
			  "gpio,reset:%d,int:%d-%d,power:%d\n"
			  "power_always_on:0,use_regulator:1,use_pinctrl:1\n"
			  "read_chip:1,ree:0,screen on/off:0\n"
			  "driver_init:%d,power_on:%d,irq_en:%d\n"
			  "spiclk_support:0,spiclk_enabled:0\n"
			  "gesture_en:0,0-0-0-0\n"
			  "chid id:0x%x\n",
			  -ENOENT, -ENOENT, ctx->irq, -ENOENT,
			  ctx->claimed, ctx->power_on, ctx->irq_enabled,
			  ctx->chip_id);
}
static DEVICE_ATTR_RO(ff_info);

static struct attribute *ff_attrs[] = {
	&dev_attr_ff_info.attr,
	NULL
};
ATTRIBUTE_GROUPS(ff);

static int ff_get_resources(struct ff_context *ctx)
{
	struct device *dev = ctx->dev;
	int ret;

	ctx->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(ctx->pinctrl))
		return dev_err_probe(dev, PTR_ERR(ctx->pinctrl), "no pins\n");

	ctx->pins_reset_high =
		pinctrl_lookup_state(ctx->pinctrl, "ff_pins_reset_high");
	ctx->pins_reset_low =
		pinctrl_lookup_state(ctx->pinctrl, "ff_pins_reset_low");
	ctx->pins_irq =
		pinctrl_lookup_state(ctx->pinctrl, "ff_pins_irq_as_int");
	if (IS_ERR(ctx->pins_reset_high) || IS_ERR(ctx->pins_reset_low) ||
	    IS_ERR(ctx->pins_irq))
		return dev_err_probe(dev, -EINVAL, "missing pin state\n");

	ctx->irq = platform_get_irq(to_platform_device(dev), 0);
	if (ctx->irq < 0)
		return ctx->irq;

	ctx->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ctx->vdd))
		return dev_err_probe(dev, PTR_ERR(ctx->vdd), "no supply\n");

	ret = regulator_set_voltage(ctx->vdd, FF_VDD_UV, FF_VDD_UV);
	if (ret)
		return dev_err_probe(dev, ret, "cannot set the voltage\n");

	return 0;
}

static int ff_identify(struct ff_context *ctx)
{
	int ret;

	ret = pinctrl_select_state(ctx->pinctrl, ctx->pins_irq);
	if (ret)
		return ret;

	ret = ff_set_reset(ctx, false);
	if (ret)
		return ret;
	msleep(5);

	ret = ff_set_power(ctx, true);
	if (ret)
		return ret;
	msleep(10);

	ret = ff_set_reset(ctx, true);
	if (!ret) {
		msleep(10);
		ret = ff_chip_read_id(&ctx->chip_id);
	}

	ff_power_down(ctx);
	msleep(100);

	if (ret)
		return dev_err_probe(ctx->dev, ret, "cannot read the chip ID\n");

	if (ctx->chip_id != FF_CHIP_ID)
		return dev_err_probe(ctx->dev, -ENODEV,
				     "unknown chip ID 0x%04x\n", ctx->chip_id);

	return 0;
}

static void ff_unregister_wakeup(void *data)
{
	struct ff_context *ctx = data;

	cancel_work_sync(&ctx->event_work);
	wakeup_source_unregister(ctx->ws_ctl);
	wakeup_source_unregister(ctx->ws);
}

/* Creates /dev/focaltech_fp */
static int ff_register_device(struct ff_context *ctx)
{
	dev_t devno;
	int ret;

	ret = alloc_chrdev_region(&devno, 0, 1, FF_DRV_NAME);
	if (ret)
		return ret;

	cdev_init(&ctx->cdev, &ff_fops);
	ctx->cdev.owner = THIS_MODULE;
	ret = cdev_add(&ctx->cdev, devno, 1);
	if (ret)
		goto err_region;

	ctx->class = class_create(FF_DRV_NAME);
	if (IS_ERR(ctx->class)) {
		ret = PTR_ERR(ctx->class);
		goto err_cdev;
	}

	ctx->fp_dev = device_create(ctx->class, NULL, devno, ctx, FF_DRV_NAME);
	if (IS_ERR(ctx->fp_dev)) {
		ret = PTR_ERR(ctx->fp_dev);
		goto err_class;
	}

	return 0;

err_class:
	class_destroy(ctx->class);
err_cdev:
	cdev_del(&ctx->cdev);
err_region:
	unregister_chrdev_region(devno, 1);
	return ret;
}

static int ff_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ff_context *ctx;
	int ret;

	/* Asked for before the sensor is powered up for nothing */
	if (!tee_spi_available())
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for the TEE\n");

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	ctx->event_type = FF_EVENT_NETLINK;
	INIT_WORK(&ctx->event_work, ff_event_work);
	init_waitqueue_head(&ctx->wait_queue);
	platform_set_drvdata(pdev, ctx);

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ret = ff_get_resources(ctx);
	if (ret)
		return ret;

	ret = ff_identify(ctx);
	if (ret)
		return ret;

	ctx->ws = wakeup_source_register(dev, "ff_wake_lock");
	ctx->ws_ctl = wakeup_source_register(dev, "ff_wake_lock_ctl");
	ret = devm_add_action_or_reset(dev, ff_unregister_wakeup, ctx);
	if (ret)
		return ret;
	if (IS_ENABLED(CONFIG_PM_SLEEP) && (!ctx->ws || !ctx->ws_ctl))
		return -ENOMEM;

	return ff_register_device(ctx);
}

static void ff_remove(struct platform_device *pdev)
{
	struct ff_context *ctx = platform_get_drvdata(pdev);
	dev_t devno = ctx->cdev.dev;

	/* The interrupt uses the device through the work item */
	ff_release(ctx);
	cancel_work_sync(&ctx->event_work);

	device_destroy(ctx->class, devno);
	class_destroy(ctx->class);
	cdev_del(&ctx->cdev);
	unregister_chrdev_region(devno, 1);
}

static const struct of_device_id ff_dt_match[] = {
	{ .compatible = "focaltech,focaltech_fp" },
	{ }
};
MODULE_DEVICE_TABLE(of, ff_dt_match);

static struct platform_driver ff_driver = {
	.driver = {
		.name = FF_DRV_NAME,
		.of_match_table = ff_dt_match,
		.dev_groups = ff_groups,
		/* An open device node refers to the context */
		.suppress_bind_attrs = true,
	},
	.probe = ff_probe,
	.remove = ff_remove,
};
module_platform_driver(ff_driver);

MODULE_AUTHOR("FocalTech Fingerprint Department");
MODULE_DESCRIPTION("FocalTech fingerprint reader control");
MODULE_LICENSE("GPL");
