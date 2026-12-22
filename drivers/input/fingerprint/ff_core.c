/*
 *
 * FocalTech FingerPrint driver.
 *
 * Copyright (c) 2017-2022, FocalTech Systems, Ltd., all rights reserved.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

/*****************************************************************************
* Included header files
*****************************************************************************/
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_gpio.h>
#include <linux/of_irq.h>
#include <linux/printk.h>
#include <linux/signal.h>
#include <linux/init.h>
#include <linux/poll.h>
#include <linux/bug.h>
#include <linux/types.h>
#include <linux/param.h>
#include <linux/errno.h>
#include <linux/workqueue.h>
#include <linux/interrupt.h>
#include <linux/mm.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/delay.h>
#ifdef CONFIG_COMPAT
#include <linux/compat.h>
#endif

#include "ff_core.h"
#include "ff_spi.h"

/*****************************************************************************
* Private constant and macro definitions using #define
*****************************************************************************/
/* Define the driver version string. */
#define FF_DRV_VERSION "V3.2.0-20230225"

/* Define the driver name. */
#define FF_DRV_NAME "focaltech_fp"
#define FF_WAKELOCK_TIMEOUT 2000

/*power voltage range*/
#define FF_VTG_MIN_UV 2800000
#define FF_VTG_MAX_UV 3300000

/*****************************************************************************
* Static variable or functions
*****************************************************************************/
/*****************************************************************************
* Global variable or extern global variabls/functions
*****************************************************************************/
ff_context_t *g_ff_ctx;
/*****************************************************************************
* Static function prototypes
*****************************************************************************/
static int ff_init_pins(ff_context_t *ff_ctx);
static int ff_init_power(ff_context_t *ff_ctx);
static int ff_register_irq(ff_context_t *ff_ctx);
static void ff_unprobe(ff_context_t *ff_ctx);

/*disable/enable irq*/
static int ff_set_irq(ff_context_t *ff_ctx, bool enable)
{
	if (ff_ctx->irq_num <= 0 || !ff_ctx->b_driver_inited)
		return -EINVAL;

	if (!ff_ctx->b_irq_enabled && enable) {
		enable_irq(ff_ctx->irq_num);
		ff_ctx->b_irq_enabled = true;
	} else if (ff_ctx->b_irq_enabled && !enable) {
		disable_irq(ff_ctx->irq_num);
		ff_ctx->b_irq_enabled = false;
	}

	return 0;
}

/*reset device*/
static int ff_set_reset(ff_context_t *ff_ctx, bool high)
{
	int ret = 0;

	if (!ff_ctx->b_driver_inited)
		return -EINVAL;

	if (ff_ctx->b_use_pinctrl && ff_ctx->pinctrl) {
		if (high && ff_ctx->pins_reset_high)
			ret = pinctrl_select_state(ff_ctx->pinctrl,
						   ff_ctx->pins_reset_high);
		else if (!high && ff_ctx->pins_reset_low)
			ret = pinctrl_select_state(ff_ctx->pinctrl,
						   ff_ctx->pins_reset_low);
	}

	if (!ff_ctx->b_use_pinctrl && gpio_is_valid(ff_ctx->reset_gpio)) {
		ret = gpio_direction_output(ff_ctx->reset_gpio, high);
	}

	if (ret < 0)
		dev_err(&ff_ctx->pdev->dev, "reset device fails\n");
	return ret;
}

static int ff_power_on(ff_context_t *ff_ctx, bool on)
{
	int ret = 0;

	if (!ff_ctx->b_driver_inited)
		return -EINVAL;

	if (ff_ctx->b_power_always_on) {
		return 0;
	}

	if (ff_ctx->b_power_on ^ on) {
		if (ff_ctx->b_use_regulator && ff_ctx->ff_vdd) {
			if (on)
				ret = regulator_enable(ff_ctx->ff_vdd);
			else
				ret = regulator_disable(ff_ctx->ff_vdd);
		}

		if (!ff_ctx->b_use_regulator) {
			if (ff_ctx->b_use_pinctrl && ff_ctx->pinctrl) {
				if (on && ff_ctx->pins_power_high)
					ret = pinctrl_select_state(
						ff_ctx->pinctrl,
						ff_ctx->pins_power_high);
				else if (!on && ff_ctx->pins_power_low)
					ret = pinctrl_select_state(
						ff_ctx->pinctrl,
						ff_ctx->pins_power_low);
			}

			if (!ff_ctx->b_use_pinctrl &&
			    gpio_is_valid(ff_ctx->vdd_gpio)) {
				ret = gpio_direction_output(ff_ctx->vdd_gpio,
							    on);
			}
		}

		if (ret < 0)
			dev_err(&ff_ctx->pdev->dev,
				"set power to %d failed,ret=%d\n", on, ret);
		else
			ff_ctx->b_power_on = on;
	}

	return ret;
}

static int ff_ctl_init_driver(ff_context_t *ff_ctx)
{
	int ret = 0;

	if (ff_ctx->b_driver_inited)
		return -EINVAL;

	ret = ff_init_pins(ff_ctx);
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev, "init gpio pins fails,ret=%d\n",
			ret);
		return ret;
	}

	ret = ff_init_power(ff_ctx);
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev, "init power fails,ret=%d\n", ret);
		goto err_init_power;
	}

	ret = ff_register_irq(ff_ctx);
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev, "register ff irq fails,ret=%d\n",
			ret);
		goto err_request_irq;
	}

	ff_ctx->b_driver_inited = true;
	return 0;

err_request_irq:
	if (!ff_ctx->b_power_always_on) {
		if (ff_ctx->b_use_regulator && ff_ctx->ff_vdd)
			regulator_put(ff_ctx->ff_vdd);
		if (!ff_ctx->b_use_regulator && !ff_ctx->b_use_pinctrl) {
			if (gpio_is_valid(ff_ctx->vdd_gpio))
				gpio_free(ff_ctx->vdd_gpio);
		}
	}
err_init_power:
	if (ff_ctx->b_use_pinctrl && ff_ctx->pinctrl) {
		devm_pinctrl_put(ff_ctx->pinctrl);
		ff_ctx->pins_irq_as_int = NULL;
		ff_ctx->pins_reset_low = NULL;
		ff_ctx->pins_reset_high = NULL;
		ff_ctx->pins_power_low = NULL;
		ff_ctx->pins_power_high = NULL;
	} else if (!ff_ctx->b_use_pinctrl) {
		if (gpio_is_valid(ff_ctx->irq_gpio))
			gpio_free(ff_ctx->irq_gpio);
		if (gpio_is_valid(ff_ctx->reset_gpio))
			gpio_free(ff_ctx->reset_gpio);
	}

	return ret;
}

static int ff_ctl_free_driver(ff_context_t *ff_ctx)
{
	int ret = 0;

	if (!ff_ctx->b_driver_inited)
		return -EINVAL;

	/*free irq*/
	if (ff_ctx->irq_num > 0) {
		disable_irq_wake(ff_ctx->irq_num);
		free_irq(ff_ctx->irq_num, ff_ctx);
		ff_ctx->irq_num = -1;
	}

	/*free power pin*/
	if (!ff_ctx->b_power_always_on) {
		if (ff_ctx->b_power_on) {
			ff_set_reset(ff_ctx, 0);
			msleep(5);
			ff_power_on(ff_ctx, 0);
			msleep(10);
		}

		if (ff_ctx->b_use_regulator && ff_ctx->ff_vdd)
			regulator_put(ff_ctx->ff_vdd);
		if (!ff_ctx->b_use_regulator && !ff_ctx->b_use_pinctrl) {
			if (gpio_is_valid(ff_ctx->vdd_gpio))
				gpio_free(ff_ctx->vdd_gpio);
		}
	}

	/*free rst/int pins*/
	if (ff_ctx->b_use_pinctrl && ff_ctx->pinctrl) {
		devm_pinctrl_put(ff_ctx->pinctrl);
		ff_ctx->pins_irq_as_int = NULL;
		ff_ctx->pins_reset_low = NULL;
		ff_ctx->pins_reset_high = NULL;
		ff_ctx->pins_power_low = NULL;
		ff_ctx->pins_power_high = NULL;
	} else if (!ff_ctx->b_use_pinctrl) {
		if (gpio_is_valid(ff_ctx->irq_gpio))
			gpio_free(ff_ctx->irq_gpio);
		if (gpio_is_valid(ff_ctx->reset_gpio))
			gpio_free(ff_ctx->reset_gpio);
	}

	ff_ctx->b_driver_inited = false;
	return ret;
}

static int ff_ctl_get_version(ff_context_t *ff_ctx, unsigned long arg)
{
	char version[FF_DRV_VERSION_LEN] = { 0 };

	strncpy(version, FF_DRV_VERSION, FF_DRV_VERSION_LEN);
	if (copy_to_user((void *)arg, version, FF_DRV_VERSION_LEN))
		return -EFAULT;

	return 0;
}

static int ff_ctl_acquire_wakelock(ff_context_t *ff_ctx, unsigned long arg)
{
	u32 wake_lock_ms = 0;

	if (copy_from_user(&wake_lock_ms, (u32 *)arg, sizeof(u32)))
		return -EFAULT;

	if (wake_lock_ms == 0)
		__pm_stay_awake(ff_ctx->p_ws_ctl);
	else
		__pm_wakeup_event(ff_ctx->p_ws_ctl, wake_lock_ms);

	return 0;
}

static int ff_ctl_release_wakelock(ff_context_t *ff_ctx)
{
	__pm_relax(ff_ctx->p_ws_ctl);
	return 0;
}

static long ff_ctl_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	int ret = 0;
	ff_context_t *ff_ctx = filp->private_data;

	switch (cmd) {
	case FF_IOC_GET_EVENT_INFO:
		ret = __put_user(ff_ctx->poll_event, (int __user *)arg);
		ff_ctx->poll_event = FF_POLLEVT_NONE;
		break;
	case FF_IOC_INIT_DRIVER:
		if (ff_ctx->b_driver_inited) {
			ret = ff_ctl_free_driver(ff_ctx);
			if (ret < 0) {
				dev_err(&ff_ctx->pdev->dev,
					"free driver fails\n");
				return ret;
			}
		}
		ret = ff_ctl_init_driver(ff_ctx);
		break;
	case FF_IOC_FREE_DRIVER:
		if (ff_ctx->b_driver_inited)
			ret = ff_ctl_free_driver(ff_ctx);
		break;
	case FF_IOC_RESET_DEVICE:
		ret = ff_set_reset(ff_ctx, 0);
		msleep(10);
		ret = ff_set_reset(ff_ctx, 1);
		break;
	case FF_IOC_RESET_DEVICE_HL:
		ret = ff_set_reset(ff_ctx, !!arg);
		break;
	case FF_IOC_ENABLE_IRQ:
		ret = ff_set_irq(ff_ctx, 1);
		break;
	case FF_IOC_DISABLE_IRQ:
		ret = ff_set_irq(ff_ctx, 0);
		break;
	case FF_IOC_ENABLE_SPI_CLK:
	case FF_IOC_DISABLE_SPI_CLK:
		return -EOPNOTSUPP;
	case FF_IOC_ENABLE_POWER:
		ret = ff_power_on(ff_ctx, 1);
		break;
	case FF_IOC_DISABLE_POWER:
		ret = ff_power_on(ff_ctx, 0);
		break;
	case FF_IOC_GET_VERSION:
		ret = ff_ctl_get_version(ff_ctx, arg);
		break;
	case FF_IOC_WAKELOCK_ACQUIRE:
		ret = ff_ctl_acquire_wakelock(ff_ctx, arg);
		break;
	case FF_IOC_WAKELOCK_RELEASE:
		ret = ff_ctl_release_wakelock(ff_ctx);
		break;
	case FF_IOC_GET_FEATURE:
		ret = copy_to_user((ff_feature_t __user *)arg, &ff_ctx->feature,
				   sizeof(ff_feature_t));
		break;
	case FF_IOC_GET_EVENT_TYPE:
		ret = __put_user(ff_ctx->event_type, (int __user *)arg);
		break;
	case FF_IOC_SET_EVENT_TYPE:
		ret = __get_user(ff_ctx->event_type, (int __user *)arg);
		break;
	default:
		ret = (-EINVAL);
		break;
	}

	return ret;
}

static unsigned int ff_ctl_poll(struct file *filp,
				struct poll_table_struct *wait)
{
	unsigned int mask = 0;
	ff_context_t *ff_ctx = filp->private_data;

	poll_wait(filp, &ff_ctx->wait_queue_head, wait);
	if (ff_ctx->poll_event != FF_POLLEVT_NONE)
		mask |= POLLIN | POLLRDNORM;
	return mask;
}

static int ff_ctl_open(struct inode *inode, struct file *filp)
{
	ff_context_t *ff_ctx =
		container_of(inode->i_cdev, ff_context_t, ff_cdev);
	/*Don't allow open device while b_ff_probe is 0*/
	if (!ff_ctx || !ff_ctx->b_ff_probe) {
		dev_err(&ff_ctx->pdev->dev, "ff_ctx is null/probe(%d) fails\n",
			ff_ctx->b_ff_probe);
		return -EINVAL;
	}
	filp->private_data = ff_ctx;
	return 0;
}

#ifdef CONFIG_COMPAT
static long ff_ctl_compat_ioctl(struct file *filp, unsigned int cmd,
				unsigned long arg)
{
	int err = 0;

	err = ff_ctl_ioctl(filp, cmd, (unsigned long)compat_ptr(arg));

	return err;
}
#endif
///////////////////////////////////////////////////////////////////////////////

static struct file_operations ff_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ff_ctl_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = ff_ctl_compat_ioctl,
#endif
	.poll = ff_ctl_poll,
	.open = ff_ctl_open,
};

int fts_power_sequence(bool power_on)
{
	ff_context_t *ff_ctx = g_ff_ctx;

	if (power_on) {
		ff_set_reset(ff_ctx, 0);
		msleep(5);
		ff_power_on(ff_ctx, 1);
		msleep(10);
		ff_set_reset(ff_ctx, 1);
		msleep(10);
	} else {
		ff_set_reset(ff_ctx, 0);
		msleep(5);
		ff_power_on(ff_ctx, 0);
		msleep(100);
	}

	return 0;
}

int ff_init_driver(void)
{
	int ret = 0;
	ff_context_t *ff_ctx = g_ff_ctx;

	if (ff_ctx->b_driver_inited)
		return -EINVAL;

	ret = ff_init_pins(ff_ctx);
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev, "init gpio pins fails,ret=%d\n",
			ret);
		return ret;
	}

	ret = ff_init_power(ff_ctx);
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev, "init power fails,ret=%d\n", ret);
		goto err_init_power;
	}

	ff_ctx->b_driver_inited = true;
	return 0;

err_init_power:
	if (ff_ctx->b_use_pinctrl && ff_ctx->pinctrl) {
		devm_pinctrl_put(ff_ctx->pinctrl);
		ff_ctx->pins_irq_as_int = NULL;
		ff_ctx->pins_reset_low = NULL;
		ff_ctx->pins_reset_high = NULL;
		ff_ctx->pins_power_low = NULL;
		ff_ctx->pins_power_high = NULL;
	} else if (!ff_ctx->b_use_pinctrl) {
		if (gpio_is_valid(ff_ctx->irq_gpio))
			gpio_free(ff_ctx->irq_gpio);
		if (gpio_is_valid(ff_ctx->reset_gpio))
			gpio_free(ff_ctx->reset_gpio);
	}

	return ret;
}

int ff_free_driver(void)
{
	int ret = 0;
	ff_context_t *ff_ctx = g_ff_ctx;

	if (!ff_ctx->b_driver_inited)
		return -EINVAL;

	/*free power pin*/
	if (!ff_ctx->b_power_always_on) {
		if (ff_ctx->b_power_on) {
			ff_set_reset(ff_ctx, 0);
			msleep(5);
			ff_power_on(ff_ctx, 0);
			msleep(10);
		}

		if (ff_ctx->b_use_regulator && ff_ctx->ff_vdd)
			regulator_put(ff_ctx->ff_vdd);
		if (!ff_ctx->b_use_regulator && !ff_ctx->b_use_pinctrl) {
			if (gpio_is_valid(ff_ctx->vdd_gpio))
				gpio_free(ff_ctx->vdd_gpio);
		}
	}

	/*free rst/int pins*/
	if (ff_ctx->b_use_pinctrl && ff_ctx->pinctrl) {
		devm_pinctrl_put(ff_ctx->pinctrl);
		ff_ctx->pins_irq_as_int = NULL;
		ff_ctx->pins_reset_low = NULL;
		ff_ctx->pins_reset_high = NULL;
		ff_ctx->pins_power_low = NULL;
		ff_ctx->pins_power_high = NULL;
	} else if (!ff_ctx->b_use_pinctrl) {
		if (gpio_is_valid(ff_ctx->irq_gpio))
			gpio_free(ff_ctx->irq_gpio);
		if (gpio_is_valid(ff_ctx->reset_gpio))
			gpio_free(ff_ctx->reset_gpio);
	}

	ff_ctx->b_driver_inited = false;
	return ret;
}

/* ff_reset interface */
static ssize_t ff_reset_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	ssize_t count = 0;
	struct platform_device *pdev = to_platform_device(dev);
	ff_context_t *ff_ctx = platform_get_drvdata(pdev);

	if (ff_ctx && ff_ctx->b_driver_inited) {
		ff_set_reset(ff_ctx, 0);
		msleep(10);
		ff_set_reset(ff_ctx, 1);
		count = snprintf(buf, PAGE_SIZE,
				 "fingerprint device has been reset\n");
	}
	return count;
}

static ssize_t ff_reset_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct platform_device *pdev = to_platform_device(dev);
	ff_context_t *ff_ctx = platform_get_drvdata(pdev);

	if (buf[0] == '1') {
		ff_set_reset(ff_ctx, 1);
	} else if (buf[0] == '0') {
		ff_set_reset(ff_ctx, 0);
	}
	return count;
}

/* ff_irq interface */
static ssize_t ff_irq_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	ssize_t count = 0;
	struct platform_device *pdev = to_platform_device(dev);
	ff_context_t *ff_ctx = platform_get_drvdata(pdev);

	if (ff_ctx && (ff_ctx->irq_num > 0) && ff_ctx->b_driver_inited) {
		struct irq_desc *desc = irq_to_desc(ff_ctx->irq_num);
		count = snprintf(buf, PAGE_SIZE, "irq_depth:%d\n", desc->depth);
	}
	return count;
}

static ssize_t ff_irq_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct platform_device *pdev = to_platform_device(dev);
	ff_context_t *ff_ctx = platform_get_drvdata(pdev);

	if (buf[0] == '1') {
		ff_set_irq(ff_ctx, 1);
	} else if (buf[0] == '0') {
		ff_set_irq(ff_ctx, 0);
	}
	return count;
}

/* ff_info interface */
static ssize_t ff_info_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	ssize_t count = 0;
	struct platform_device *pdev = to_platform_device(dev);
	ff_context_t *ff_ctx = platform_get_drvdata(pdev);

	if (ff_ctx) {
		count += snprintf(buf + count, PAGE_SIZE,
				  "gpio,reset:%d,int:%d-%d,power:%d\n",
				  ff_ctx->reset_gpio, ff_ctx->irq_gpio,
				  ff_ctx->irq_num, ff_ctx->vdd_gpio);
		count += snprintf(
			buf + count, PAGE_SIZE,
			"power_always_on:%d,use_regulator:%d,use_pinctrl:%d\n",
			ff_ctx->b_power_always_on, ff_ctx->b_use_regulator,
			ff_ctx->b_use_pinctrl);
		count += snprintf(buf + count, PAGE_SIZE,
				  "read_chip:%d,ree:%d,screen on/off:%d\n",
				  ff_ctx->b_read_chipid, ff_ctx->b_ree,
				  ff_ctx->b_screen_onoff_event);

		count += snprintf(buf + count, PAGE_SIZE,
				  "driver_init:%d,power_on:%d,irq_en:%d\n",
				  ff_ctx->b_driver_inited, ff_ctx->b_power_on,
				  ff_ctx->b_irq_enabled);

		count += snprintf(buf + count, PAGE_SIZE,
				  "spiclk_support:%d,spiclk_enabled:%d\n",
				  ff_ctx->b_spiclk, ff_ctx->b_spiclk_enabled);

		count += snprintf(buf + count, PAGE_SIZE,
				  "gesture_en:0,0-0-0-0\n");

		count += snprintf(buf + count, PAGE_SIZE, "chid id:0x%x\n",
				  ff_ctx->chip_id);
	}
	return count;
}

static ssize_t ff_info_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct platform_device *pdev = to_platform_device(dev);
	ff_context_t *ff_ctx = platform_get_drvdata(pdev);

	if (buf[0] == '1') {
		ff_ctl_init_driver(ff_ctx);
	} else if (buf[0] == '0') {
		ff_ctl_free_driver(ff_ctx);
	}
	return count;
}

static DEVICE_ATTR(ff_reset, S_IRUGO | S_IWUSR, ff_reset_show, ff_reset_store);
static DEVICE_ATTR(ff_irq, S_IRUGO | S_IWUSR, ff_irq_show, ff_irq_store);
static DEVICE_ATTR(ff_info, S_IRUGO | S_IWUSR, ff_info_show, ff_info_store);
&dev_attr_ff_reset.attr, &dev_attr_ff_irq.attr, &dev_attr_ff_info.attr, NULL
}
;
static struct attribute_group ff_attrs_group = { .attrs = ff_attrs };

static void ff_work_device_event(struct work_struct *ws)
{
	ff_context_t *ff_ctx = container_of(ws, ff_context_t, event_work);
	char *uevent_env[2] = { "FF_INTERRUPT", NULL };

	/* System should keep wakeup for 2 seconds at least. */
	__pm_wakeup_event(ff_ctx->p_ws, jiffies_to_msecs(FF_WAKELOCK_TIMEOUT));

	if (ff_ctx->event_type == FF_EVENT_POLL) {
		ff_ctx->poll_event |= FF_POLLEVT_INTERRUPT;
		wake_up_interruptible(&ff_ctx->wait_queue_head);
	} else if (ff_ctx->event_type == FF_EVENT_NETLINK) {
		kobject_uevent_env(&ff_ctx->fp_dev->kobj, KOBJ_CHANGE,
				   uevent_env);
	} else
		dev_err(&ff_ctx->pdev->dev, "unknowed event type:%d\n",
			ff_ctx->event_type);
}

static irqreturn_t ff_irq_handler(int irq, void *dev_id)
{
	ff_context_t *ff_ctx = (ff_context_t *)dev_id;

	if (ff_ctx && (likely(irq == ff_ctx->irq_num))) {
		schedule_work(&ff_ctx->event_work);
	}

	return IRQ_HANDLED;
}

static void ff_parse_dt(struct device *dev, ff_context_t *ff_ctx)
{
	struct device_node *np = dev->of_node;

	/*check if power is always on*/
	ff_ctx->b_power_always_on =
		of_property_read_bool(np, "focaltech_fp,power-always-on");

	/*check if power regulator is used*/
	ff_ctx->b_use_regulator =
		of_property_read_bool(np, "focaltech_fp,use-regulator");

	/*check if pinctrl(irq and reset) is used*/
	ff_ctx->b_use_pinctrl =
		of_property_read_bool(np, "focaltech_fp,use-pinctrl");

	/*check if need read chip id*/
	ff_ctx->b_read_chipid =
		of_property_read_bool(np, "focaltech_fp,read-chip");

	/*check gpios*/
	ff_ctx->reset_gpio =
		of_get_named_gpio(np, "focaltech_fp,reset-gpio", 0);
	ff_ctx->irq_gpio = of_get_named_gpio(np, "focaltech_fp,irq-gpio", 0);
	ff_ctx->vdd_gpio = of_get_named_gpio(np, "focaltech_fp,vdd-gpio", 0);
}

static int ff_init_pins(ff_context_t *ff_ctx)
{
	int ret = 0;

	/*get pinctrl from DTS*/
	ff_ctx->pinctrl = devm_pinctrl_get(&ff_ctx->pdev->dev);
	if (IS_ERR_OR_NULL(ff_ctx->pinctrl)) {
		ret = PTR_ERR(ff_ctx->pinctrl);
		dev_err(&ff_ctx->pdev->dev,
			"Failed to get pinctrl, please check dts,ret=%d\n",
			ret);
		return ret;
	}

	ff_ctx->pins_spi_mode =
		pinctrl_lookup_state(ff_ctx->pinctrl, "fp_spi_mode");
	if (IS_ERR_OR_NULL(ff_ctx->pins_spi_mode)) {
		ret = PTR_ERR(ff_ctx->pins_spi_mode);
		dev_err(&ff_ctx->pdev->dev, "fp_spi_mode not found,ret=%d\n",
			ret);
		devm_pinctrl_put(ff_ctx->pinctrl);
		return ret;
	}

	/*set irq to INT mode as default*/
	ret = pinctrl_select_state(ff_ctx->pinctrl, ff_ctx->pins_spi_mode);
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev,
			"pinctrl_select_state:pins_spi_mode fails\n");
		devm_pinctrl_put(ff_ctx->pinctrl);
		ff_ctx->pins_reset_low = NULL;
		ff_ctx->pins_reset_high = NULL;
		ff_ctx->pins_irq_as_int = NULL;
		ff_ctx->pins_power_low = NULL;
		ff_ctx->pins_power_high = NULL;
		ff_ctx->pins_spi_mode = NULL;
		return ret;
	} else

		/* request irq gpio */
		if (gpio_is_valid(ff_ctx->irq_gpio)) {
			ret = gpio_request(ff_ctx->irq_gpio, "ff_irq_gpio");
			if (ret < 0) {
				dev_err(&ff_ctx->pdev->dev,
					"irq gpio request failed\n");
				return ret;
			}

			ret = gpio_direction_input(ff_ctx->irq_gpio);
			if (ret < 0) {
				dev_err(&ff_ctx->pdev->dev,
					"set_direction for irq gpio failed\n");
				gpio_free(ff_ctx->irq_gpio);
				return ret;
			}
		}

	/* request reset gpio */
	if (gpio_is_valid(ff_ctx->reset_gpio)) {
		ret = gpio_request(ff_ctx->reset_gpio, "ff_reset_gpio");
		if (ret) {
			dev_err(&ff_ctx->pdev->dev,
				"reset gpio request failed\n");
			if (gpio_is_valid(ff_ctx->irq_gpio))
				gpio_free(ff_ctx->irq_gpio);
			return ret;
		}

		ret = gpio_direction_output(ff_ctx->reset_gpio, 0);
		if (ret < 0) {
			dev_err(&ff_ctx->pdev->dev,
				"set_direction for reset gpio failed\n");
			if (gpio_is_valid(ff_ctx->irq_gpio))
				gpio_free(ff_ctx->irq_gpio);
			gpio_free(ff_ctx->reset_gpio);
			return ret;
		}
	}

	return 0;
}

static int ff_init_power(ff_context_t *ff_ctx)
{
	int ret = 0;

	if (ff_ctx->b_power_always_on) {
		return 0;
	}

	if (ff_ctx->b_use_regulator) {
		/*get regulator*/
		ff_ctx->ff_vdd = regulator_get(&ff_ctx->pdev->dev, "ff_vdd");
		if (IS_ERR_OR_NULL(ff_ctx->ff_vdd)) {
			ret = PTR_ERR(ff_ctx->ff_vdd);
			dev_err(&ff_ctx->pdev->dev,
				"get ff vdd regulator failed,ret=%d\n", ret);
			return ret;
		}

		if (regulator_count_voltages(ff_ctx->ff_vdd) > 0) {
			ret = regulator_set_voltage(
				ff_ctx->ff_vdd, FF_VTG_MIN_UV, FF_VTG_MAX_UV);
			if (ret) {
				regulator_put(ff_ctx->ff_vdd);
				return ret;
			}
		}
	} else if (ff_ctx->b_use_pinctrl) {
	} else {
		if (gpio_is_valid(ff_ctx->vdd_gpio)) {
			ret = gpio_request(ff_ctx->vdd_gpio, "ff_vdd_gpio");
			if (ret < 0) {
				dev_err(&ff_ctx->pdev->dev,
					"vdd gpio request failed\n");
				return ret;
			}

			ret = gpio_direction_output(ff_ctx->vdd_gpio, 0);
			if (ret < 0) {
				dev_err(&ff_ctx->pdev->dev,
					"set_direction for vdd gpio failed\n");
				gpio_free(ff_ctx->vdd_gpio);
				return ret;
			}
		}
	}

	ff_ctx->b_power_on = false;
	return 0;
}

static int ff_register_irq(ff_context_t *ff_ctx)
{
	int ret = 0;
	unsigned long irqflags = 0;
	struct device_node *np = ff_ctx->pdev->dev.of_node;

	/*get irq num*/
	ff_ctx->irq_num = gpio_to_irq(ff_ctx->irq_gpio);
	if (np && ff_ctx->b_use_pinctrl && (ff_ctx->irq_num <= 0)) {
		ff_ctx->irq_num = irq_of_parse_and_map(np, 0);
	}

	if (ff_ctx->irq_num > 0) {
		irqflags = IRQF_TRIGGER_RISING | IRQF_ONESHOT;
		ret = request_irq(ff_ctx->irq_num, ff_irq_handler, irqflags,
				  FF_DRV_NAME, ff_ctx);
		ff_ctx->b_irq_enabled = true;
		enable_irq_wake(ff_ctx->irq_num);
	} else {
		dev_err(&ff_ctx->pdev->dev, "irq_num:%d is invalid\n",
			ff_ctx->irq_num);
		ret = ff_ctx->irq_num;
	}

	return ret;
}

/*create /dev/focaltech_fp*/
static int ff_register_device(ff_context_t *ff_ctx)
{
	int ret = 0;
	dev_t ff_devno;

	ret = alloc_chrdev_region(&ff_devno, 0, 1, FF_DRV_NAME);
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev,
			"can't  get ff major number,ret=%d\n", ret);
		return ret;
	}

	cdev_init(&ff_ctx->ff_cdev, &ff_fops);
	ff_ctx->ff_cdev.owner = THIS_MODULE;
	ff_ctx->ff_cdev.ops = &ff_fops;
	ret = cdev_add(&ff_ctx->ff_cdev, ff_devno, 1);
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev, "ff cdev add fails,ret=%d\n", ret);
		unregister_chrdev_region(ff_devno, 1);
		return ret;
	}

	ff_ctx->ff_class = class_create(THIS_MODULE, FF_DRV_NAME);
	if (IS_ERR(ff_ctx->ff_class)) {
		ret = PTR_ERR(ff_ctx->ff_class);
		dev_err(&ff_ctx->pdev->dev, "create ff class fails,ret=%d\n",
			ret);
		cdev_del(&ff_ctx->ff_cdev);
		unregister_chrdev_region(ff_devno, 1);
		return ret;
	}

	ff_ctx->fp_dev = device_create(ff_ctx->ff_class, NULL, ff_devno, ff_ctx,
				       FF_DRV_NAME);
	if (IS_ERR(ff_ctx->fp_dev)) {
		ret = PTR_ERR(ff_ctx->fp_dev);
		dev_err(&ff_ctx->pdev->dev, "ff device_create failed,ret=%d\n",
			ret);
		class_destroy(ff_ctx->ff_class);
		cdev_del(&ff_ctx->ff_cdev);
		unregister_chrdev_region(ff_devno, 1);
		return ret;
	}

	return 0;
}

static int ff_probe(struct platform_device *pdev)
{
	int ret = 0;
	ff_context_t *ff_ctx = NULL;

	ff_ctx = kzalloc(sizeof(ff_context_t), GFP_KERNEL);
	if (!ff_ctx) {
		dev_err(&ff_ctx->pdev->dev, "kzalloc for ff_context_t fails\n");
		return -ENOMEM;
	}

	ff_ctx->chip_id = 0x0000;
	ff_ctx->probe_id_ret = 0;
	ff_ctx->b_screen_onoff_event = false;
	ff_ctx->b_spiclk = false;

	/*parse dts*/
	ff_parse_dt(&pdev->dev, ff_ctx);

	/*variables*/
	ff_ctx->pdev = pdev;
	ff_ctx->feature.ver = 0x0101;
	ff_ctx->feature.fbs_wakelock = true;
	ff_ctx->feature.fbs_power_const = (ff_ctx->b_power_always_on) ? true :
									false;
	ff_ctx->feature.fbs_screen_onoff =
		(ff_ctx->b_screen_onoff_event) ? true : false;
	ff_ctx->feature.fbs_pollevt = true;
	ff_ctx->feature.fbs_reset_hl = true;
	ff_ctx->feature.fbs_spiclk = (ff_ctx->b_spiclk) ? true : false;
	ff_ctx->feature.fbs_spiclk_hz = false;
	ff_ctx->poll_event = FF_POLLEVT_NONE;
	ff_ctx->event_type = FF_EVENT_NETLINK;

	/* Init the interrupt workqueue. */
	INIT_WORK(&ff_ctx->event_work, ff_work_device_event);
	init_waitqueue_head(&ff_ctx->wait_queue_head);

	/* Init the wake lock. */
	ff_ctx->p_ws = wakeup_source_register(&pdev->dev, "ff_wake_lock");
	ff_ctx->p_ws_ctl =
		wakeup_source_register(&pdev->dev, "ff_wake_lock_ctl");
	if (!ff_ctx->p_ws || !ff_ctx->p_ws_ctl) {
		dev_err(&ff_ctx->pdev->dev, "init wakeup_source fails,ret=%d\n",
			ret);
		goto err_init_ws;
	}

	ret = ff_register_device(ff_ctx);
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev,
			"register devce(focaltech_fp) fails,ret=%d\n", ret);
		goto err_register_device;
	}

	ret = sysfs_create_group(&pdev->dev.kobj, &ff_attrs_group);
	if (ret < 0)
		dev_err(&ff_ctx->pdev->dev, "sysfs_create_group fails\n");

	platform_set_drvdata(pdev, ff_ctx);
	ff_ctx->b_ff_probe = true;
	g_ff_ctx = ff_ctx;

	return 0;

err_init_ws:
err_register_device:
	wakeup_source_unregister(ff_ctx->p_ws);
	wakeup_source_unregister(ff_ctx->p_ws_ctl);
	cancel_work_sync(&ff_ctx->event_work);

	kfree(ff_ctx);
	ff_ctx = NULL;

	return ret;
}

static void ff_unprobe(ff_context_t *ff_ctx)
{
	if (ff_ctx && ff_ctx->b_ff_probe) {
		ff_ctx->b_ff_probe = false;
		if (ff_ctx->b_driver_inited)
			ff_ctl_free_driver(ff_ctx);

		sysfs_remove_group(&ff_ctx->pdev->dev.kobj, &ff_attrs_group);

		/* De-init the wake lock. */
		wakeup_source_unregister(ff_ctx->p_ws);
		wakeup_source_unregister(ff_ctx->p_ws_ctl);
		cancel_work_sync(&ff_ctx->event_work);
	}
}

static int ff_remove(struct platform_device *pdev)
{
	ff_context_t *ff_ctx = platform_get_drvdata(pdev);

	if (ff_ctx) {
		ff_unprobe(ff_ctx);

		device_destroy(ff_ctx->ff_class, ff_ctx->ff_cdev.dev);
		class_destroy(ff_ctx->ff_class);
		cdev_del(&ff_ctx->ff_cdev);
		unregister_chrdev_region(ff_ctx->ff_cdev.dev, 1);

		platform_set_drvdata(pdev, NULL);
		kfree(ff_ctx);
		ff_ctx = NULL;
	}
	return 0;
}

static const struct of_device_id ff_dt_match[] = {
	{
		.compatible = "focaltech,fp",
	},
	{},
};
MODULE_DEVICE_TABLE(of, ff_dt_match);

static struct platform_driver ff_driver = {
    .driver = {
        .name = FF_DRV_NAME,
        .owner = THIS_MODULE,
        .of_match_table = of_match_ptr(ff_dt_match),
    },
    .probe = ff_probe,
    .remove = ff_remove,
};

static int __init ff_driver_init(void)
{
	int ret = 0;
	ret = platform_driver_register(&ff_driver);
	if (ret < 0) {
		dev_err(&ff_ctx->pdev->dev,
			"ff platform driver init failed!\n");
		return ret;
	}

	return ret;
}

static void __exit ff_driver_exit(void)
{
	platform_driver_unregister(&ff_driver);
}

module_init(ff_driver_init);
module_exit(ff_driver_exit);

MODULE_AUTHOR("FocalTech Fingerprint Department");
MODULE_DESCRIPTION("FocalTech Fingerprint Driver");
MODULE_LICENSE("GPL v2");
