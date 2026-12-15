// SPDX-License-Identifier: GPL-2.0
/*
 * Hynitron CST76xx keyboard trackpad (as on the Unihertz Titan 2 Elite).
 *
 * The controller takes 4-byte big-endian commands. After a reset it is
 * woken and put in normal mode; each touch interrupt is answered by reading
 * the report and acknowledging it. A report is a 4-byte header (sum16 of the
 * point bytes seeded with 0x55, 0xff, fingers in the low nibble and keys in
 * the high nibble of byte 3) followed by 5 bytes per point: x low, y low, an
 * unused byte, x/y high nibbles, and id (low nibble) with event (high
 * nibble, zero when lifted). The controller does not always report a lift,
 * so touches are released when the interrupts stop.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define CST76XX_CMD_WAKE		0xd0000400
#define CST76XX_CMD_MODE_DEBUG		0xd0000000
#define CST76XX_CMD_MODE_NORMAL		0xd0000100
#define CST76XX_CMD_MODE_STATUS		0xd02f0000
#define CST76XX_CMD_REPORT		0xd0070000
#define CST76XX_CMD_REPORT_ACK		0xd00002ab

#define CST76XX_HEADER_LEN		4
#define CST76XX_POINT_LEN		5
#define CST76XX_MAX_POINTS		10
#define CST76XX_REPORT_VALID		0xff
#define CST76XX_CHECKSUM_SEED		0x55

#define CST76XX_MAX_X			1079
#define CST76XX_MAX_Y			599
#define CST76XX_RESOLUTION		17
#define CST76XX_MAX_SLOTS		2
#define CST76XX_RELEASE_MS		250

struct cst76xx {
	struct i2c_client *client;
	struct input_dev *input;
	struct gpio_desc *power_gpio;
	struct gpio_desc *reset_gpio;
	struct delayed_work release;
	bool touching;
};

static int cst76xx_command(struct cst76xx *ts, u32 command)
{
	u8 buf[4];
	int ret;

	put_unaligned_be32(command, buf);
	ret = i2c_master_send(ts->client, buf, sizeof(buf));
	if (ret == sizeof(buf))
		return 0;
	return ret < 0 ? ret : -EIO;
}

static int cst76xx_read(struct cst76xx *ts, u32 command, u8 *buf, int len)
{
	u8 cmd[4];
	struct i2c_msg msgs[] = {
		{ .addr = ts->client->addr, .len = sizeof(cmd), .buf = cmd },
		{ .addr = ts->client->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};
	int ret;

	put_unaligned_be32(command, cmd);
	ret = i2c_transfer(ts->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret == ARRAY_SIZE(msgs))
		return 0;
	return ret < 0 ? ret : -EIO;
}

static int cst76xx_set_mode(struct cst76xx *ts, u32 command, u16 expected)
{
	u8 status[4];
	int attempt, ret = -EIO;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = cst76xx_command(ts, command);
		if (ret)
			continue;
		ret = cst76xx_read(ts, CST76XX_CMD_MODE_STATUS, status, sizeof(status));
		if (!ret && get_unaligned_be16(&status[2]) == expected)
			return 0;
		ret = -EIO;
	}

	return ret;
}

static int cst76xx_start(struct cst76xx *ts)
{
	struct device *dev = &ts->client->dev;
	int attempt, ret;

	gpiod_set_value_cansleep(ts->power_gpio, 1);
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	msleep(20);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(100);

	for (attempt = 0; attempt < 10; attempt++) {
		ret = cst76xx_command(ts, CST76XX_CMD_WAKE);
		if (!ret)
			ret = cst76xx_command(ts, CST76XX_CMD_WAKE);
		if (!ret)
			break;
		usleep_range(10000, 11000);
	}
	if (ret)
		return dev_err_probe(dev, ret, "controller does not respond\n");

	ret = cst76xx_set_mode(ts, CST76XX_CMD_MODE_DEBUG, 0x0000);
	if (!ret)
		ret = cst76xx_set_mode(ts, CST76XX_CMD_MODE_NORMAL, 0x0100);
	if (ret)
		return dev_err_probe(dev, ret, "controller did not enter normal mode\n");

	return 0;
}

static void cst76xx_stop(struct cst76xx *ts)
{
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	gpiod_set_value_cansleep(ts->power_gpio, 0);
}

static void cst76xx_report_points(struct cst76xx *ts, const u8 *points, int fingers)
{
	struct input_dev *input = ts->input;
	int slot, reported = 0;

	for (slot = 0; slot < fingers && reported < CST76XX_MAX_SLOTS; slot++) {
		const u8 *p = points + slot * CST76XX_POINT_LEN;
		bool down = p[4] >> 4;

		if (!down)
			continue;

		input_mt_slot(input, reported);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		input_report_abs(input, ABS_MT_POSITION_X, p[0] | (p[3] & 0x0f) << 8);
		input_report_abs(input, ABS_MT_POSITION_Y, p[1] | (p[3] & 0xf0) << 4);
		reported++;
	}

	input_mt_sync_frame(input);
	input_sync(input);
	ts->touching = reported > 0;
}

static void cst76xx_release_work(struct work_struct *work)
{
	struct cst76xx *ts = container_of(to_delayed_work(work), struct cst76xx, release);

	if (!ts->touching)
		return;

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	ts->touching = false;
}

static irqreturn_t cst76xx_irq(int irq, void *data)
{
	struct cst76xx *ts = data;
	u8 buf[CST76XX_HEADER_LEN + CST76XX_MAX_POINTS * CST76XX_POINT_LEN];
	int fingers, keys, count, i;
	u16 sum = CST76XX_CHECKSUM_SEED;

	cancel_delayed_work(&ts->release);

	if (cst76xx_read(ts, CST76XX_CMD_REPORT, buf, CST76XX_HEADER_LEN + CST76XX_POINT_LEN))
		goto ack;

	fingers = buf[3] & 0x0f;
	keys = buf[3] >> 4;
	count = fingers + keys;
	if (buf[2] != CST76XX_REPORT_VALID || count > CST76XX_MAX_POINTS)
		goto ack;

	if (count == 0) {
		cst76xx_report_points(ts, NULL, 0);
		goto ack;
	}

	if (count > 1 &&
	    i2c_master_recv(ts->client, buf + CST76XX_HEADER_LEN + CST76XX_POINT_LEN,
			    (count - 1) * CST76XX_POINT_LEN) < 0)
		goto ack;

	for (i = 0; i < count * CST76XX_POINT_LEN; i++)
		sum += buf[CST76XX_HEADER_LEN + i];
	if (sum != get_unaligned_le16(buf))
		goto ack;

	cst76xx_report_points(ts, buf + CST76XX_HEADER_LEN + keys * CST76XX_POINT_LEN, fingers);

ack:
	cst76xx_command(ts, CST76XX_CMD_REPORT_ACK);
	if (ts->touching)
		schedule_delayed_work(&ts->release, msecs_to_jiffies(CST76XX_RELEASE_MS));

	return IRQ_HANDLED;
}

static int cst76xx_open(struct input_dev *input)
{
	struct cst76xx *ts = input_get_drvdata(input);

	enable_irq(ts->client->irq);
	return 0;
}

static void cst76xx_close(struct input_dev *input)
{
	struct cst76xx *ts = input_get_drvdata(input);

	disable_irq(ts->client->irq);
	cancel_delayed_work_sync(&ts->release);
	cst76xx_release_work(&ts->release.work);
}

static void cst76xx_cancel_release(void *data)
{
	struct cst76xx *ts = data;

	cancel_delayed_work_sync(&ts->release);
}

static int cst76xx_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct input_dev *input;
	struct cst76xx *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->client = client;
	i2c_set_clientdata(client, ts);
	INIT_DELAYED_WORK(&ts->release, cst76xx_release_work);

	ts->power_gpio = devm_gpiod_get(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(ts->power_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->power_gpio), "cannot get power GPIO\n");
	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio), "cannot get reset GPIO\n");

	ret = cst76xx_start(ts);
	if (ret)
		return ret;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	ts->input = input;
	input->name = "Hynitron CST76xx trackpad";
	input->id.bustype = BUS_I2C;
	input->open = cst76xx_open;
	input->close = cst76xx_close;
	input_set_drvdata(input, ts);

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, CST76XX_MAX_X, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, CST76XX_MAX_Y, 0, 0);
	input_abs_set_res(input, ABS_MT_POSITION_X, CST76XX_RESOLUTION);
	input_abs_set_res(input, ABS_MT_POSITION_Y, CST76XX_RESOLUTION);
	input_set_capability(input, EV_KEY, BTN_LEFT);
	__set_bit(INPUT_PROP_BUTTONPAD, input->propbit);

	ret = input_mt_init_slots(input, CST76XX_MAX_SLOTS,
				  INPUT_MT_POINTER | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, cst76xx_cancel_release, ts);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, client->irq, NULL, cst76xx_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "cst76xx", ts);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request interrupt\n");

	return input_register_device(input);
}

static void cst76xx_remove(struct i2c_client *client)
{
	cst76xx_stop(i2c_get_clientdata(client));
}

static int cst76xx_suspend(struct device *dev)
{
	struct cst76xx *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->input->mutex);
	if (input_device_enabled(ts->input)) {
		disable_irq(ts->client->irq);
		cancel_delayed_work_sync(&ts->release);
		cst76xx_release_work(&ts->release.work);
	}
	cst76xx_stop(ts);

	return 0;
}

static int cst76xx_resume(struct device *dev)
{
	struct cst76xx *ts = dev_get_drvdata(dev);
	int ret;

	ret = cst76xx_start(ts);

	guard(mutex)(&ts->input->mutex);
	if (input_device_enabled(ts->input))
		enable_irq(ts->client->irq);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(cst76xx_pm_ops, cst76xx_suspend, cst76xx_resume);

static const struct of_device_id cst76xx_of_match[] = {
	{ .compatible = "hynitron,cst76xx" },
	{ }
};
MODULE_DEVICE_TABLE(of, cst76xx_of_match);

static const struct i2c_device_id cst76xx_id[] = {
	{ "cst76xx" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cst76xx_id);

static struct i2c_driver cst76xx_driver = {
	.driver = {
		.name = "hynitron-cst76xx",
		.of_match_table = cst76xx_of_match,
		.pm = pm_sleep_ptr(&cst76xx_pm_ops),
	},
	.probe = cst76xx_probe,
	.remove = cst76xx_remove,
	.id_table = cst76xx_id,
};
module_i2c_driver(cst76xx_driver);

MODULE_DESCRIPTION("Hynitron CST76xx trackpad driver");
MODULE_LICENSE("GPL");
