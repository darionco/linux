// SPDX-License-Identifier: GPL-2.0
/*
 * FocalTech SPI touchscreen controllers (FT3383 on the Unihertz Titan 2 Elite).
 *
 * Frames follow the FocalTech SPI protocol: a 4-byte header (register,
 * command, 16-bit length) and three dummy bytes, then the payload. Reads
 * set the CRC flag and the controller appends a CRC-16 (reflected poly
 * 0x8408, initial value 0xffff, little endian) to the returned data.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_wakeup.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#define FTS_CMD_READ		0x80
#define FTS_CMD_CRC		0x20
#define FTS_HDR_LEN		4
#define FTS_DUMMY_LEN		3
#define FTS_CRC_LEN		2
#define FTS_CS_HIGH_US		150
#define FTS_RETRIES		3
#define FTS_BUF_LEN		128

#define FTS_REG_POINTS		0x01
#define FTS_REG_CHIP_ID_LOW	0x9f
#define FTS_REG_CHIP_ID		0xa3
#define FTS_REG_FW_VER		0xa6

#define FTS_REG_GESTURE_EN	0xd0
#define FTS_REG_GESTURE_OUT	0xd3
#define FTS_GESTURE_DOUBLE_TAP	0x24

#define FTS_MAX_POINTS		10
#define FTS_POINT_LEN		6
/* Data from register 0x01: a 4-byte header ([1] low nibble = point count), then 6 bytes per point. */
#define FTS_HDR_POINTS		4
#define FTS_DATA_LEN		(FTS_HDR_POINTS + FTS_POINT_LEN * FTS_MAX_POINTS)

#define FTS_EVENT_DOWN		0
#define FTS_EVENT_UP		1
#define FTS_EVENT_CONTACT	2

static bool dump;
module_param(dump, bool, 0644);
MODULE_PARM_DESC(dump, "Log raw touch reports");

struct fts_spi {
	struct spi_device *spi;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct gpio_desc *reset;
	u32 edge_margin[4];	/* left, top, right, bottom, in screen pixels */
	struct input_dev *wake_input;
	struct mutex lock;
	bool gesture_mode;
	bool suspended;
	bool irq_wake;
	bool resume_gesture;
	u64 wake_count;
	u8 *tx;
	u8 *rx;
};

static u16 fts_crc(const u8 *data, size_t len)
{
	u16 crc = 0xffff;
	int i;

	while (len--) {
		crc ^= *data++;
		for (i = 0; i < 8; i++)
			crc = crc & 1 ? (crc >> 1) ^ 0x8408 : crc >> 1;
	}
	return crc;
}

static int fts_read(struct fts_spi *ts, u8 reg, u8 *buf, size_t len)
{
	size_t data = FTS_HDR_LEN + FTS_DUMMY_LEN;
	size_t total = data + len + FTS_CRC_LEN;
	struct spi_transfer t = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = total,
	};
	int ret = -EIO, i;

	if (total > FTS_BUF_LEN)
		return -EINVAL;

	for (i = 0; i < FTS_RETRIES; i++) {
		memset(ts->tx, 0, total);
		ts->tx[0] = reg;
		ts->tx[1] = FTS_CMD_READ | FTS_CMD_CRC;
		ts->tx[2] = len >> 8;
		ts->tx[3] = len & 0xff;
		ret = spi_sync_transfer(ts->spi, &t, 1);
		udelay(FTS_CS_HIGH_US);
		if (ret)
			continue;
		if (fts_crc(ts->rx + data, len) == get_unaligned_le16(ts->rx + data + len)) {
			memcpy(buf, ts->rx + data, len);
			return 0;
		}
		ret = -EBADMSG;
	}
	return ret;
}


/* Called with lock held: the normal IRQ and configuration share SPI buffers. */
static int fts_write_reg(struct fts_spi *ts, u8 reg, u8 val)
{
	struct spi_transfer t = {
		.tx_buf = ts->tx, .rx_buf = ts->rx,
		.len = FTS_HDR_LEN + FTS_DUMMY_LEN + 1,
	};
	int i, ret = -EIO;

	for (i = 0; i < FTS_RETRIES; i++) {
		memset(ts->tx, 0, t.len);
		ts->tx[0] = reg;
		ts->tx[3] = 1;
		ts->tx[FTS_HDR_LEN + FTS_DUMMY_LEN] = val;
		ret = spi_sync_transfer(ts->spi, &t, 1);
		udelay(FTS_CS_HIGH_US);
		if (!ret && !(ts->rx[3] & 0xa0))
			return 0;
		if (!ret)
			ret = -EIO;
	}
	return ret;
}

static int fts_gesture_mode(struct fts_spi *ts, bool enable)
{
	static const u8 masks[] = { 0xd1, 0xd2, 0xd5, 0xd6, 0xd7, 0xd8 };
	u8 val;
	int i, ret;

	if (ts->gesture_mode == enable)
		return 0;
	if (enable) {
		/* Only double tap; do not interrupt the host for drawn letters. */
		for (i = 0; i < ARRAY_SIZE(masks); i++) {
			ret = fts_write_reg(ts, masks[i], i == 0 ? BIT(4) : 0);
			if (ret)
				return ret;
		}
	}
	ret = fts_write_reg(ts, FTS_REG_GESTURE_EN, enable);
	if (ret)
		return ret;
	usleep_range(1000, 2000);
	ret = fts_read(ts, FTS_REG_GESTURE_EN, &val, 1);
	if (ret || val != enable) {
		fts_write_reg(ts, FTS_REG_GESTURE_EN, 0);
		return ret ?: -EIO;
	}
	ts->gesture_mode = enable;
	if (enable) {
		for (i = 0; i < FTS_MAX_POINTS; i++) {
			input_mt_slot(ts->input, i);
			input_mt_report_slot_inactive(ts->input);
		}
		input_mt_sync_frame(ts->input);
		input_sync(ts->input);
	}
	return 0;
}

static void fts_wake(struct fts_spi *ts)
{
	ts->wake_count++;
	pm_wakeup_event(&ts->spi->dev, 500);
	input_report_key(ts->wake_input, KEY_WAKEUP, 1);
	input_sync(ts->wake_input);
	input_report_key(ts->wake_input, KEY_WAKEUP, 0);
	input_sync(ts->wake_input);
}

static ssize_t wake_gesture_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct fts_spi *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ts->gesture_mode));
}

static ssize_t wake_gesture_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_spi *ts = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;
	disable_irq(ts->spi->irq);
	mutex_lock(&ts->lock);
	ret = ts->suspended ? -EBUSY : fts_gesture_mode(ts, enable);
	mutex_unlock(&ts->lock);
	enable_irq(ts->spi->irq);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(wake_gesture);

static ssize_t wake_gesture_count_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct fts_spi *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%llu\n", READ_ONCE(ts->wake_count));
}
static DEVICE_ATTR_RO(wake_gesture_count);

static struct attribute *fts_attrs[] = {
	&dev_attr_wake_gesture.attr,
	&dev_attr_wake_gesture_count.attr,
	NULL,
};
ATTRIBUTE_GROUPS(fts);

#define FTS_EDGE_BAND		96

/*
 * The panel reports positions near its edges compressed inward, so a finger
 * on the bezel never reaches the outermost pixels that edge gestures use.
 * Stretch the outer band of each edge back out to the screen border.
 */
static unsigned int fts_stretch(unsigned int v, unsigned int max, u32 lo, u32 hi)
{
	if (lo && v < FTS_EDGE_BAND)
		v = v <= lo ? 0 : (v - lo) * FTS_EDGE_BAND / (FTS_EDGE_BAND - lo);
	if (hi && v > max - FTS_EDGE_BAND)
		v = v >= max - hi ? max :
		    max - (max - hi - v) * FTS_EDGE_BAND / (FTS_EDGE_BAND - hi);
	return v;
}

static void fts_report(struct fts_spi *ts, const u8 *buf)
{
	struct input_dev *input = ts->input;
	int i;

	for (i = 0; i < FTS_MAX_POINTS; i++) {
		const u8 *p = buf + FTS_HDR_POINTS + i * FTS_POINT_LEN;
		unsigned int event = p[0] >> 6, id = p[2] >> 4;
		unsigned int x = ((p[0] & 0x0f) << 8) | p[1];
		unsigned int y = ((p[2] & 0x0f) << 8) | p[3];

		if (id >= FTS_MAX_POINTS)
			continue;
		input_mt_slot(input, id);
		if (event == FTS_EVENT_UP) {
			input_mt_report_slot_inactive(input);
			continue;
		}
		if (event != FTS_EVENT_DOWN && event != FTS_EVENT_CONTACT)
			continue;
		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		if (ts->prop.invert_x)
			x = ts->prop.max_x - min(x, ts->prop.max_x);
		if (ts->prop.invert_y)
			y = ts->prop.max_y - min(y, ts->prop.max_y);
		x = fts_stretch(min(x, ts->prop.max_x), ts->prop.max_x,
				ts->edge_margin[0], ts->edge_margin[2]);
		y = fts_stretch(min(y, ts->prop.max_y), ts->prop.max_y,
				ts->edge_margin[1], ts->edge_margin[3]);
		input_report_abs(input, ABS_MT_POSITION_X, x);
		input_report_abs(input, ABS_MT_POSITION_Y, y);
		input_report_abs(input, ABS_MT_PRESSURE, p[4] ? p[4] : 0x3f);
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, p[5] >> 4);
	}
	input_mt_sync_frame(input);
	input_sync(input);
}

static irqreturn_t fts_irq(int irq, void *data)
{
	struct fts_spi *ts = data;
	u8 buf[FTS_DATA_LEN];

	mutex_lock(&ts->lock);
	if (ts->gesture_mode) {
		if (!fts_read(ts, FTS_REG_GESTURE_OUT, buf, 8) &&
		    buf[0] == FTS_GESTURE_DOUBLE_TAP)
			fts_wake(ts);
		goto out;
	}
	if (fts_read(ts, FTS_REG_POINTS, buf, sizeof(buf))) {
		dev_err_ratelimited(&ts->spi->dev, "touch read failed\n");
		goto out;
	}
	if (dump)
		dev_info(&ts->spi->dev, "%*ph\n", FTS_HDR_POINTS + FTS_POINT_LEN * 2, buf);
	fts_report(ts, buf);
out:
	mutex_unlock(&ts->lock);
	return IRQ_HANDLED;
}

static int fts_suspend(struct device *dev)
{
	struct fts_spi *ts = dev_get_drvdata(dev);
	int ret;

	disable_irq(ts->spi->irq);
	mutex_lock(&ts->lock);
	ts->resume_gesture = ts->gesture_mode && device_may_wakeup(dev);
	ret = fts_gesture_mode(ts, device_may_wakeup(dev));
	ts->suspended = !ret;
	mutex_unlock(&ts->lock);
	if (ret)
		goto fail;
	if (!device_may_wakeup(dev))
		return 0;
	ret = enable_irq_wake(ts->spi->irq);
	if (ret) {
		mutex_lock(&ts->lock);
		ts->suspended = false;
		fts_gesture_mode(ts, false);
		mutex_unlock(&ts->lock);
		goto fail;
	}
	ts->irq_wake = true;
fail:
	enable_irq(ts->spi->irq);
	return ret;
}

static int fts_resume(struct device *dev)
{
	struct fts_spi *ts = dev_get_drvdata(dev);
	u8 gesture[8] = {};
	int ret;

	if (ts->irq_wake) {
		disable_irq(ts->spi->irq);
		disable_irq_wake(ts->spi->irq);
		ts->irq_wake = false;
	}
	mutex_lock(&ts->lock);
	if (ts->gesture_mode)
		fts_read(ts, FTS_REG_GESTURE_OUT, gesture, sizeof(gesture));
	/* Background resumes must not leave a still-blank screen scanning. */
	ret = fts_gesture_mode(ts, ts->resume_gesture);
	ts->suspended = false;
	if (!ret && gesture[0] == FTS_GESTURE_DOUBLE_TAP)
		fts_wake(ts);
	mutex_unlock(&ts->lock);
	enable_irq(ts->spi->irq);
	return ret;
}
static DEFINE_SIMPLE_DEV_PM_OPS(fts_pm_ops, fts_suspend, fts_resume);

static void fts_remove(struct spi_device *spi)
{
	struct fts_spi *ts = spi_get_drvdata(spi);

	disable_irq(spi->irq);
	mutex_lock(&ts->lock);
	fts_gesture_mode(ts, false);
	mutex_unlock(&ts->lock);
	device_init_wakeup(&spi->dev, false);
}


static int fts_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct gpio_desc *iovcc;
	struct input_dev *input;
	struct fts_spi *ts;
	u8 id_hi, id_lo, fw;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->spi = spi;
	mutex_init(&ts->lock);
	spi_set_drvdata(spi, ts);
	ts->tx = devm_kzalloc(dev, 2 * FTS_BUF_LEN, GFP_KERNEL | GFP_DMA);
	if (!ts->tx)
		return -ENOMEM;
	ts->rx = ts->tx + FTS_BUF_LEN;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable vdd\n");
	iovcc = devm_gpiod_get_optional(dev, "iovcc", GPIOD_OUT_HIGH);
	if (IS_ERR(iovcc))
		return dev_err_probe(dev, PTR_ERR(iovcc), "cannot get iovcc gpio\n");
	ts->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "cannot get reset gpio\n");
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ts->reset, 0);
	msleep(200);

	ret = fts_read(ts, FTS_REG_CHIP_ID, &id_hi, 1);
	if (!ret)
		ret = fts_read(ts, FTS_REG_CHIP_ID_LOW, &id_lo, 1);
	if (!ret)
		ret = fts_read(ts, FTS_REG_FW_VER, &fw, 1);
	if (ret)
		return dev_err_probe(dev, ret, "controller not responding\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	ts->input = input;
	input->name = "FocalTech touchscreen";
	input->id.bustype = BUS_SPI;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, 4095, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, 4095, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 15, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);
	if (ts->prop.swap_x_y)
		return dev_err_probe(dev, -EINVAL, "touchscreen-swapped-x-y is not supported\n");
	device_property_read_u32_array(dev, "focaltech,edge-margins", ts->edge_margin,
				       ARRAY_SIZE(ts->edge_margin));
	ret = input_mt_init_slots(input, FTS_MAX_POINTS, INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ts->wake_input = devm_input_allocate_device(dev);
	if (!ts->wake_input)
		return -ENOMEM;
	ts->wake_input->name = "FocalTech wake gestures";
	ts->wake_input->id.bustype = BUS_SPI;
	input_set_capability(ts->wake_input, EV_KEY, KEY_WAKEUP);
	ret = input_register_device(ts->wake_input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, fts_irq, IRQF_ONESHOT,
					dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request irq\n");

	ret = input_register_device(input);
	if (ret)
		return ret;

	device_set_wakeup_capable(dev, true);
	device_set_wakeup_enable(dev, device_property_read_bool(dev, "wakeup-source"));

	dev_info(dev, "chip 0x%02x%02x, firmware 0x%02x\n", id_hi, id_lo, fw);
	return 0;
}

static const struct of_device_id fts_of_match[] = {
	{ .compatible = "focaltech,ft3383" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, fts_of_match);

static const struct spi_device_id fts_spi_ids[] = {
	{ "ft3383" },
	{ }
};
MODULE_DEVICE_TABLE(spi, fts_spi_ids);

static struct spi_driver fts_driver = {
	.driver = {
		.name = "focaltech-spi",
		.of_match_table = fts_of_match,
		.dev_groups = fts_groups,
		.pm = pm_sleep_ptr(&fts_pm_ops),
	},
	.id_table = fts_spi_ids,
	.probe = fts_probe,
	.remove = fts_remove,
};
module_spi_driver(fts_driver);

MODULE_DESCRIPTION("FocalTech SPI touchscreen driver");
MODULE_LICENSE("GPL");
