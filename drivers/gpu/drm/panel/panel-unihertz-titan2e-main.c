// SPDX-License-Identifier: GPL-2.0-only
/*
 * Main display panel of the Unihertz Titan 2 Elite: a Visionox VTDR6130A
 * 1080x1200 AMOLED on a 4-lane MIPI DSI link in command mode, fed with
 * DSC-compressed pixels (8 bits per pixel), with a tearing-effect output.
 *
 * The command set is that of the stock panel module (panel-VTDR6130A.ko).
 * The boot loader leaves the panel on: the first prepare takes it over
 * without a reset. Display off is DCS sleep in; the supplies stay on.
 * Brightness is the panel's own 12-bit DCS brightness.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/ktime.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#define TITAN2E_MAX_BRIGHTNESS	4095
#define TITAN2E_DEF_BRIGHTNESS	2047

/* from sleep in to the next sleep out, or the panel can miss the latter */
#define TITAN2E_SLEEP_IN_MS	120

/*
 * The DSI host turns a panel without a tearing effect off and on again after
 * 100 to 200 ms. On for less than this, that many times in a row: waking the
 * panel does not help, reset it.
 */
#define TITAN2E_SHORT_ON_MS	800
#define TITAN2E_SHORT_ON_MAX	2

/* Panel refresh select (DCS 0x6c): the TE output follows it. */
enum titan2e_refresh {
	TITAN2E_REFRESH_120 = 0x00,
	TITAN2E_REFRESH_90 = 0x01,
	TITAN2E_REFRESH_60 = 0x02,
};

static unsigned int refresh = 120;
module_param(refresh, uint, 0444);
MODULE_PARM_DESC(refresh, "Panel refresh rate: 60, 90 or 120 Hz (default 120)");

enum titan2e_state {
	TITAN2E_OFF,
	TITAN2E_BOOT_ON,
	TITAN2E_SLEEP,
	TITAN2E_ON,
};

struct titan2e_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct drm_dsc_config dsc;
	enum titan2e_state state;
	ktime_t sleep_in;	/* when the panel was told to sleep, boot time */
	ktime_t turned_on;
	unsigned int short_on;
};

static inline struct titan2e_panel *to_titan2e(struct drm_panel *panel)
{
	return container_of(panel, struct titan2e_panel, panel);
}

static u8 titan2e_refresh_code(void)
{
	switch (refresh) {
	case 120:
		return TITAN2E_REFRESH_120;
	case 90:
		return TITAN2E_REFRESH_90;
	default:
		return TITAN2E_REFRESH_60;
	}
}

static void titan2e_set_refresh(struct mipi_dsi_multi_context *dsi_ctx)
{
	u8 mode[2] = { 0x6c, titan2e_refresh_code() };

	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, mode, sizeof(mode));
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6d, 0x00);
}

/* The stock initialization after reset. */
static int titan2e_init(struct titan2e_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x03, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_TEAR_ON, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5e, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x59, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6c, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x70,
		0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x04, 0xb0, 0x04, 0x38, 0x00, 0x14,
		0x02, 0x1c, 0x02, 0x1c, 0x02, 0x00, 0x02, 0x25, 0x00, 0x20, 0x01, 0xd5, 0x00,
		0x07, 0x00, 0x0d, 0x05, 0x7a, 0x05, 0x16, 0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c,
		0x20, 0x00, 0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38, 0x46, 0x54, 0x62,
		0x69, 0x70, 0x77, 0x79, 0x7b, 0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
		0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8, 0x1a, 0x38, 0x1a, 0x78, 0x1a,
		0xb6, 0x2a, 0xb6, 0x2a, 0xf4, 0x2a, 0xf4, 0x4b, 0x34, 0x63, 0x74, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x72, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x0a);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf9, 0xa8);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x0e);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf9, 0xa1);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x81);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x06);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0x87);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x09);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x0a);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x10);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0x10);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf8, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x03);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfb, 0x93, 0x93);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x81);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x03);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x05);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0xa0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf0, 0xaa, 0x00);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 50);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, TITAN2E_SLEEP_IN_MS);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	titan2e_set_refresh(&dsi_ctx);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 50);

	return dsi_ctx.accum_err;
}

static void titan2e_reset(struct titan2e_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(30);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(30);
}

static int titan2e_exit_sleep(struct titan2e_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	s64 asleep = ktime_ms_delta(ktime_get_boottime(), ctx->sleep_in);

	dev_dbg(&ctx->dsi->dev, "waking up after %lld ms\n", asleep);
	if (asleep < TITAN2E_SLEEP_IN_MS)
		msleep(TITAN2E_SLEEP_IN_MS - asleep);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int titan2e_prepare(struct drm_panel *panel)
{
	struct titan2e_panel *ctx = to_titan2e(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	switch (ctx->state) {
	case TITAN2E_ON:
		return 0;
	case TITAN2E_BOOT_ON:
		dev_info(&ctx->dsi->dev, "taking over the panel from the boot loader\n");
		titan2e_set_refresh(&dsi_ctx);
		ctx->state = TITAN2E_ON;
		return 0;
	case TITAN2E_SLEEP:
		if (ctx->short_on >= TITAN2E_SHORT_ON_MAX) {
			dev_warn(&ctx->dsi->dev, "on only briefly %u times, resetting the panel\n",
				 ctx->short_on);
			ctx->short_on = 0;
			break;
		}
		ret = titan2e_exit_sleep(ctx);
		if (!ret) {
			ctx->state = TITAN2E_ON;
			ctx->turned_on = ktime_get_boottime();
			return 0;
		}
		dev_err(&ctx->dsi->dev, "failed to wake the panel up: %d\n", ret);
		break;
	case TITAN2E_OFF:
		break;
	}

	titan2e_reset(ctx);
	ret = titan2e_init(ctx);
	if (ret) {
		dev_err(&ctx->dsi->dev, "failed to initialize the panel: %d\n", ret);
		return ret;
	}
	/* the brightness follows when the backlight is enabled */
	ctx->state = TITAN2E_ON;
	ctx->turned_on = ktime_get_boottime();
	return 0;
}

static int titan2e_unprepare(struct drm_panel *panel)
{
	struct titan2e_panel *ctx = to_titan2e(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (ctx->state != TITAN2E_ON)
		return 0;

	if (ktime_ms_delta(ktime_get_boottime(), ctx->turned_on) < TITAN2E_SHORT_ON_MS)
		ctx->short_on++;
	else
		ctx->short_on = 0;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 50);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	ctx->sleep_in = ktime_get_boottime();
	mipi_dsi_msleep(&dsi_ctx, 20);
	if (dsi_ctx.accum_err)
		dev_err(&ctx->dsi->dev, "failed to put the panel to sleep: %d\n",
			dsi_ctx.accum_err);
	ctx->state = TITAN2E_SLEEP;
	return 0;
}

/*
 * Geometry and pixel clocks of the stock driver; the panel paces itself
 * with its TE output, the refresh selected with DCS 0x6c.
 */
#define TITAN2E_MODE(khz)						\
	{								\
		.clock = (khz),						\
		.hdisplay = 1080,					\
		.hsync_start = 1280,					\
		.hsync_end = 1288,					\
		.htotal = 1380,						\
		.vdisplay = 1200,					\
		.vsync_start = 1272,					\
		.vsync_end = 1276,					\
		.vtotal = 1284,						\
		.width_mm = 62,						\
		.height_mm = 69,					\
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,	\
	}

static const struct drm_display_mode titan2e_mode_60 = TITAN2E_MODE(106315);
static const struct drm_display_mode titan2e_mode_90 = TITAN2E_MODE(159472);
static const struct drm_display_mode titan2e_mode_120 = TITAN2E_MODE(212630);

static int titan2e_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	const struct drm_display_mode *mode = &titan2e_mode_60;

	if (refresh == 120)
		mode = &titan2e_mode_120;
	else if (refresh == 90)
		mode = &titan2e_mode_90;
	return drm_connector_helper_get_modes_fixed(connector, mode);
}

static const struct drm_panel_funcs titan2e_panel_funcs = {
	.prepare = titan2e_prepare,
	.unprepare = titan2e_unprepare,
	.get_modes = titan2e_get_modes,
};

static int titan2e_bl_update(struct backlight_device *bl)
{
	struct titan2e_panel *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 level = backlight_get_brightness(bl);
	u8 cmd[3] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, level >> 8, level & 0xff };

	if (ctx->state != TITAN2E_ON && ctx->state != TITAN2E_BOOT_ON)
		return 0;
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, cmd, sizeof(cmd));
	return dsi_ctx.accum_err;
}

static const struct backlight_ops titan2e_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = titan2e_bl_update,
};

static int titan2e_probe(struct mipi_dsi_device *dsi)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = TITAN2E_MAX_BRIGHTNESS,
		.brightness = TITAN2E_DEF_BRIGHTNESS,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct device *dev = &dsi->dev;
	struct titan2e_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct titan2e_panel, panel, &titan2e_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio), "failed to get reset GPIO\n");

	/* released reset: the boot loader brought the panel up */
	ctx->state = gpiod_get_value_cansleep(ctx->reset_gpio) ? TITAN2E_OFF : TITAN2E_BOOT_ON;
	ret = gpiod_direction_output(ctx->reset_gpio, ctx->state == TITAN2E_BOOT_ON ? 0 : 1);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up reset GPIO\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = 20;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;
	ctx->dsc.pic_width = 1080;
	ctx->dsc.pic_height = 1200;

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->dsc = &ctx->dsc;
	/*
	 * A frame must reach the panel within one TE period, before the
	 * refresh catches up with it: 455 Mbps per lane at 120 Hz (as the
	 * stock driver), the boot loader's 374 Mbps below.
	 */
	dsi->hs_rate = refresh >= 120 ? 455000000 : 374000000;
	/* command mode, commands in low power as the stock driver sends them */
	dsi->mode_flags = MIPI_DSI_MODE_NO_EOT_PACKET | MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;
	ctx->panel.backlight = devm_backlight_device_register(dev, "panel", dev, ctx,
							      &titan2e_bl_ops, &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to register backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}
	return 0;
}

static void titan2e_remove(struct mipi_dsi_device *dsi)
{
	struct titan2e_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id titan2e_of_match[] = {
	{ .compatible = "unihertz,titan2e-main-panel" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, titan2e_of_match);

static struct mipi_dsi_driver titan2e_driver = {
	.probe = titan2e_probe,
	.remove = titan2e_remove,
	.driver = {
		.name = "panel-unihertz-titan2e-main",
		.of_match_table = titan2e_of_match,
	},
};
module_mipi_dsi_driver(titan2e_driver);

MODULE_DESCRIPTION("DRM driver for the Unihertz Titan 2 Elite main display panel");
MODULE_LICENSE("GPL");
