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
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#define TITAN2E_MAX_BRIGHTNESS	4095
#define TITAN2E_DEF_BRIGHTNESS	2047

/* Panel refresh select (DCS 0x6c): the TE output follows it. */
enum titan2e_refresh {
	TITAN2E_REFRESH_120 = 0x00,
	TITAN2E_REFRESH_90 = 0x01,
	TITAN2E_REFRESH_60 = 0x02,
};

static unsigned int refresh = 120;
module_param(refresh, uint, 0444);
MODULE_PARM_DESC(refresh, "Panel refresh rate at boot: 60, 90 or 120 Hz (default 120)");

enum titan2e_state {
	TITAN2E_OFF,
	TITAN2E_BOOT_ON,
	TITAN2E_SLEEP,
	TITAN2E_ON,
};

struct titan2e_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_connector *connector;
	struct gpio_desc *reset_gpio;
	struct drm_dsc_config dsc;
	enum titan2e_state state;
	u32 rates[3];
	unsigned int num_rates;
	/* deferred panel sleep: a modeset is a reconfigure, not a screen off */
	struct delayed_work off_work;
};

static inline struct titan2e_panel *to_titan2e(struct drm_panel *panel)
{
	return container_of(panel, struct titan2e_panel, panel);
}

static u8 titan2e_refresh_code(unsigned int rate)
{
	switch (rate) {
	case 120:
		return TITAN2E_REFRESH_120;
	case 90:
		return TITAN2E_REFRESH_90;
	default:
		return TITAN2E_REFRESH_60;
	}
}

static unsigned int titan2e_rate_of_mode(struct drm_panel *panel)
{
	struct titan2e_panel *ctx = to_titan2e(panel);
	struct drm_connector *connector = ctx->connector;

	/* the mode the atomic commit just picked, when there is one */
	if (connector && connector->state && connector->state->crtc) {
		struct drm_crtc_state *crtc_state = connector->state->crtc->state;
		unsigned int vrefresh = drm_mode_vrefresh(&crtc_state->adjusted_mode);

		if (vrefresh)
			return vrefresh;
	}

	return refresh;
}

static void titan2e_set_refresh(struct mipi_dsi_multi_context *dsi_ctx, unsigned int rate)
{
	u8 mode[2] = { 0x6c, titan2e_refresh_code(rate) };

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
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	titan2e_set_refresh(&dsi_ctx, 120);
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

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static void titan2e_panel_sleep(struct work_struct *work)
{
	struct titan2e_panel *ctx =
		container_of(to_delayed_work(work), struct titan2e_panel, off_work);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (ctx->state != TITAN2E_ON)
		return;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 50);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	if (dsi_ctx.accum_err)
		dev_err(&ctx->dsi->dev, "failed to put the panel to sleep: %d\n",
			dsi_ctx.accum_err);
	ctx->state = TITAN2E_SLEEP;
}

static int titan2e_prepare(struct drm_panel *panel)
{
	struct titan2e_panel *ctx = to_titan2e(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	/* quick re-enable (mode change): the panel never went to sleep */
	if (cancel_delayed_work_sync(&ctx->off_work) && ctx->state == TITAN2E_ON) {
		titan2e_set_refresh(&dsi_ctx, titan2e_rate_of_mode(panel));
		return dsi_ctx.accum_err;
	}

	switch (ctx->state) {
	case TITAN2E_ON:
		return 0;
	case TITAN2E_BOOT_ON:
		dev_info(&ctx->dsi->dev, "taking over the panel from the boot loader\n");
		titan2e_set_refresh(&dsi_ctx, titan2e_rate_of_mode(panel));
		ctx->state = TITAN2E_ON;
		return 0;
	case TITAN2E_SLEEP:
		ret = titan2e_exit_sleep(ctx);
		if (!ret) {
			titan2e_set_refresh(&dsi_ctx, titan2e_rate_of_mode(panel));
			ctx->state = TITAN2E_ON;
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
	if (titan2e_rate_of_mode(panel) != 120)
		titan2e_set_refresh(&dsi_ctx, titan2e_rate_of_mode(panel));
	ret = backlight_update_status(ctx->panel.backlight);
	ctx->state = TITAN2E_ON;
	return 0;
}

static int titan2e_unprepare(struct drm_panel *panel)
{
	struct titan2e_panel *ctx = to_titan2e(panel);

	if (ctx->state != TITAN2E_ON)
		return 0;

	/*
	 * The VTDR6130A keeps its frame memory: in command mode a mode
	 * change is a reconfigure of the host side, not a screen off.
	 * Sleeping at once raced the rate change and once left the display
	 * grey (seen on the Luma dsi-kick stack, which defers the same
	 * way); sleep after a grace period and let prepare() cancel it.
	 * A real screen off waits 300 ms at most.
	 */
	schedule_delayed_work(&ctx->off_work, msecs_to_jiffies(300));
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

static const struct drm_display_mode *titan2e_mode_for(unsigned int rate)
{
	switch (rate) {
	case 120:
		return &titan2e_mode_120;
	case 90:
		return &titan2e_mode_90;
	default:
		return &titan2e_mode_60;
	}
}

/*
 * With the refresh-rates property the panel lists every rate it can
 * switch to (DCS 0x6c): the compositor picks a mode and prepare() sets
 * the panel to it. Without it, one mode at the boot rate, as before.
 */
static int titan2e_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct titan2e_panel *ctx = to_titan2e(panel);
	int i, added = 0;

	ctx->connector = connector;

	for (i = 0; i < max_t(unsigned int, ctx->num_rates, 1); i++) {
		unsigned int rate = ctx->num_rates ? ctx->rates[i] : refresh;
		struct drm_display_mode *mode;

		if (rate != 60 && rate != 90 && rate != 120)
			continue;

		mode = drm_mode_duplicate(connector->dev, titan2e_mode_for(rate));
		if (!mode)
			return added ? added : -ENOMEM;

		drm_mode_set_name(mode);
		mode->type = DRM_MODE_TYPE_DRIVER;
		if (rate == refresh)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_probed_add(connector, mode);
		added++;
	}

	return added;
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
	int n, ret;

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
	INIT_DELAYED_WORK(&ctx->off_work, titan2e_panel_sleep);

	n = device_property_count_u32(dev, "refresh-rates");
	if (n > 0) {
		ctx->num_rates = min_t(int, n, ARRAY_SIZE(ctx->rates));
		if (device_property_read_u32_array(dev, "refresh-rates", ctx->rates,
						   ctx->num_rates))
			ctx->num_rates = 0;
	}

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

	cancel_delayed_work_sync(&ctx->off_work);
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
