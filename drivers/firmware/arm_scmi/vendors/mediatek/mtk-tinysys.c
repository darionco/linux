// SPDX-License-Identifier: GPL-2.0
/*
 * System Control and Management Interface (SCMI) MediaTek tinysys protocol
 *
 * Vendor protocol 0x80 of the SSPM firmware ("mtk:mtk"): a generic
 * set (a feature id and five words) and get (a feature id, one word in,
 * three words out). The feature ids are those of the firmware's services
 * (the factory device tree lists them in the protocol node: qos, met,
 * apmcupm, mminfra, gpupm, plt, smi, cm, slbc, ...).
 *
 * Based on the MediaTek downstream drivers/misc/mediatek/tinysys_scmi/tinysys.c
 * (Copyright (C) 2021 Mediatek Inc., GPL-2.0) of kernel_device_modules-6.1,
 * without the notification events.
 *
 * Copyright (c) 2026 serlk <22211586+Serlk@users.noreply.github.com>
 */

#define pr_fmt(fmt) "SCMI MTK tinysys - " fmt

#include <linux/module.h>
#include <linux/scmi_protocol.h>
#include <linux/soc/mediatek/mtk-scmi-tinysys.h>
#include <linux/stringify.h>
#include <linux/unaligned.h>

#include "../../protocols.h"

#define SCMI_PROTOCOL_SUPPORTED_VERSION	0x10000

enum scmi_mtk_tinysys_cmd {
	TINYSYS_COMMON_SET = 0x3,
	TINYSYS_COMMON_GET = 0x4,
	TINYSYS_POWER_STATE_NOTIFY = 0x5,
};

struct scmi_mtk_tinysys_set_in {
	__le32 reserved;
	__le32 feature;
	__le32 p[5];
};

struct scmi_mtk_tinysys_get_in {
	__le32 reserved;
	__le32 feature;
	__le32 p1;
};

struct scmi_mtk_tinysys_get_out {
	__le32 r[3];
};

struct scmi_mtk_tinysys_info {
	u32 version;
	u32 attributes;
};

static int scmi_mtk_tinysys_common_set(const struct scmi_protocol_handle *ph,
				       u32 feature, u32 p1, u32 p2, u32 p3,
				       u32 p4, u32 p5)
{
	struct scmi_mtk_tinysys_set_in *in;
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, TINYSYS_COMMON_SET, sizeof(*in), 0, &t);
	if (ret)
		return ret;

	in = t->tx.buf;
	in->reserved = 0;
	in->feature = cpu_to_le32(feature);
	in->p[0] = cpu_to_le32(p1);
	in->p[1] = cpu_to_le32(p2);
	in->p[2] = cpu_to_le32(p3);
	in->p[3] = cpu_to_le32(p4);
	in->p[4] = cpu_to_le32(p5);

	ret = ph->xops->do_xfer(ph, t);

	ph->xops->xfer_put(ph, t);
	return ret;
}

static int scmi_mtk_tinysys_common_get(const struct scmi_protocol_handle *ph,
				       u32 feature, u32 p1,
				       struct scmi_mtk_tinysys_status *status)
{
	struct scmi_mtk_tinysys_get_in *in;
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, TINYSYS_COMMON_GET, sizeof(*in),
				      sizeof(struct scmi_mtk_tinysys_get_out), &t);
	if (ret)
		return ret;

	in = t->tx.buf;
	in->reserved = 0;
	in->feature = cpu_to_le32(feature);
	in->p1 = cpu_to_le32(p1);

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		struct scmi_mtk_tinysys_get_out *out = t->rx.buf;

		status->r1 = le32_to_cpu(out->r[0]);
		status->r2 = le32_to_cpu(out->r[1]);
		status->r3 = le32_to_cpu(out->r[2]);
	}

	ph->xops->xfer_put(ph, t);
	return ret;
}

static const struct scmi_mtk_tinysys_proto_ops tinysys_proto_ops = {
	.common_set = scmi_mtk_tinysys_common_set,
	.common_get = scmi_mtk_tinysys_common_get,
};

static int scmi_mtk_tinysys_attributes_get(const struct scmi_protocol_handle *ph,
					   struct scmi_mtk_tinysys_info *info)
{
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, PROTOCOL_ATTRIBUTES, 0, sizeof(u32), &t);
	if (ret)
		return ret;

	ret = ph->xops->do_xfer(ph, t);
	if (!ret)
		info->attributes = get_unaligned_le32(t->rx.buf);

	ph->xops->xfer_put(ph, t);
	return ret;
}

static int scmi_mtk_tinysys_protocol_init(const struct scmi_protocol_handle *ph)
{
	struct scmi_mtk_tinysys_info *info;
	int ret;

	info = devm_kzalloc(ph->dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	/* negotiated by the core before instance_init */
	info->version = ph->version;

	/* the downstream driver carries on without them as well */
	ret = scmi_mtk_tinysys_attributes_get(ph, info);
	if (ret)
		dev_info(ph->dev, "tinysys protocol attributes not readable (%d)\n", ret);

	dev_info(ph->dev, "MediaTek tinysys protocol version %u.%u, attributes %#x\n",
		 PROTOCOL_REV_MAJOR(info->version), PROTOCOL_REV_MINOR(info->version),
		 info->attributes);

	return ph->set_priv(ph, info);
}

static const struct scmi_protocol scmi_mtk_tinysys = {
	.id = SCMI_PROTOCOL_MTK_TINYSYS,
	.owner = THIS_MODULE,
	.instance_init = &scmi_mtk_tinysys_protocol_init,
	.ops = &tinysys_proto_ops,
	.supported_version = SCMI_PROTOCOL_SUPPORTED_VERSION,
	.vendor_id = SCMI_MTK_VENDOR,
	.sub_vendor_id = SCMI_MTK_SUBVENDOR,
};
module_scmi_protocol(scmi_mtk_tinysys);

MODULE_ALIAS("scmi-protocol-" __stringify(SCMI_PROTOCOL_MTK_TINYSYS) "-" SCMI_MTK_VENDOR);
MODULE_DESCRIPTION("MediaTek SCMI tinysys vendor protocol");
MODULE_LICENSE("GPL");
