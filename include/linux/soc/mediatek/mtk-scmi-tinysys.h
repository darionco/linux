/* SPDX-License-Identifier: GPL-2.0 */
/*
 * SCMI MediaTek "tinysys" vendor protocol (0x80): the generic set/get of
 * the SSPM platform firmware, addressed by a feature id.
 *
 * Copyright (c) 2026 serlk <22211586+Serlk@users.noreply.github.com>
 */

#ifndef __MTK_SCMI_TINYSYS_H
#define __MTK_SCMI_TINYSYS_H

#include <linux/types.h>

struct scmi_protocol_handle;

#define SCMI_PROTOCOL_MTK_TINYSYS	0x80
#define SCMI_MTK_VENDOR			"mtk"
#define SCMI_MTK_SUBVENDOR		"mtk"

struct scmi_mtk_tinysys_status {
	u32 r1;
	u32 r2;
	u32 r3;
};

/**
 * struct scmi_mtk_tinysys_proto_ops - operations of the tinysys protocol
 *
 * @common_set: send a command with up to five arguments to a feature
 * @common_get: read three words from a feature for one argument
 */
struct scmi_mtk_tinysys_proto_ops {
	int (*common_set)(const struct scmi_protocol_handle *ph, u32 feature,
			  u32 p1, u32 p2, u32 p3, u32 p4, u32 p5);
	int (*common_get)(const struct scmi_protocol_handle *ph, u32 feature,
			  u32 p1, struct scmi_mtk_tinysys_status *status);
};

#endif /* __MTK_SCMI_TINYSYS_H */
