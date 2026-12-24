// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvs.h"
#include "q6voice-common.h"

#define VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x00011140
#define VSS_IVOLUME_CMD_MUTE_V2				0x0001138B

struct vss_istream_cmd_create_passive_control_session_cmd {
	struct apr_hdr hdr;
	char name[20];
} __packed;

struct vss_ivolume_cmd_mute_v2_cmd {
	struct apr_hdr hdr;
	u16 direction;
	u16 mute_flag;
	u16 ramp_duration_ms;
} __packed;

static inline const char *q6cvs_session_name(enum q6voice_path_type path)
{
	switch (path) {
	case Q6VOICE_PATH_VOICE:
		return "default modem voice";
	case Q6VOICE_PATH_VOIP:
		return "10004000";
	case Q6VOICE_PATH_VOLTE:
		return "default volte voice";
	case Q6VOICE_PATH_VOICE2:
		return "10DC1000";
	case Q6VOICE_PATH_QCHAT:
		return "10803000";
	case Q6VOICE_PATH_VOWLAN:
		return "10002000";
	case Q6VOICE_PATH_VOICEMMODE1:
		return "11C05000";
	case Q6VOICE_PATH_VOICEMMODE2:
		return "11DC5000";
	default:
		return NULL;
	}
}

struct q6voice_session *q6cvs_session_create(enum q6voice_path_type path)
{
	struct vss_istream_cmd_create_passive_control_session_cmd cmd = { 0 };
	const char *session_name;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION;

	session_name = q6cvs_session_name(path);
	if (session_name)
		strscpy(cmd.name, session_name, sizeof(cmd.name));

	return q6voice_session_create(Q6VOICE_SERVICE_CVS, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_session_create);

int q6cvs_mute(struct q6voice_session *cvs, u16 direction, bool mute)
{
	struct vss_ivolume_cmd_mute_v2_cmd cmd = { 0 };

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOLUME_CMD_MUTE_V2;
	cmd.direction = direction;
	cmd.mute_flag = mute ? 1 : 0;
	cmd.ramp_duration_ms = 0;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_mute);

#define VSS_IRECORD_CMD_START				0x000112BE
#define VSS_IRECORD_CMD_STOP				0x00011237
#define VSS_IRECORD_TAP_POINT_STREAM_END		0x00010F79
#define VSS_IRECORD_MODE_TX_RX_STEREO			0x00010F7A

struct vss_irecord_cmd_start_cmd {
	struct apr_hdr hdr;
	u32 rx_tap_point;
	u32 tx_tap_point;
	u16 port_id;
	u32 mode;
} __packed;

/*
 * Send the call to an AFE port: the near end on the left and the far
 * end on the right channel.
 */
int q6cvs_record(struct q6voice_session *cvs, bool start, u16 port_id)
{
	struct vss_irecord_cmd_start_cmd cmd = { 0 };
	struct apr_pkt stop = { 0 };

	if (!start) {
		stop.hdr.pkt_size = APR_HDR_SIZE;
		stop.hdr.opcode = VSS_IRECORD_CMD_STOP;
		return q6voice_common_send(cvs, &stop.hdr);
	}

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IRECORD_CMD_START;
	cmd.rx_tap_point = VSS_IRECORD_TAP_POINT_STREAM_END;
	cmd.tx_tap_point = VSS_IRECORD_TAP_POINT_STREAM_END;
	cmd.port_id = port_id;
	cmd.mode = VSS_IRECORD_MODE_TX_RX_STEREO;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_record);

#define VSS_ISTREAM_CMD_REGISTER_STATIC_CAL_DATA	0x0001307D
#define VSS_ISTREAM_CMD_DEREGISTER_STATIC_CAL_DATA	0x0001307E
#define Q6CVS_MAX_COL_INFO_SIZE				324

struct vss_cvs_cmd_register_cal_data {
	struct apr_hdr hdr;
	u32 cal_mem_handle;
	u32 cal_mem_address_lsw;
	u32 cal_mem_address_msw;
	u32 cal_mem_size;
	u8 column_info[Q6CVS_MAX_COL_INFO_SIZE];
} __packed;

int q6cvs_register_cal(struct q6voice_session *cvs, u32 mem_handle,
		       phys_addr_t paddr, u32 size,
		       const u8 *col_info, u32 col_size)
{
	struct vss_cvs_cmd_register_cal_data *cmd;
	int ret;

	if (!col_info || col_size == 0 || col_size > Q6CVS_MAX_COL_INFO_SIZE)
		return -EINVAL;

	cmd = kzalloc(sizeof(*cmd), GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	cmd->hdr.pkt_size = sizeof(*cmd);
	cmd->hdr.opcode = VSS_ISTREAM_CMD_REGISTER_STATIC_CAL_DATA;
	cmd->cal_mem_handle = mem_handle;
	cmd->cal_mem_address_lsw = lower_32_bits(paddr);
	cmd->cal_mem_address_msw = upper_32_bits(paddr);
	cmd->cal_mem_size = size;
	memcpy(cmd->column_info, col_info, col_size);

	ret = q6voice_common_send(cvs, &cmd->hdr);
	kfree(cmd);
	return ret;
}
EXPORT_SYMBOL_GPL(q6cvs_register_cal);

int q6cvs_deregister_cal(struct q6voice_session *cvs)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_ISTREAM_CMD_DEREGISTER_STATIC_CAL_DATA;
	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_deregister_cal);

static int q6cvs_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVS);
}

static const struct of_device_id q6cvs_device_id[]  = {
	{ .compatible = "qcom,q6cvs" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvs_device_id);

static struct apr_driver qcom_q6cvs_driver = {
	.probe = q6cvs_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvs",
		.of_match_table = of_match_ptr(q6cvs_device_id),
	},
};

module_apr_driver(qcom_q6cvs_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Stream");
MODULE_LICENSE("GPL v2");
