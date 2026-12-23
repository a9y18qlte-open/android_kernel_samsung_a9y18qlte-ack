/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QCOM_QSEE_H
#define _UAPI_LINUX_QCOM_QSEE_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* Largest request and response, together, of one Widevine exchange. */
#define QCOM_WIDEVINE_BUFFER_SIZE (2U * 1024U * 1024U)

struct qcom_widevine_exchange {
	__aligned_u64 request;
	__aligned_u64 response;
	__u32 request_size;
	__u32 response_size;
};

/* /dev/qcom_widevine */
#define QCOM_WIDEVINE_START _IO('w', 0)
#define QCOM_WIDEVINE_EXCHANGE _IOW('w', 1, struct qcom_widevine_exchange)

struct qcom_qsee_listener {
	__u32 id;
	__u32 size;
};

struct qcom_qsee_message {
	__aligned_u64 buffer;
	__u32 size;
	__u32 reserved;
};

/* /dev/qcom_qsee_listener: one listener for each open file */
#define QCOM_QSEE_LISTENER_REGISTER _IOW('w', 16, struct qcom_qsee_listener)
#define QCOM_QSEE_LISTENER_RECEIVE _IOW('w', 17, struct qcom_qsee_message)
#define QCOM_QSEE_LISTENER_RESPOND _IOW('w', 18, struct qcom_qsee_message)

#endif
