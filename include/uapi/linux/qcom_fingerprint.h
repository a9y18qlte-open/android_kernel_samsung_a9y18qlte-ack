/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QCOM_FINGERPRINT_H
#define _UAPI_LINUX_QCOM_FINGERPRINT_H

#include <linux/ioctl.h>
#include <linux/types.h>

enum qcom_fingerprint_app {
	QCOM_FINGERPRINT_DUALFP = 1,
	QCOM_FINGERPRINT_AUTHHAT,
	QCOM_FINGERPRINT_SKEYMAST_AUTHHAT,
};

#define QCOM_FINGERPRINT_BUFFER_SIZE (2U * 1024U * 1024U)

struct qcom_fingerprint_exchange {
	__aligned_u64 request;
	__aligned_u64 response;
	__u32 request_size;
	__u32 response_size;
};

#define QCOM_FINGERPRINT_START _IOW('f', 0, __u32)
#define QCOM_FINGERPRINT_EXCHANGE _IOW('f', 1, struct qcom_fingerprint_exchange)

#endif
