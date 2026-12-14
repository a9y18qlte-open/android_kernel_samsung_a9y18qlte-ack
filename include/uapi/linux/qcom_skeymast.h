/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QCOM_SKEYMAST_H
#define _UAPI_LINUX_QCOM_SKEYMAST_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define QCOM_SKEYMAST_FRAME_SIZE 0x19080

struct qcom_skeymast_exchange {
	__aligned_u64 request;
	__aligned_u64 response;
	__u32 request_size;
	__u32 response_size;
};

#define QCOM_SKEYMAST_EXCHANGE _IOW('K', 0x00, struct qcom_skeymast_exchange)

#endif
