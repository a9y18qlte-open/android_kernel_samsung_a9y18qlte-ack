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

/* Every buffer from QCOM_WIDEVINE_ALLOCATE has this size. */
#define QCOM_WIDEVINE_SHARED_SIZE (4U * 1024U * 1024U)
#define QCOM_WIDEVINE_MAX_BUFFERS 4

/*
 * A buffer comes from QCOM_WIDEVINE_ALLOCATE or from the dma-heap
 * qcom,cp-bitstream. The request takes the 64-bit address of a contiguous
 * buffer, else a packed list of 64-bit addresses and 32-bit sizes.
 */
struct qcom_widevine_buffer {
	__s32 fd;		/* see below, negative if unused */
	__u32 offset;		/* where the request takes the 64-bit address */
};

struct qcom_widevine_shared_exchange {
	struct qcom_widevine_exchange exchange;
	struct qcom_widevine_buffer buffers[QCOM_WIDEVINE_MAX_BUFFERS];
};

/* /dev/qcom_widevine */
#define QCOM_WIDEVINE_START _IO('w', 0)
#define QCOM_WIDEVINE_EXCHANGE _IOW('w', 1, struct qcom_widevine_exchange)
#define QCOM_WIDEVINE_EXCHANGE_SHARED _IOW('w', 2, struct qcom_widevine_shared_exchange)
/* Returns a file descriptor to map and to use in the exchange above. */
#define QCOM_WIDEVINE_ALLOCATE _IO('w', 3)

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
