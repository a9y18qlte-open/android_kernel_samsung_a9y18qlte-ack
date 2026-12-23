/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __QCOM_SECURE_HEAP_H
#define __QCOM_SECURE_HEAP_H

#include <linux/err.h>
#include <linux/types.h>

struct dma_buf;
struct sg_table;

#if IS_ENABLED(CONFIG_DMABUF_HEAPS_QCOM_SECURE)
struct dma_buf *qcom_secure_heap_alloc(u32 vmid, size_t size);
const struct sg_table *qcom_secure_heap_get_table(const struct dma_buf *dmabuf, u32 *vmid);
#else
static inline struct dma_buf *qcom_secure_heap_alloc(u32 vmid, size_t size)
{
	return ERR_PTR(-EOPNOTSUPP);
}

static inline const struct sg_table *
qcom_secure_heap_get_table(const struct dma_buf *dmabuf, u32 *vmid)
{
	return NULL;
}
#endif

#endif
