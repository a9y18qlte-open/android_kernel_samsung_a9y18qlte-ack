/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _DPU_ROT_H_
#define _DPU_ROT_H_

#include <linux/kref.h>
#include <linux/list.h>

struct device;
struct dpu_kms;
struct drm_framebuffer;
struct msm_format;

/**
 * struct dpu_rot_buf - a buffer for a rotated frame
 * @ref:	one reference for each plane state that shows it
 * @node:	entry in the list of unused buffers
 * @kms:	the display it belongs to
 * @fb:		the framebuffer, in protected memory
 */
struct dpu_rot_buf {
	struct kref ref;
	struct list_head node;
	struct dpu_kms *kms;
	struct drm_framebuffer *fb;
};

int dpu_rot_init(struct dpu_kms *dpu_kms, struct device *dev);
void dpu_rot_destroy(struct dpu_kms *dpu_kms);

bool dpu_rot_supports(struct dpu_kms *dpu_kms, struct drm_framebuffer *fb);

struct dpu_rot_buf *dpu_rot_buf_get(struct dpu_kms *dpu_kms, struct drm_framebuffer *src);
void dpu_rot_buf_put(struct dpu_rot_buf *buf);

int dpu_rot_run(struct dpu_kms *dpu_kms, struct drm_framebuffer *src,
		struct dpu_rot_buf *dst, unsigned int rotation);

#endif /* _DPU_ROT_H_ */
