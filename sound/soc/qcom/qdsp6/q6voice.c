// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <dt-bindings/sound/qcom,q6dsp-lpass-ports.h>
#include "q6afe.h"
#include "q6core.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_TOPOLOGY_ID_NONE			0x00010F70
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77

#define Q6VOICE_CAL_MAX_COL_INFO			324
#define Q6VOICE_CAL_MAX_DATA_SIZE			(256 * 1024)

enum q6voice_cal_type {
	Q6VOICE_CAL_CVP_DEV_CFG = 0,
	Q6VOICE_CAL_CVP_STAT    = 1,
	Q6VOICE_CAL_CVP_VOL     = 2,
	Q6VOICE_CAL_CVS_STAT    = 3,
	Q6VOICE_CAL_MAX         = 4,
	Q6VOICE_CAL_AVCS_TOPO   = 4,
};

struct q6voice_cal_blob_uapi {
	u32 cal_type;
	u32 data_size;
	u64 data_ptr;
	u32 col_info_size;
	u8  col_info[Q6VOICE_CAL_MAX_COL_INFO];
};

struct q6voice_cal_topo_uapi {
	u32 tx_topo;
	u32 rx_topo;
};

#define Q6VOICE_IOCTL_MAGIC		'V'
#define Q6VOICE_IOCTL_SET_CAL		_IOW(Q6VOICE_IOCTL_MAGIC, 1, struct q6voice_cal_blob_uapi)
#define Q6VOICE_IOCTL_SET_VOL_STEP	_IOW(Q6VOICE_IOCTL_MAGIC, 2, u32)
#define Q6VOICE_IOCTL_APPLY_CAL		_IO(Q6VOICE_IOCTL_MAGIC, 3)
#define Q6VOICE_IOCTL_SET_TOPO		_IOW(Q6VOICE_IOCTL_MAGIC, 4, struct q6voice_cal_topo_uapi)
#define Q6VOICE_IOCTL_SET_TX_MUTE	_IOW(Q6VOICE_IOCTL_MAGIC, 5, u32)

struct q6voice_cal_entry {
	void *vaddr;
	dma_addr_t paddr;
	u32 alloc_size;
	u32 data_size;
	u32 col_info_size;
	u8 col_info[Q6VOICE_CAL_MAX_COL_INFO];
	bool valid;
};

struct q6voice_imemory_table {
	u32 next_lsw;
	u32 next_msw;
	u32 next_size;
	u32 blk_lsw;
	u32 blk_msw;
	u32 blk_size;
} __packed;

static DEFINE_MUTEX(q6voice_cal_lock);
static struct {
	struct q6voice *voice;
	struct q6voice_cal_entry entries[Q6VOICE_CAL_MAX];
	struct q6voice_imemory_table *memtable;
	dma_addr_t memtable_paddr;
	u32 vol_step;
	u32 tx_topo;
	u32 rx_topo;
	bool tx_mute;
} q6voice_cal = {
	.vol_step = 0,
};

static struct miscdevice q6voice_cal_misc;
static struct device *q6voice_cal_dev;

struct q6voice_path_runtime {
	struct q6voice_session *sessions[Q6VOICE_SERVICE_COUNT];
	unsigned int started;
	bool recording;
	u32 cal_handles[Q6VOICE_CAL_MAX];
};

struct q6voice_path {
	struct q6voice *v;

	enum q6voice_path_type type;
	int tx_port, rx_port;
	u32 tx_topo, rx_topo;
	/* Serialize access to voice path session */
	struct mutex lock;
	struct q6voice_path_runtime *runtime;
};

struct q6voice {
	struct device *dev;
	bool cvd_v2_2;
	bool cvd_v2_3;
	struct q6voice_path paths[Q6VOICE_PATH_COUNT];
	bool record;	/* calls are recorded */
};

static void q6voice_register_cal(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	struct q6voice_session *cvs = p->runtime->sessions[Q6VOICE_SERVICE_CVS];
	int i, ret;

	mutex_lock(&q6voice_cal_lock);
	if (!q6voice_cal.memtable)
		goto out;

	for (i = 0; i < Q6VOICE_CAL_MAX; i++) {
		struct q6voice_cal_entry *e = &q6voice_cal.entries[i];
		u32 handle = 0;

		if (!e->valid || !e->vaddr || !e->data_size)
			continue;

		u64 sid_table_paddr = (u64)q6voice_cal.memtable_paddr | BIT_ULL(32);
		u64 sid_buf_paddr = (u64)e->paddr | BIT_ULL(32);

		q6voice_cal.memtable->next_lsw = 0;
		q6voice_cal.memtable->next_msw = 0;
		q6voice_cal.memtable->next_size = 0;
		q6voice_cal.memtable->blk_lsw = lower_32_bits(sid_buf_paddr);
		q6voice_cal.memtable->blk_msw = upper_32_bits(sid_buf_paddr);
		q6voice_cal.memtable->blk_size = PAGE_ALIGN(e->data_size);
		dma_sync_single_for_device(q6voice_cal_dev,
					   q6voice_cal.memtable_paddr,
					   sizeof(*q6voice_cal.memtable),
					   DMA_TO_DEVICE);

		dev_dbg(dev, "cal[%d] map_physical: table=%#llx buf=%#llx sz=%u\n",
			i, sid_table_paddr, sid_buf_paddr, e->data_size);
		ret = q6mvm_map_physical(mvm, sid_table_paddr,
					 sizeof(*q6voice_cal.memtable), &handle);
		if (ret || !handle) {
			dev_err(dev, "cal[%d] map_physical failed: %d\n", i, ret);
			continue;
		}
		p->runtime->cal_handles[i] = handle;

		switch (i) {
		case Q6VOICE_CAL_CVS_STAT:
			if (cvs)
				ret = q6cvs_register_cal(cvs, handle,
							 sid_buf_paddr,
							 e->data_size,
							 e->col_info,
							 e->col_info_size);
			break;
		case Q6VOICE_CAL_CVP_DEV_CFG:
			ret = q6cvp_register_dev_cfg(cvp, handle,
						     sid_buf_paddr,
						     e->data_size);
			break;
		case Q6VOICE_CAL_CVP_STAT:
			ret = q6cvp_register_cal(cvp, handle, sid_buf_paddr,
						 e->data_size, e->col_info,
						 e->col_info_size);
			break;
		case Q6VOICE_CAL_CVP_VOL:
			ret = q6cvp_register_vol_cal(cvp, handle,
						     sid_buf_paddr,
						     e->data_size, e->col_info,
						     e->col_info_size);
			break;
		}
		dev_dbg(dev, "cal[%d] register: handle=%#x ret=%d\n", i, handle, ret);
		if (ret)
			dev_err(dev, "cal[%d] register failed: %d\n", i, ret);
	}
out:
	mutex_unlock(&q6voice_cal_lock);
}

static void q6voice_deregister_cal(struct q6voice_path *p)
{
	struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	struct q6voice_session *cvs = p->runtime->sessions[Q6VOICE_SERVICE_CVS];
	int i;

	if (p->runtime->cal_handles[Q6VOICE_CAL_CVP_VOL] && cvp)
		q6cvp_deregister_vol_cal(cvp);
	if (p->runtime->cal_handles[Q6VOICE_CAL_CVP_STAT] && cvp)
		q6cvp_deregister_cal(cvp);
	if (p->runtime->cal_handles[Q6VOICE_CAL_CVP_DEV_CFG] && cvp)
		q6cvp_deregister_dev_cfg(cvp);
	if (p->runtime->cal_handles[Q6VOICE_CAL_CVS_STAT] && cvs)
		q6cvs_deregister_cal(cvs);

	for (i = 0; i < Q6VOICE_CAL_MAX; i++) {
		if (p->runtime->cal_handles[i] && mvm) {
			q6mvm_unmap(mvm, p->runtime->cal_handles[i]);
			p->runtime->cal_handles[i] = 0;
		}
	}
}

static inline struct q6voice_session *session_create(enum q6voice_path_type type,
						     int tx_port, int rx_port,
						     u32 tx_topo, u32 rx_topo)
{
	return q6cvp_session_create(type, tx_port, rx_port, tx_topo, rx_topo);
}

static struct q6voice_session *session_create_v3(enum q6voice_path_type type,
						 int tx_port, int rx_port,
						 u32 tx_topo, u32 rx_topo,
						 bool send_media_format)
{
	struct q6voice_session *cvp;

	cvp = q6cvp_session_create_v3(type, tx_port, rx_port, tx_topo, rx_topo);
	if (cvp == NULL)
		return NULL;

	if (send_media_format) {
		q6cvp_send_channel_info(cvp, false);
		q6cvp_send_channel_info(cvp, true);
		q6cvp_send_media_format(cvp, rx_port, false);
		q6cvp_send_media_format(cvp, tx_port, true);
	} else {
		/* Bluetooth has one microphone, the built-in path has two */
		q6cvp_send_dev_channels(cvp, tx_port == q6afe_get_port_id(SLIMBUS_7_TX) ? 1 : 2, 1);
	}

	q6cvp_topology_commit(cvp);

	return cvp;
}

/* Must be called with the path locked and its sessions running */
static int q6voice_path_record(struct q6voice_path *p, bool record)
{
	struct q6voice_session *cvs = p->runtime->sessions[Q6VOICE_SERVICE_CVS];
	int ret;

	if (p->runtime->recording == record)
		return 0;
	if (!cvs)
		return -ENODEV;

	ret = q6cvs_record(cvs, record, q6afe_get_port_id(VOICE_RECORD_TX));
	if (ret) {
		dev_err(p->v->dev, "failed to %s recording path %d: %d\n",
			record ? "start" : "stop", p->type, ret);
		return ret;
	}
	p->runtime->recording = record;

	return 0;
}

static int q6voice_path_start(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm, *cvs, *cvp;
	int ret;

	dev_dbg(dev, "start path %d\n", p->type);

	mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	if (!mvm) {
		mvm = q6mvm_session_create(p->type);
		if (IS_ERR(mvm))
			return PTR_ERR(mvm);
		p->runtime->sessions[Q6VOICE_SERVICE_MVM] = mvm;
	}

	cvs = p->runtime->sessions[Q6VOICE_SERVICE_CVS];
	if (!cvs) {
		cvs = q6cvs_session_create(p->type);
		if (IS_ERR(cvs)) {
			dev_err(dev, "q6cvs_session_create failed: %ld\n", PTR_ERR(cvs));
			cvs = NULL;
		} else {
			p->runtime->sessions[Q6VOICE_SERVICE_CVS] = cvs;
		}
	}

	cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	if (!cvp) {
		u32 tx_topo = q6voice_cal.tx_topo ? q6voice_cal.tx_topo : p->tx_topo;
		u32 rx_topo = q6voice_cal.rx_topo ? q6voice_cal.rx_topo : p->rx_topo;

		if (p->v->cvd_v2_3 || p->v->cvd_v2_2)
			cvp = session_create_v3(p->type,
						q6afe_get_port_id(p->tx_port),
						q6afe_get_port_id(p->rx_port),
						tx_topo, rx_topo,
						p->v->cvd_v2_3);
		else
			cvp = session_create(p->type,
					     q6afe_get_port_id(p->tx_port),
					     q6afe_get_port_id(p->rx_port),
					     tx_topo, rx_topo);

		if (IS_ERR(cvp))
			return PTR_ERR(cvp);
		p->runtime->sessions[Q6VOICE_SERVICE_CVP] = cvp;
	}

	q6voice_register_cal(p);

	ret = q6cvp_enable(cvp, true);
	if (ret) {
		dev_err(dev, "failed to enable cvp: %d\n", ret);
		goto cvp_err;
	}

	if (p->runtime->cal_handles[Q6VOICE_CAL_CVP_VOL]) {
		ret = q6cvp_set_vol_step(cvp, q6voice_cal.vol_step);
		if (ret)
			dev_err(dev, "failed to set vol step %u: %d\n",
				q6voice_cal.vol_step, ret);
	}

	ret = q6mvm_attach(mvm, cvp, true);
	if (ret) {
		dev_err(dev, "failed to attach cvp to mvm: %d\n", ret);
		goto attach_err;
	}

	q6cvp_mute(cvp, 0, q6voice_cal.tx_mute);
	q6cvp_mute(cvp, 1, false);
	if (cvs) {
		q6cvs_mute(cvs, 0, q6voice_cal.tx_mute);
		q6cvs_mute(cvs, 1, false);
	}

	ret = q6mvm_start(mvm, true);
	if (ret) {
		dev_err(dev, "failed to start voice: %d\n", ret);
		goto start_err;
	}

	/* The call goes on without a recording if this fails */
	if (READ_ONCE(p->v->record))
		q6voice_path_record(p, true);

	return ret;

start_err:
	q6mvm_start(mvm, false);
attach_err:
	q6mvm_attach(mvm, cvp, false);
cvp_err:
	q6cvp_enable(cvp, false);
	return ret;
}

int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime) {
		p->runtime = kzalloc(sizeof(*p), GFP_KERNEL);
		if (!p->runtime) {
			ret = -ENOMEM;
			goto out;
		}
	}

	if (p->runtime->started & BIT(capture))
		goto out;

	p->runtime->started |= BIT(capture);

	/* FIXME: For now we only start if both RX/TX are active */
	if (p->runtime->started != 3)
		goto out;

	ret = q6voice_path_start(p);
	if (ret) {
		p->runtime->started &= ~BIT(capture);
		dev_err(v->dev, "failed to start path %d: %d\n", path, ret);
		goto out;
	}

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_start);

static void q6voice_path_stop(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	int ret;

	dev_dbg(dev, "stop path %d\n", p->type);

	q6voice_path_record(p, false);
	p->runtime->recording = false;

	ret = q6mvm_start(mvm, false);
	if (ret)
		dev_err(dev, "failed to stop voice: %d\n", ret);

	ret = q6mvm_attach(mvm, cvp, false);
	if (ret)
		dev_err(dev, "failed to detach cvp from mvm: %d\n", ret);

	ret = q6cvp_enable(cvp, false);
	if (ret)
		dev_err(dev, "failed to disable cvp: %d\n", ret);

	q6voice_deregister_cal(p);
}

static void q6voice_path_destroy(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	enum q6voice_service_type svc;

	for (svc = 0; svc < Q6VOICE_SERVICE_COUNT; ++svc) {
		if (runtime->sessions[svc])
			q6voice_session_release(runtime->sessions[svc]);
	}

	p->runtime = NULL;
	kfree(runtime);
}

int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime || !(p->runtime->started & BIT(capture)))
		goto out;

	if (p->runtime->started == 3)
		q6voice_path_stop(p);

	p->runtime->started &= ~BIT(capture);

	if (p->runtime->started == 0)
		q6voice_path_destroy(p);

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_stop);

static void q6voice_cal_release(void)
{
	struct device *dev = q6voice_cal_dev;
	int i;

	if (!dev)
		return;

	for (i = 0; i < Q6VOICE_CAL_MAX; i++) {
		struct q6voice_cal_entry *e = &q6voice_cal.entries[i];

		if (e->vaddr) {
			dma_unmap_single(dev, e->paddr, e->alloc_size, DMA_TO_DEVICE);
			free_pages_exact(e->vaddr, e->alloc_size);
			e->vaddr = NULL;
			e->alloc_size = 0;
			e->valid = false;
		}
	}
	if (q6voice_cal.memtable) {
		dma_unmap_single(dev, q6voice_cal.memtable_paddr, PAGE_SIZE, DMA_TO_DEVICE);
		free_pages_exact(q6voice_cal.memtable, PAGE_SIZE);
		q6voice_cal.memtable = NULL;
	}
	q6voice_cal_dev = NULL;
}

static void q6voice_free(void *data)
{
	struct q6voice *v = data;
	enum q6voice_path_type path;

	mutex_lock(&q6voice_cal_lock);
	if (q6voice_cal.voice == v)
		q6voice_cal.voice = NULL;
	if (q6voice_cal_dev == v->dev)
		q6voice_cal_release();
	mutex_unlock(&q6voice_cal_lock);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime) {
			dev_warn(v->dev,
				 "q6voice_remove() called while path %d is active\n",
				 path);

			if (p->runtime->started == 3)
				q6voice_path_stop(p);
			q6voice_path_destroy(p);
		}
		mutex_unlock(&p->lock);
		mutex_destroy(&p->lock);
	}
}

struct q6voice *q6voice_create(struct device *dev, bool cvd_v2_2, bool cvd_v2_3)
{
	struct q6voice *v;
	enum q6voice_path_type path;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return ERR_PTR(-ENOMEM);

	v->dev = dev;
	v->cvd_v2_2 = cvd_v2_2;
	v->cvd_v2_3 = cvd_v2_3;

	mutex_lock(&q6voice_cal_lock);
	if (q6voice_cal.voice == v)
		q6voice_cal.voice = NULL;
	mutex_unlock(&q6voice_cal_lock);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		p->v = v;
		p->type = path;
		p->tx_topo = VSS_IVOCPROC_TOPOLOGY_ID_NONE;
		p->rx_topo = VSS_IVOCPROC_TOPOLOGY_ID_NONE;
		mutex_init(&p->lock);
	}

	ret = devm_add_action(dev, q6voice_free, v);
	if (ret)
		return ERR_PTR(ret);

	mutex_lock(&q6voice_cal_lock);
	q6voice_cal.voice = v;
	if (!q6voice_cal_dev)
		q6voice_cal_dev = dev;
	mutex_unlock(&q6voice_cal_lock);

	return v;
}
EXPORT_SYMBOL_GPL(q6voice_create);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_port;
	else
		return p->rx_port;
}
EXPORT_SYMBOL_GPL(q6voice_get_port);

void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		p->tx_port = index;
	else
		p->rx_port = index;
}
EXPORT_SYMBOL_GPL(q6voice_set_port);

bool q6voice_get_record(struct q6voice *v)
{
	return READ_ONCE(v->record);
}
EXPORT_SYMBOL_GPL(q6voice_get_record);

/* Applies to the running call and to every call that starts later */
int q6voice_set_record(struct q6voice *v, bool record)
{
	enum q6voice_path_type path;
	int ret = 0;

	WRITE_ONCE(v->record, record);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime && p->runtime->started == 3)
			ret = q6voice_path_record(p, record) ?: ret;
		mutex_unlock(&p->lock);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_set_record);

u32 q6voice_get_topology(struct q6voice *v, enum q6voice_path_type path,
			 bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_topo;
	else
		return p->rx_topo;
}
EXPORT_SYMBOL_GPL(q6voice_get_topology);

void q6voice_set_topology(struct q6voice *v, enum q6voice_path_type path,
			  bool capture, u32 topo)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		p->tx_topo = topo;
	else
		p->rx_topo = topo;
}
EXPORT_SYMBOL_GPL(q6voice_set_topology);


static int q6voice_cal_set_blob(struct q6voice_cal_blob_uapi __user *arg)
{
	struct q6voice_cal_blob_uapi req;
	struct q6voice_cal_entry *e;
	struct device *dev;
	u32 alloc_sz;

	mutex_lock(&q6voice_cal_lock);
	dev = q6voice_cal_dev;
	mutex_unlock(&q6voice_cal_lock);
	if (!dev)
		return -ENODEV;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;

	/* No data: the device has no calibration, drop the previous device's */
	if (!req.data_size && req.cal_type < Q6VOICE_CAL_MAX) {
		mutex_lock(&q6voice_cal_lock);
		q6voice_cal.entries[req.cal_type].valid = false;
		mutex_unlock(&q6voice_cal_lock);
		return 0;
	}

	if (!req.data_size || req.data_size > Q6VOICE_CAL_MAX_DATA_SIZE ||
	    req.col_info_size > Q6VOICE_CAL_MAX_COL_INFO)
		return -EINVAL;

	if (req.cal_type == Q6VOICE_CAL_AVCS_TOPO) {
		void *vaddr;
		dma_addr_t paddr;
		int rc;

		alloc_sz = PAGE_ALIGN(req.data_size);
		dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
		vaddr = alloc_pages_exact(alloc_sz, GFP_KERNEL | GFP_DMA32);
		if (!vaddr)
			return -ENOMEM;
		memset(vaddr, 0, alloc_sz);
		if (copy_from_user(vaddr, u64_to_user_ptr(req.data_ptr), req.data_size)) {
			free_pages_exact(vaddr, alloc_sz);
			return -EFAULT;
		}
		paddr = dma_map_single(dev, vaddr, alloc_sz, DMA_TO_DEVICE);
		if (dma_mapping_error(dev, paddr)) {
			free_pages_exact(vaddr, alloc_sz);
			return -ENOMEM;
		}
		dma_sync_single_for_device(dev, paddr, alloc_sz, DMA_TO_DEVICE);
		rc = q6core_register_topologies((phys_addr_t)paddr | BIT_ULL(32),
						req.data_size);
		dma_unmap_single(dev, paddr, alloc_sz, DMA_TO_DEVICE);
		free_pages_exact(vaddr, alloc_sz);
		dev_dbg(dev, "avcs register_topologies(%u bytes): %d\n", req.data_size, rc);
		return rc;
	}

	if (req.cal_type >= Q6VOICE_CAL_MAX)
		return -EINVAL;

	alloc_sz = PAGE_ALIGN(req.data_size);

	mutex_lock(&q6voice_cal_lock);
	if (!q6voice_cal.memtable) {
		dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
		q6voice_cal.memtable = alloc_pages_exact(PAGE_SIZE, GFP_KERNEL | GFP_DMA32);
		if (!q6voice_cal.memtable) {
			mutex_unlock(&q6voice_cal_lock);
			return -ENOMEM;
		}
		memset(q6voice_cal.memtable, 0, PAGE_SIZE);
		q6voice_cal.memtable_paddr = dma_map_single(dev, q6voice_cal.memtable,
							    PAGE_SIZE, DMA_TO_DEVICE);
		if (dma_mapping_error(dev, q6voice_cal.memtable_paddr)) {
			free_pages_exact(q6voice_cal.memtable, PAGE_SIZE);
			q6voice_cal.memtable = NULL;
			mutex_unlock(&q6voice_cal_lock);
			return -ENOMEM;
		}
	}

	e = &q6voice_cal.entries[req.cal_type];
	if (e->vaddr && e->alloc_size < alloc_sz) {
		dma_unmap_single(dev, e->paddr, e->alloc_size, DMA_TO_DEVICE);
		free_pages_exact(e->vaddr, e->alloc_size);
		e->vaddr = NULL;
		e->alloc_size = 0;
	}
	if (!e->vaddr) {
		e->vaddr = alloc_pages_exact(alloc_sz, GFP_KERNEL | GFP_DMA32);
		if (!e->vaddr) {
			e->valid = false;
			mutex_unlock(&q6voice_cal_lock);
			return -ENOMEM;
		}
		memset(e->vaddr, 0, alloc_sz);
		e->paddr = dma_map_single(dev, e->vaddr, alloc_sz, DMA_TO_DEVICE);
		if (dma_mapping_error(dev, e->paddr)) {
			free_pages_exact(e->vaddr, alloc_sz);
			e->vaddr = NULL;
			e->valid = false;
			mutex_unlock(&q6voice_cal_lock);
			return -ENOMEM;
		}
		e->alloc_size = alloc_sz;
	}

	dma_sync_single_for_cpu(dev, e->paddr, alloc_sz, DMA_TO_DEVICE);
	if (copy_from_user(e->vaddr, u64_to_user_ptr(req.data_ptr), req.data_size)) {
		e->valid = false;
		mutex_unlock(&q6voice_cal_lock);
		return -EFAULT;
	}
	dma_sync_single_for_device(dev, e->paddr, alloc_sz, DMA_TO_DEVICE);

	e->data_size = req.data_size;
	e->col_info_size = req.col_info_size;
	if (req.col_info_size)
		memcpy(e->col_info, req.col_info, req.col_info_size);
	e->valid = true;
	mutex_unlock(&q6voice_cal_lock);
	return 0;
}

static int q6voice_cal_set_vol(u32 step)
{
	struct q6voice *v;
	enum q6voice_path_type path;

	mutex_lock(&q6voice_cal_lock);
	q6voice_cal.vol_step = step;
	v = q6voice_cal.voice;
	mutex_unlock(&q6voice_cal_lock);

	if (!v)
		return 0;

	for (path = 0; path < Q6VOICE_PATH_COUNT; path++) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime && p->runtime->started == 3 &&
		    p->runtime->sessions[Q6VOICE_SERVICE_CVP] &&
		    p->runtime->sessions[Q6VOICE_SERVICE_MVM] &&
		    p->runtime->cal_handles[Q6VOICE_CAL_CVP_VOL]) {
			struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
			struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
			int ret;

			ret = q6cvp_set_vol_step(cvp, step);
			if (ret) {
				q6mvm_start(mvm, false);
				ret = q6cvp_set_vol_step(cvp, step);
				q6mvm_start(mvm, true);
			}
			if (ret)
				dev_err(v->dev, "cal set_vol(%u) failed: %d\n", step, ret);
		}
		mutex_unlock(&p->lock);
	}
	return 0;
}

static int q6voice_cal_apply(void)
{
	struct q6voice *v;
	enum q6voice_path_type path;

	mutex_lock(&q6voice_cal_lock);
	v = q6voice_cal.voice;
	mutex_unlock(&q6voice_cal_lock);

	if (!v)
		return 0;

	for (path = 0; path < Q6VOICE_PATH_COUNT; path++) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime && p->runtime->started == 3) {
			struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
			struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
			struct q6voice_session *cvs = p->runtime->sessions[Q6VOICE_SERVICE_CVS];

			q6mvm_start(mvm, false);
			q6mvm_attach(mvm, cvp, false);
			q6cvp_enable(cvp, false);
			q6voice_deregister_cal(p);

			/* Recreate CVP session if topology changed */
			if (q6voice_cal.tx_topo || q6voice_cal.rx_topo) {
				u32 tx_topo = q6voice_cal.tx_topo ? q6voice_cal.tx_topo : p->tx_topo;
				u32 rx_topo = q6voice_cal.rx_topo ? q6voice_cal.rx_topo : p->rx_topo;
				struct q6voice_session *new_cvp;

				q6voice_session_release(cvp);
				p->runtime->sessions[Q6VOICE_SERVICE_CVP] = NULL;
				new_cvp = session_create_v3(p->type,
							    q6afe_get_port_id(p->tx_port),
							    q6afe_get_port_id(p->rx_port),
							    tx_topo, rx_topo,
							    p->v->cvd_v2_3);
				if (!IS_ERR(new_cvp)) {
					cvp = new_cvp;
					p->runtime->sessions[Q6VOICE_SERVICE_CVP] = cvp;
				} else {
					cvp = NULL;
				}
			}

			if (cvp) {
				q6voice_register_cal(p);
				q6cvp_enable(cvp, true);
				if (p->runtime->cal_handles[Q6VOICE_CAL_CVP_VOL])
					q6cvp_set_vol_step(cvp, q6voice_cal.vol_step);
				q6mvm_attach(mvm, cvp, true);
				q6cvp_mute(cvp, 0, q6voice_cal.tx_mute);
				q6cvp_mute(cvp, 1, false);
				if (cvs) {
					q6cvs_mute(cvs, 0, q6voice_cal.tx_mute);
					q6cvs_mute(cvs, 1, false);
				}
				q6mvm_start(mvm, true);
			}
		}
		mutex_unlock(&p->lock);
	}
	return 0;
}

static int q6voice_cal_set_tx_mute(bool mute)
{
	struct q6voice *v;
	enum q6voice_path_type path;

	mutex_lock(&q6voice_cal_lock);
	q6voice_cal.tx_mute = mute;
	v = q6voice_cal.voice;
	mutex_unlock(&q6voice_cal_lock);

	if (!v)
		return 0;

	for (path = 0; path < Q6VOICE_PATH_COUNT; path++) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime && p->runtime->started == 3) {
			struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
			struct q6voice_session *cvs = p->runtime->sessions[Q6VOICE_SERVICE_CVS];

			if (cvp)
				q6cvp_mute(cvp, 0, mute);
			if (cvs)
				q6cvs_mute(cvs, 0, mute);
		}
		mutex_unlock(&p->lock);
	}
	return 0;
}

static long q6voice_cal_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	switch (cmd) {
	case Q6VOICE_IOCTL_SET_CAL:
		return q6voice_cal_set_blob((struct q6voice_cal_blob_uapi __user *)arg);
	case Q6VOICE_IOCTL_SET_VOL_STEP: {
		u32 step;

		if (copy_from_user(&step, (u32 __user *)arg, sizeof(step)))
			return -EFAULT;
		return q6voice_cal_set_vol(step);
	}
	case Q6VOICE_IOCTL_APPLY_CAL:
		return q6voice_cal_apply();
	case Q6VOICE_IOCTL_SET_TX_MUTE: {
		u32 mute;

		if (copy_from_user(&mute, (u32 __user *)arg, sizeof(mute)))
			return -EFAULT;
		return q6voice_cal_set_tx_mute(mute != 0);
	}
	case Q6VOICE_IOCTL_SET_TOPO: {
		struct q6voice_cal_topo_uapi topo;

		if (copy_from_user(&topo, (void __user *)arg, sizeof(topo)))
			return -EFAULT;
		mutex_lock(&q6voice_cal_lock);
		q6voice_cal.tx_topo = topo.tx_topo;
		q6voice_cal.rx_topo = topo.rx_topo;
		mutex_unlock(&q6voice_cal_lock);
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

static const struct file_operations q6voice_cal_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = q6voice_cal_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice q6voice_cal_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "q6voice_cal",
	.fops = &q6voice_cal_fops,
	.mode = 0660,
};

static int __init q6voice_init(void)
{
	return misc_register(&q6voice_cal_misc);
}
module_init(q6voice_init);

static void __exit q6voice_exit(void)
{
	mutex_lock(&q6voice_cal_lock);
	q6voice_cal_release();
	mutex_unlock(&q6voice_cal_lock);
	misc_deregister(&q6voice_cal_misc);
}
module_exit(q6voice_exit);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice driver");
MODULE_LICENSE("GPL v2");
