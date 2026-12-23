// SPDX-License-Identifier: GPL-2.0-only
/*
 * DMA-BUF heaps for protected media on Qualcomm SoCs
 *
 * The memory of these buffers is assigned to a content protection VM. The CPU
 * must not touch it: an access is an external abort and takes the system down.
 * So there is no way to map a buffer, and memory that cannot be taken back is
 * leaked instead of freed.
 */
#include <linux/dma-buf.h>
#include <linux/dma-direct.h>
#include <linux/dma-heap.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/fcntl.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_secure_heap.h>
#include <linux/iommu.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#define SECURE_HEAP_MAX_SIZE SZ_64M

#define LOW_ORDER_GFP (GFP_USER | __GFP_ZERO)
#define HIGH_ORDER_GFP (((GFP_USER | __GFP_ZERO | __GFP_NOWARN | __GFP_NORETRY) & \
			 ~__GFP_RECLAIM) | __GFP_COMP)

static const unsigned int orders[] = { 8, 4, 0 };

struct secure_heap {
	const char *name;
	u32 vmid;
	gfp_t gfp;
	struct dma_heap *heap;
};

/*
 * The Widevine trusted application cuts the start address of an output block
 * to 32 bits when it checks the protection, so it refuses all memory above.
 */
static struct secure_heap secure_heaps[] = {
	{ .name = "qcom,cp-bitstream", .vmid = QCOM_SCM_VMID_CP_BITSTREAM, .gfp = GFP_DMA32 },
	{ .name = "qcom,cp-pixel", .vmid = QCOM_SCM_VMID_CP_PIXEL },
	{ .name = "qcom,cp-non-pixel", .vmid = QCOM_SCM_VMID_CP_NON_PIXEL },
};

struct secure_buffer {
	struct secure_heap *heap;
	struct sg_table table;
};

struct secure_attachment {
	struct sg_table table;
	bool mapped;
};

static int secure_heap_assign(struct secure_heap *heap, struct scatterlist *sg)
{
	const struct qcom_scm_vmperm perm = {
		.vmid = heap->vmid,
		.perm = QCOM_SCM_PERM_RW,
	};
	u64 owner = BIT_ULL(QCOM_SCM_VMID_HLOS);

	return qcom_scm_assign_mem(sg_phys(sg), sg->length, &owner, &perm, 1);
}

static int secure_heap_reclaim(struct secure_heap *heap, struct scatterlist *sg)
{
	const struct qcom_scm_vmperm perm = {
		.vmid = QCOM_SCM_VMID_HLOS,
		.perm = QCOM_SCM_PERM_RWX,
	};
	u64 owner = BIT_ULL(heap->vmid);

	return qcom_scm_assign_mem(sg_phys(sg), sg->length, &owner, &perm, 1);
}

static void secure_heap_free_block(struct scatterlist *sg)
{
	__free_pages(sg_page(sg), get_order(sg->length));
}

/* Take back and free the first @assigned blocks. */
static void secure_heap_release_blocks(struct secure_buffer *buffer, unsigned int assigned)
{
	struct device *dev = dma_heap_get_dev(buffer->heap->heap);
	struct scatterlist *sg;
	unsigned int i;

	for_each_sg(buffer->table.sgl, sg, assigned, i) {
		dma_addr_t addr;

		if (secure_heap_reclaim(buffer->heap, sg)) {
			pr_err("%s: leaking %u bytes that TrustZone did not return\n",
			       buffer->heap->name, sg->length);
			continue;
		}

		/* Drop lines from before the assignment, then the media data. */
		addr = phys_to_dma(dev, sg_phys(sg));
		dma_sync_single_for_cpu(dev, addr, sg->length, DMA_FROM_DEVICE);
		memset(sg_virt(sg), 0, sg->length);
		secure_heap_free_block(sg);
	}
}

static int secure_heap_attach(struct dma_buf *dmabuf, struct dma_buf_attachment *attachment)
{
	struct secure_buffer *buffer = dmabuf->priv;
	struct secure_attachment *priv;
	struct scatterlist *sg, *new_sg;
	int ret, i;

	priv = kzalloc_obj(*priv);
	if (!priv)
		return -ENOMEM;

	ret = sg_alloc_table(&priv->table, buffer->table.orig_nents, GFP_KERNEL);
	if (ret) {
		kfree(priv);
		return ret;
	}

	new_sg = priv->table.sgl;
	for_each_sgtable_sg(&buffer->table, sg, i) {
		sg_set_page(new_sg, sg_page(sg), sg->length, sg->offset);
		new_sg = sg_next(new_sg);
	}
	attachment->priv = priv;

	return 0;
}

static void secure_heap_detach(struct dma_buf *dmabuf, struct dma_buf_attachment *attachment)
{
	struct secure_attachment *priv = attachment->priv;

	sg_free_table(&priv->table);
	kfree(priv);
}

static struct sg_table *secure_heap_map(struct dma_buf_attachment *attachment,
					enum dma_data_direction direction)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(attachment->dev);
	struct secure_buffer *buffer = attachment->dmabuf->priv;
	struct secure_attachment *priv = attachment->priv;
	struct sg_table *table = &priv->table;
	struct scatterlist *sg;
	u32 vmid;
	int ret, i;

	if (!domain)
		return ERR_PTR(-EOPNOTSUPP);

	if (domain->type & __IOMMU_DOMAIN_DMA_API) {
		/*
		 * Any stream but the ones for this kind of memory makes the
		 * hypervisor reset the device.
		 */
		if (device_property_read_u32(attachment->dev, "qcom,secure-vmid", &vmid) ||
		    vmid != buffer->heap->vmid)
			return ERR_PTR(-EPERM);

		ret = dma_map_sgtable(attachment->dev, table, direction,
				      attachment->dma_map_attrs | DMA_ATTR_SKIP_CPU_SYNC);
		if (ret)
			return ERR_PTR(ret);
		priv->mapped = true;
		return table;
	}

	/*
	 * The driver manages the IOMMU itself, like the display. Keep the DMA
	 * API out of this: it could pick a bounce buffer, and then the CPU
	 * would copy protected memory.
	 */
	for_each_sgtable_sg(table, sg, i) {
		sg_dma_address(sg) = sg_phys(sg);
		sg_dma_len(sg) = sg->length;
	}
	table->nents = table->orig_nents;

	return table;
}

static void secure_heap_unmap(struct dma_buf_attachment *attachment, struct sg_table *table,
			      enum dma_data_direction direction)
{
	struct secure_attachment *priv = attachment->priv;

	if (!priv->mapped)
		return;
	dma_unmap_sgtable(attachment->dev, table, direction,
			  attachment->dma_map_attrs | DMA_ATTR_SKIP_CPU_SYNC);
	priv->mapped = false;
}

static int secure_heap_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	return -EPERM;
}

static int secure_heap_begin_cpu_access(struct dma_buf *dmabuf, enum dma_data_direction direction)
{
	return -EPERM;
}

static void secure_heap_release(struct dma_buf *dmabuf)
{
	struct secure_buffer *buffer = dmabuf->priv;

	secure_heap_release_blocks(buffer, buffer->table.orig_nents);
	sg_free_table(&buffer->table);
	kfree(buffer);
}

static const struct dma_buf_ops secure_heap_buf_ops = {
	.attach = secure_heap_attach,
	.detach = secure_heap_detach,
	.map_dma_buf = secure_heap_map,
	.unmap_dma_buf = secure_heap_unmap,
	.begin_cpu_access = secure_heap_begin_cpu_access,
	.mmap = secure_heap_mmap,
	.release = secure_heap_release,
};

/**
 * qcom_secure_heap_get_table() - get the memory of a protected buffer
 * @dmabuf: the buffer, which the caller holds a reference to
 * @vmid: set to the VM that the memory is assigned to
 *
 * Return: the physical blocks, valid as long as the reference, or NULL if the
 * buffer is not from a protected heap.
 */
const struct sg_table *qcom_secure_heap_get_table(const struct dma_buf *dmabuf, u32 *vmid)
{
	const struct secure_buffer *buffer;

	if (dmabuf->ops != &secure_heap_buf_ops)
		return NULL;

	buffer = dmabuf->priv;
	*vmid = buffer->heap->vmid;

	return &buffer->table;
}
EXPORT_SYMBOL_GPL(qcom_secure_heap_get_table);

static struct page *secure_heap_alloc_block(struct secure_heap *heap, size_t remaining,
					    unsigned int *max_order)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(orders); i++) {
		struct page *page;

		if (remaining < (PAGE_SIZE << orders[i]) || orders[i] > *max_order)
			continue;
		page = alloc_pages((orders[i] ? HIGH_ORDER_GFP : LOW_ORDER_GFP) | heap->gfp,
				   orders[i]);
		if (page) {
			*max_order = orders[i];
			return page;
		}
	}

	return NULL;
}

static struct dma_buf *secure_heap_allocate(struct dma_heap *heap, unsigned long len,
					    u32 fd_flags, u64 heap_flags)
{
	struct secure_heap *secure = dma_heap_get_drvdata(heap);
	struct device *dev = dma_heap_get_dev(heap);
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	unsigned int max_order = orders[0], blocks = 0, assigned = 0, i;
	struct secure_buffer *buffer;
	struct page *page, *next;
	struct dma_buf *dmabuf;
	struct scatterlist *sg;
	LIST_HEAD(pages);
	size_t remaining;
	int ret;

	len = PAGE_ALIGN(len);
	if (!len || len > SECURE_HEAP_MAX_SIZE)
		return ERR_PTR(-EINVAL);

	buffer = kzalloc_obj(*buffer);
	if (!buffer)
		return ERR_PTR(-ENOMEM);
	buffer->heap = secure;

	for (remaining = len; remaining; blocks++) {
		if (fatal_signal_pending(current)) {
			ret = -EINTR;
			goto free_pages;
		}
		page = secure_heap_alloc_block(secure, remaining, &max_order);
		if (!page) {
			ret = -ENOMEM;
			goto free_pages;
		}
		list_add_tail(&page->lru, &pages);
		remaining -= page_size(page);
	}

	ret = sg_alloc_table(&buffer->table, blocks, GFP_KERNEL);
	if (ret)
		goto free_pages;

	sg = buffer->table.sgl;
	list_for_each_entry_safe(page, next, &pages, lru) {
		list_del(&page->lru);
		sg_set_page(sg, page, page_size(page), 0);
		sg = sg_next(sg);
	}

	for_each_sgtable_sg(&buffer->table, sg, i) {
		/* A dirty line that is written back later would be an abort. */
		dma_sync_single_for_device(dev, phys_to_dma(dev, sg_phys(sg)), sg->length,
					   DMA_BIDIRECTIONAL);
		ret = secure_heap_assign(secure, sg);
		if (ret)
			goto release;
		assigned++;
	}

	exp_info.exp_name = secure->name;
	exp_info.ops = &secure_heap_buf_ops;
	exp_info.size = len;
	exp_info.flags = fd_flags;
	exp_info.priv = buffer;
	dmabuf = dma_buf_export(&exp_info);
	if (!IS_ERR(dmabuf))
		return dmabuf;
	ret = PTR_ERR(dmabuf);

release:
	secure_heap_release_blocks(buffer, assigned);
	for_each_sgtable_sg(&buffer->table, sg, i) {
		if (i < assigned)
			continue;
		/* The state of the block whose assignment failed is unknown. */
		if (i > assigned)
			secure_heap_free_block(sg);
		else
			pr_err("%s: leaking %u bytes after a failed assignment\n",
			       secure->name, sg->length);
	}
	sg_free_table(&buffer->table);
	kfree(buffer);
	return ERR_PTR(ret);

free_pages:
	list_for_each_entry_safe(page, next, &pages, lru) {
		list_del(&page->lru);
		__free_pages(page, compound_order(page));
	}
	kfree(buffer);
	return ERR_PTR(ret);
}

/**
 * qcom_secure_heap_alloc() - allocate protected memory for a driver
 * @vmid: the VM to assign the memory to
 * @size: size in bytes
 *
 * Return: a buffer to release with dma_buf_put(), or an error pointer.
 */
struct dma_buf *qcom_secure_heap_alloc(u32 vmid, size_t size)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(secure_heaps); i++)
		if (secure_heaps[i].vmid == vmid && secure_heaps[i].heap)
			return secure_heap_allocate(secure_heaps[i].heap, size, O_RDWR, 0);

	return ERR_PTR(-ENODEV);
}
EXPORT_SYMBOL_GPL(qcom_secure_heap_alloc);

static const struct dma_heap_ops secure_heap_ops = {
	.allocate = secure_heap_allocate,
};

/* There is no way to remove a heap, so this module cannot be unloaded. */
static int __init secure_heap_init(void)
{
	if (!qcom_scm_is_available())
		return -ENODEV;

	for (unsigned int i = 0; i < ARRAY_SIZE(secure_heaps); i++) {
		struct dma_heap_export_info exp_info = {
			.name = secure_heaps[i].name,
			.ops = &secure_heap_ops,
			.priv = &secure_heaps[i],
		};
		struct dma_heap *heap;
		int ret;

		heap = dma_heap_add(&exp_info);
		if (IS_ERR(heap)) {
			/* Nothing can undo the earlier heaps: keep them. */
			pr_err("%s: %ld\n", exp_info.name, PTR_ERR(heap));
			return i ? 0 : PTR_ERR(heap);
		}
		secure_heaps[i].heap = heap;
		ret = dma_coerce_mask_and_coherent(dma_heap_get_dev(heap), DMA_BIT_MASK(64));
		if (ret)
			pr_warn("%s: no 64-bit DMA mask: %d\n", exp_info.name, ret);
	}

	return 0;
}
module_init(secure_heap_init);

MODULE_DESCRIPTION("Qualcomm content protection DMA-BUF heaps");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_IMPORT_NS("DMA_BUF_HEAP");
MODULE_LICENSE("GPL");
