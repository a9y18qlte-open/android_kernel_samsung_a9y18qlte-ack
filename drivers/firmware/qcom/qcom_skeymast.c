// SPDX-License-Identifier: GPL-2.0-only
#include <linux/anon_inodes.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/elf.h>
#include <linux/file.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_secure_heap.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/kernel_read_file.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/pm_wakeup.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <uapi/linux/qcom_fingerprint.h>
#include <uapi/linux/qcom_qsee.h>
#include <uapi/linux/qcom_skeymast.h>

#include "qcom_scm.h"

#define SKEYMAST_IMAGE_SIZE SZ_2M
#define SKEYMAST_SGLIST_SIZE 32
#define QSEE_SGLIST_CONTIGUOUS BIT(31)
#define QSEE_SGLIST_64BIT BIT(30)
#define QSEE_OWNER_OS 50
#define QSEE_OWNER_APPS 48
#define QSEE_APP_MGR 1
#define QSEE_LISTENER_MGR 2
#define QSEE_LISTENER_DEREGISTER 2
#define QSEE_LISTENER_REGISTER 6
#define QSEE_APP_START 1
#define QSEE_APP_SHUTDOWN 2
#define QSEE_LOAD_COMMON 7
#define QSEE_APP_SEND_SGLIST 6
#define QSEE_SGLIST_FEATURE 15
#define QSEE_SGLIST_MIN_VERSION 0x400000

static DEFINE_MUTEX(skeymast_lock);
static struct qcom_tzmem_pool *skeymast_pool;
static struct qcom_tzmem_pool *fingerprint_firmware_pool;
static struct qcom_tzmem_pool *fingerprint_io_pool;
static u32 fingerprint_dualfp_id;
static u32 fingerprint_authhat_id;
static unsigned int fingerprint_dualfp_users;
static unsigned int fingerprint_authhat_users;
static bool fingerprint_common_loaded;
static u32 widevine_id;
static unsigned int widevine_users;

struct fingerprint_session {
	u32 app_id;
	u32 *loaded_id;
	unsigned int *users;
	bool skeymast_authhat;
	bool listeners;
};
static bool common_loaded;
static bool stopped_on_listener;
static u32 skeymast_app_id;

static ssize_t skeymast_read_firmware(const char *path, void *dest, size_t room)
{
	void *firmware = NULL;
	ssize_t size;

	size = kernel_read_file_from_path(path, 0, &firmware, room, NULL,
					 READING_FIRMWARE);
	if (size > 0)
		memcpy(dest, firmware, size);
	vfree(firmware);

	return size;
}

/* Only calls for apps that may use the listeners get them. */
static int qsee_call(const struct qcom_scm_desc *desc, u32 *app_id, bool listeners)
{
	return listeners ? qcom_scm_qsee_call_listeners(desc, app_id) :
			   qcom_scm_skeymast_call(desc, app_id);
}

static int qsee_load_signed_app(const char *name, u32 command, u32 *app_id,
				bool is_64_bit, bool listeners)
{
	struct qcom_scm_desc desc = {
		.owner = QSEE_OWNER_OS,
		.svc = QSEE_APP_MGR,
		.cmd = command,
		.arginfo = QCOM_SCM_ARGS(3, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL),
		.allow_positive_status = true,
	};
	struct qcom_tzmem_pool *pool = is_64_bit ? fingerprint_firmware_pool : skeymast_pool;
	void *image __free(qcom_tzmem) = qcom_tzmem_alloc(pool,
							 SKEYMAST_IMAGE_SIZE,
							 GFP_KERNEL);
	const struct elf32_hdr *elf32 = image;
	const struct elf64_hdr *elf64 = image;
	const u8 *ident = image;
	char path[96];
	phys_addr_t phys;
	unsigned int segments, header_size;
	u64 first_header;
	size_t used;
	ssize_t metadata_size, size;
	int ret;

	if (!image)
		return -ENOMEM;

	snprintf(path, sizeof(path), "/vendor/firmware_mnt/image/%s.mdt", name);
	metadata_size = skeymast_read_firmware(path, image, SKEYMAST_IMAGE_SIZE);
	if (metadata_size < 0)
		return metadata_size;

	if (metadata_size < EI_NIDENT || memcmp(ident, ELFMAG, SELFMAG) ||
	    ident[EI_DATA] != ELFDATA2LSB)
		return -ENOEXEC;

	if (is_64_bit) {
		header_size = sizeof(struct elf64_phdr);
		if (metadata_size < sizeof(*elf64) || ident[EI_CLASS] != ELFCLASS64 ||
		    le16_to_cpu(elf64->e_machine) != EM_AARCH64 ||
		    le16_to_cpu(elf64->e_phentsize) != header_size)
			return -ENOEXEC;
		segments = le16_to_cpu(elf64->e_phnum);
		first_header = le64_to_cpu(elf64->e_phoff);
	} else {
		header_size = sizeof(struct elf32_phdr);
		if (metadata_size < sizeof(*elf32) || ident[EI_CLASS] != ELFCLASS32 ||
		    le16_to_cpu(elf32->e_machine) != EM_ARM ||
		    le16_to_cpu(elf32->e_phentsize) != header_size)
			return -ENOEXEC;
		segments = le16_to_cpu(elf32->e_phnum);
		first_header = le32_to_cpu(elf32->e_phoff);
	}

	if (!segments || segments > 100 || first_header > metadata_size ||
	    segments * header_size > metadata_size - first_header)
		return -ENOEXEC;

	used = metadata_size;
	for (unsigned int i = 0; i < segments; i++) {
		snprintf(path, sizeof(path), "/vendor/firmware_mnt/image/%s.b%02u",
			 name, i);
		size = skeymast_read_firmware(path, image + used,
					     SKEYMAST_IMAGE_SIZE - used);
		if (size <= 0)
			return size ?: -ENOEXEC;

		used += size;
	}

	phys = qcom_tzmem_to_phys(image);
	if (!phys || phys + used - 1 > U32_MAX)
		return -EFAULT;

	desc.args[0] = metadata_size;
	desc.args[1] = used;
	desc.args[2] = phys;
	dma_wmb();
	ret = qsee_call(&desc, app_id, listeners);
	if (ret == -EINPROGRESS) {
		stopped_on_listener = true;
		retain_and_null_ptr(image);
	}

	return ret;
}

static int skeymast_load(const char *name, u32 command, u32 *app_id)
{
	return qsee_load_signed_app(name, command, app_id, false, false);
}

static int skeymast_start(void)
{
	int ret;

	if (stopped_on_listener)
		return -EOPNOTSUPP;

	if (!common_loaded) {
		ret = skeymast_load("cmnlib", QSEE_LOAD_COMMON, NULL);
		if (ret)
			return ret;

		common_loaded = true;
	}

	if (skeymast_app_id)
		return 0;

	return skeymast_load("skeymast", QSEE_APP_START, &skeymast_app_id);
}

static long skeymast_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	const size_t shared_size = PAGE_ALIGN(QCOM_SKEYMAST_FRAME_SIZE * 2) + PAGE_SIZE;
	struct qcom_scm_desc desc = {
		.owner = QSEE_OWNER_APPS,
		.cmd = QSEE_APP_SEND_SGLIST,
		.arginfo = QCOM_SCM_ARGS(7, QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL,
					QCOM_SCM_RW, QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL),
		.allow_positive_status = true,
	};
	struct qcom_skeymast_exchange exchange;
	u8 *request __free(qcom_tzmem) = NULL;
	u8 *response;
	u64 response_size;
	phys_addr_t phys;
	int ret;

	if (cmd != QCOM_SKEYMAST_EXCHANGE)
		return -ENOTTY;

	if (copy_from_user(&exchange, (void __user *)arg, sizeof(exchange)))
		return -EFAULT;

	if (exchange.request_size <= sizeof(u64) ||
	    exchange.request_size > QCOM_SKEYMAST_FRAME_SIZE ||
	    exchange.response_size <= sizeof(u64) ||
	    exchange.response_size > QCOM_SKEYMAST_FRAME_SIZE)
		return -EINVAL;

	if (mutex_lock_interruptible(&skeymast_lock))
		return -ERESTARTSYS;

	request = qcom_tzmem_alloc(skeymast_pool, shared_size, GFP_KERNEL);
	if (!request) {
		ret = -ENOMEM;
		goto unlock;
	}

	memset(request, 0, shared_size);
	if (copy_from_user(request, u64_to_user_ptr(exchange.request),
			   exchange.request_size)) {
		ret = -EFAULT;
		goto clear;
	}

	if (get_unaligned_le64(request) != exchange.request_size - sizeof(u64)) {
		ret = -EINVAL;
		goto clear;
	}

	phys = qcom_tzmem_to_phys(request);
	if (!phys || phys + shared_size - 1 > U32_MAX) {
		ret = -EFAULT;
		goto clear;
	}

	ret = skeymast_start();
	if (ret)
		goto clear;

	desc.args[0] = skeymast_app_id;
	desc.args[1] = phys;
	desc.args[2] = QCOM_SKEYMAST_FRAME_SIZE;
	desc.args[3] = phys + QCOM_SKEYMAST_FRAME_SIZE;
	desc.args[4] = QCOM_SKEYMAST_FRAME_SIZE;
	desc.args[5] = phys + shared_size - PAGE_SIZE;
	desc.args[6] = SKEYMAST_SGLIST_SIZE;
	response = request + QCOM_SKEYMAST_FRAME_SIZE;

	dma_wmb();
	ret = qcom_scm_skeymast_call(&desc, NULL);
	if (ret == -EINPROGRESS) {
		stopped_on_listener = true;
		retain_and_null_ptr(request);
		goto unlock;
	}
	if (ret)
		goto clear;
	dma_rmb();

	response_size = get_unaligned_le64(response);
	if (!response_size || response_size > QCOM_SKEYMAST_FRAME_SIZE - sizeof(u64)) {
		ret = -EBADMSG;
		goto clear;
	}

	response_size += sizeof(u64);
	if (response_size > exchange.response_size) {
		ret = -EMSGSIZE;
		goto clear;
	}

	if (copy_to_user(u64_to_user_ptr(exchange.response), response, response_size)) {
		ret = -EFAULT;
		goto clear;
	}

	ret = response_size;
clear:
	memzero_explicit(request, shared_size);
unlock:
	mutex_unlock(&skeymast_lock);
	return ret;
}

static const struct file_operations skeymast_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = skeymast_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice skeymast_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "qcom_skeymast",
	.fops = &skeymast_fops,
	.mode = 0600,
};

static int qsee_start_app(struct fingerprint_session *session, const char *name,
			  u32 *app_id, unsigned int *users)
{
	int ret;

	if (!fingerprint_common_loaded) {
		ret = qsee_load_signed_app("cmnlib64", QSEE_LOAD_COMMON, NULL, true, false);
		if (ret)
			return ret;
		fingerprint_common_loaded = true;
	}

	if (!*app_id) {
		ret = qsee_load_signed_app(name, QSEE_APP_START, app_id, true,
					   session->listeners);
		if (ret)
			return ret;
	}

	session->app_id = *app_id;
	session->loaded_id = app_id;
	session->users = users;
	(*users)++;
	return 0;
}

static int fingerprint_start(struct file *file, unsigned long arg)
{
	struct fingerprint_session *session = file->private_data;
	const char *name;
	u32 app, *app_id;
	unsigned int *users;
	int ret;

	if (session->app_id)
		return -EALREADY;
	if (get_user(app, (u32 __user *)arg))
		return -EFAULT;

	switch (app) {
	case QCOM_FINGERPRINT_DUALFP:
		name = "dualfp";
		app_id = &fingerprint_dualfp_id;
		users = &fingerprint_dualfp_users;
		break;
	case QCOM_FINGERPRINT_AUTHHAT:
		name = "authhat";
		app_id = &fingerprint_authhat_id;
		users = &fingerprint_authhat_users;
		break;
	case QCOM_FINGERPRINT_SKEYMAST_AUTHHAT:
		ret = skeymast_start();
		if (ret)
			return ret;
		session->app_id = skeymast_app_id;
		session->skeymast_authhat = true;
		return 0;
	default:
		return -ENOENT;
	}

	return qsee_start_app(session, name, app_id, users);
}

static void fingerprint_stop(struct fingerprint_session *session)
{
	struct qcom_scm_desc desc = {
		.owner = QSEE_OWNER_OS,
		.svc = QSEE_APP_MGR,
		.cmd = QSEE_APP_SHUTDOWN,
		.arginfo = QCOM_SCM_ARGS(1, QCOM_SCM_VAL),
		.allow_positive_status = true,
	};
	int ret;

	if (!session->users || --(*session->users))
		return;

	desc.args[0] = *session->loaded_id;
	ret = qsee_call(&desc, NULL, session->listeners);
	if (ret == -EINPROGRESS)
		stopped_on_listener = true;
	if (ret)
		pr_warn("qcom_fingerprint: failed to shut down QSEE app %u: %d\n",
			*session->loaded_id, ret);
	*session->loaded_id = 0;
}

/*
 * The stock fingerprint HAL uses this single in-place skeymast operation
 * to transfer a wrapped key to authhat. Reconstruct the exact request so
 * the fingerprint client cannot choose other commands or recipients.
 */
static int fingerprint_prepare_authhat(u8 *buffer,
				       const struct qcom_fingerprint_exchange *exchange)
{
	static const char recipient[8] = "authhat";

	if (exchange->request_size != 0x14080 || exchange->response_size != 0x40)
		return -EINVAL;

	if (get_unaligned_le32(buffer) != 0x203 ||
	    get_unaligned_le32(buffer + 4) != sizeof(recipient) ||
	    get_unaligned_le32(buffer + 8) != 0xa000 ||
	    memcmp(buffer + 16, recipient, sizeof(recipient)))
		return -EPERM;

	memzero_explicit(buffer, exchange->request_size);
	put_unaligned_le32(0x203, buffer);
	put_unaligned_le32(sizeof(recipient), buffer + 4);
	put_unaligned_le32(0xa000, buffer + 8);
	memcpy(buffer + 16, recipient, sizeof(recipient));

	return 0;
}

/* A buffer that QSEE reaches through an address inside the request. */
struct qsee_shared {
	struct file *file;	/* keeps the buffer allocated */
	const struct sg_table *table; /* of a protected buffer, else NULL */
	phys_addr_t phys;
	u32 size;
	u32 offset;		/* of the address in the request */
};

/* How a request describes a buffer that is not contiguous. */
struct qsee_sg_entry {
	__le64 phys;
	__le32 size;
} __packed;

/* Entry of the table that tells QSEE where the request holds addresses. */
struct qsee_sglist_entry {
	__le32 offset_flags;
	__le32 size;
};
static_assert(sizeof(struct qsee_sglist_entry) * QCOM_WIDEVINE_MAX_BUFFERS ==
	      SKEYMAST_SGLIST_SIZE);

/* Bytes that the addresses of a buffer take in the request. */
static size_t qsee_shared_len(const struct qsee_shared *shared)
{
	if (shared->table && shared->table->orig_nents > 1)
		return array_size(shared->table->orig_nents, sizeof(struct qsee_sg_entry));
	return sizeof(__le64);
}

static int qsee_shared_fill(const struct qsee_shared *shared, u8 *request, u32 request_size,
			    struct qsee_sglist_entry *entry)
{
	struct qsee_sg_entry *sg_entry = (void *)(request + shared->offset);
	phys_addr_t phys = shared->phys;
	size_t size = shared->size;
	struct scatterlist *sg;
	int i;

	if (shared->offset & QSEE_SGLIST_CONTIGUOUS || shared->offset & QSEE_SGLIST_64BIT ||
	    shared->offset > request_size ||
	    request_size - shared->offset < qsee_shared_len(shared))
		return -EINVAL;

	if (shared->table && shared->table->orig_nents > 1) {
		for_each_sgtable_sg(shared->table, sg, i) {
			put_unaligned_le64(sg_phys(sg), &sg_entry[i].phys);
			put_unaligned_le32(sg->length, &sg_entry[i].size);
		}
		entry->offset_flags = cpu_to_le32(QSEE_SGLIST_64BIT | shared->offset);
		entry->size = cpu_to_le32(shared->table->orig_nents);
		return 0;
	}

	if (shared->table) {
		phys = sg_phys(shared->table->sgl);
		size = shared->table->sgl->length;
	}
	put_unaligned_le64(phys, request + shared->offset);
	entry->offset_flags = cpu_to_le32(QSEE_SGLIST_CONTIGUOUS | QSEE_SGLIST_64BIT |
					  shared->offset);
	entry->size = cpu_to_le32(size);
	return 0;
}

static long fingerprint_exchange(const struct fingerprint_session *session,
				 const struct qcom_fingerprint_exchange *exchange,
				 struct qsee_shared *shared, unsigned int nr_shared)
{
	struct qsee_sglist_entry *sglist;
	struct qcom_scm_desc desc = {
		.owner = QSEE_OWNER_APPS,
		.cmd = QSEE_APP_SEND_SGLIST,
		.arginfo = QCOM_SCM_ARGS(7, QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL,
					QCOM_SCM_RW, QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL),
		.allow_positive_status = true,
	};
	u8 *buffer __free(qcom_tzmem) = NULL;
	size_t response_offset, sgl_offset, size;
	phys_addr_t phys;
	int ret;

	if (!session->app_id)
		return -ENOTCONN;
	if (!exchange->request_size || !exchange->response_size ||
	    exchange->request_size > QCOM_FINGERPRINT_BUFFER_SIZE ||
	    exchange->response_size > QCOM_FINGERPRINT_BUFFER_SIZE)
		return -EINVAL;

	response_offset = ALIGN(exchange->request_size, 64);
	if (response_offset + exchange->response_size > QCOM_FINGERPRINT_BUFFER_SIZE)
		return -EINVAL;

	sgl_offset = PAGE_ALIGN(response_offset + exchange->response_size);
	size = sgl_offset + PAGE_SIZE;
	buffer = qcom_tzmem_alloc(fingerprint_io_pool, size, GFP_KERNEL);
	if (!buffer)
		return -ENOMEM;

	memset(buffer, 0, size);
	phys = qcom_tzmem_to_phys(buffer);
	if (!phys || phys + size - 1 > U32_MAX) {
		ret = -EFAULT;
		goto clear;
	}

	if (copy_from_user(buffer, u64_to_user_ptr(exchange->request), exchange->request_size)) {
		ret = -EFAULT;
		goto clear;
	}

	if (session->skeymast_authhat) {
		ret = fingerprint_prepare_authhat(buffer, exchange);
		if (ret)
			goto clear;
	} else if (copy_from_user(buffer + response_offset,
				  u64_to_user_ptr(exchange->response), exchange->response_size)) {
		ret = -EFAULT;
		goto clear;
	}

	sglist = (void *)(buffer + sgl_offset);
	for (unsigned int i = 0; i < nr_shared; i++) {
		ret = qsee_shared_fill(&shared[i], buffer, exchange->request_size, &sglist[i]);
		if (ret)
			goto clear;
	}

	desc.args[0] = session->app_id;
	desc.args[1] = phys;
	desc.args[2] = exchange->request_size;
	desc.args[3] = phys + response_offset;
	desc.args[4] = exchange->response_size;
	desc.args[5] = phys + sgl_offset;
	desc.args[6] = SKEYMAST_SGLIST_SIZE;
	dma_wmb();
	ret = qsee_call(&desc, NULL, session->listeners);

	if (ret == -EINPROGRESS) {
		stopped_on_listener = true;
		retain_and_null_ptr(buffer);
		/* QSEE may still use the shared buffers: never free them. */
		for (unsigned int i = 0; i < nr_shared; i++)
			get_file(shared[i].file);
		return ret;
	}
	if (ret)
		goto clear;

	dma_rmb();
	for (unsigned int i = 0; i < nr_shared; i++)
		memset(buffer + shared[i].offset, 0, qsee_shared_len(&shared[i]));
	if (copy_to_user(u64_to_user_ptr(exchange->request), buffer, exchange->request_size) ||
	    copy_to_user(u64_to_user_ptr(exchange->response), buffer + response_offset,
			 exchange->response_size))
		ret = -EFAULT;

clear:
	memzero_explicit(buffer, size);
	return ret;
}

static long fingerprint_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qcom_fingerprint_exchange exchange;
	int ret;

	if (mutex_lock_interruptible(&skeymast_lock))
		return -ERESTARTSYS;

	if (stopped_on_listener) {
		ret = -EOPNOTSUPP;
		goto out;
	}

	switch (cmd) {
	case QCOM_FINGERPRINT_START:
		ret = fingerprint_start(file, arg);
		break;
	case QCOM_FINGERPRINT_EXCHANGE:
		if (copy_from_user(&exchange, (void __user *)arg, sizeof(exchange)))
			ret = -EFAULT;
		else
			ret = fingerprint_exchange(file->private_data, &exchange, NULL, 0);
		break;
	default:
		ret = -ENOTTY;
		break;
	}
out:
	mutex_unlock(&skeymast_lock);
	return ret;
}

static int fingerprint_open(struct inode *inode, struct file *file)
{
	struct fingerprint_session *session;

	session = kzalloc(sizeof(*session), GFP_KERNEL);
	if (!session)
		return -ENOMEM;

	file->private_data = session;
	return nonseekable_open(inode, file);
}

static int fingerprint_release(struct inode *inode, struct file *file)
{
	struct fingerprint_session *session = file->private_data;

	mutex_lock(&skeymast_lock);
	if (!stopped_on_listener)
		fingerprint_stop(session);
	mutex_unlock(&skeymast_lock);

	kfree(session);
	return 0;
}

static const struct file_operations fingerprint_fops = {
	.owner = THIS_MODULE,
	.open = fingerprint_open,
	.release = fingerprint_release,
	.unlocked_ioctl = fingerprint_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice fingerprint_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "qcom_fingerprint",
	.fops = &fingerprint_fops,
	.mode = 0600,
};

/*
 * Widevine. The app takes the same exchanges as the fingerprint apps, and is
 * the only one whose calls may use the listeners below.
 */
static_assert(sizeof(struct qcom_widevine_exchange) ==
	      sizeof(struct qcom_fingerprint_exchange));
static_assert(QCOM_WIDEVINE_BUFFER_SIZE == QCOM_FINGERPRINT_BUFFER_SIZE);

/*
 * Media data does not fit in a request. It goes through buffers from the
 * memory that is reserved for QSEE, which the kernel never uses for anything
 * else and never maps cached.
 */
struct widevine_buffer {
	phys_addr_t phys;
	unsigned int slot;
};

#define WIDEVINE_MAX_SLOTS 4

static DECLARE_BITMAP(widevine_slots, WIDEVINE_MAX_SLOTS);

static int widevine_buffer_mmap(struct file *file, struct vm_area_struct *vma)
{
	const struct widevine_buffer *buffer = file->private_data;

	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	vm_flags_set(vma, VM_DONTDUMP);
	return vm_iomap_memory(vma, buffer->phys, QCOM_WIDEVINE_SHARED_SIZE);
}

static int widevine_buffer_release(struct inode *inode, struct file *file)
{
	struct widevine_buffer *buffer = file->private_data;

	clear_bit_unlock(buffer->slot, widevine_slots);
	kfree(buffer);
	return 0;
}

static const struct file_operations widevine_buffer_fops = {
	.owner = THIS_MODULE,
	.mmap = widevine_buffer_mmap,
	.release = widevine_buffer_release,
};

static int widevine_allocate(void)
{
	struct device_node *np = of_find_node_by_name(NULL, "qseecom-region");
	const struct reserved_mem *region = np ? of_reserved_mem_lookup(np) : NULL;
	struct widevine_buffer *buffer;
	unsigned int slot, slots;
	void *memory;
	int ret;

	of_node_put(np);
	if (!region)
		return -ENODEV;

	slots = min_t(u64, div_u64(region->size, QCOM_WIDEVINE_SHARED_SIZE),
		      WIDEVINE_MAX_SLOTS);
	buffer = kzalloc(sizeof(*buffer), GFP_KERNEL);
	if (!buffer)
		return -ENOMEM;

	do {
		slot = find_first_zero_bit(widevine_slots, slots);
		if (slot >= slots) {
			ret = -EBUSY;
			goto free;
		}
	} while (test_and_set_bit_lock(slot, widevine_slots));

	buffer->slot = slot;
	buffer->phys = region->base + slot * QCOM_WIDEVINE_SHARED_SIZE;

	/* The last user may have left media data behind. */
	memory = memremap(buffer->phys, QCOM_WIDEVINE_SHARED_SIZE, MEMREMAP_WC);
	if (!memory) {
		ret = -ENOMEM;
		goto release;
	}
	memset(memory, 0, QCOM_WIDEVINE_SHARED_SIZE);
	memunmap(memory);

	ret = anon_inode_getfd("[qcom_widevine]", &widevine_buffer_fops, buffer,
			       O_RDWR | O_CLOEXEC);
	if (ret >= 0)
		return ret;
release:
	clear_bit_unlock(slot, widevine_slots);
free:
	kfree(buffer);
	return ret;
}

/*
 * QSEE must only get memory that came from widevine_allocate(), or a protected
 * buffer for a media stream, which QSEE writes the decrypted stream to.
 */
static int widevine_get_buffer(const struct qcom_widevine_buffer *request,
			       struct qsee_shared *shared)
{
	const struct widevine_buffer *buffer;
	struct dma_buf *dmabuf;
	struct file *file;
	u32 vmid;

	file = fget(request->fd);
	if (!file)
		return -EBADF;
	if (file->f_op == &widevine_buffer_fops) {
		buffer = file->private_data;
		*shared = (struct qsee_shared) {
			.file = file,
			.phys = buffer->phys,
			.size = QCOM_WIDEVINE_SHARED_SIZE,
			.offset = request->offset,
		};
		return 0;
	}
	fput(file);

	dmabuf = dma_buf_get(request->fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);
	*shared = (struct qsee_shared) {
		.file = dmabuf->file,
		.table = qcom_secure_heap_get_table(dmabuf, &vmid),
		.offset = request->offset,
	};
	if (!shared->table || vmid != QCOM_SCM_VMID_CP_BITSTREAM) {
		dma_buf_put(dmabuf);
		return -EINVAL;
	}
	return 0;
}

static long widevine_exchange_shared(const struct fingerprint_session *session,
				     unsigned long arg)
{
	struct qcom_widevine_shared_exchange request;
	struct qcom_fingerprint_exchange exchange;
	struct qsee_shared shared[QCOM_WIDEVINE_MAX_BUFFERS];
	unsigned int nr = 0;
	long ret;

	if (copy_from_user(&request, (void __user *)arg, sizeof(request)))
		return -EFAULT;

	for (unsigned int i = 0; i < ARRAY_SIZE(request.buffers); i++) {
		if (request.buffers[i].fd < 0)
			continue;
		ret = widevine_get_buffer(&request.buffers[i], &shared[nr]);
		if (ret)
			goto put;
		nr++;
	}

	memcpy(&exchange, &request.exchange, sizeof(exchange));
	ret = fingerprint_exchange(session, &exchange, shared, nr);
put:
	while (nr)
		fput(shared[--nr].file);
	return ret;
}

static long widevine_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct fingerprint_session *session = file->private_data;
	struct qcom_fingerprint_exchange exchange;
	int ret;

	if (cmd == QCOM_WIDEVINE_ALLOCATE)
		return widevine_allocate();

	if (mutex_lock_interruptible(&skeymast_lock))
		return -ERESTARTSYS;

	if (stopped_on_listener) {
		ret = -EOPNOTSUPP;
		goto out;
	}

	switch (cmd) {
	case QCOM_WIDEVINE_START:
		if (session->app_id) {
			ret = -EALREADY;
			break;
		}
		session->listeners = true;
		ret = qsee_start_app(session, "widevine", &widevine_id, &widevine_users);
		break;
	case QCOM_WIDEVINE_EXCHANGE:
		if (copy_from_user(&exchange, (void __user *)arg, sizeof(exchange)))
			ret = -EFAULT;
		else
			ret = fingerprint_exchange(session, &exchange, NULL, 0);
		break;
	case QCOM_WIDEVINE_EXCHANGE_SHARED:
		ret = widevine_exchange_shared(session, arg);
		break;
	default:
		ret = -ENOTTY;
		break;
	}
out:
	mutex_unlock(&skeymast_lock);
	return ret;
}

static const struct file_operations widevine_fops = {
	.owner = THIS_MODULE,
	.open = fingerprint_open,
	.release = fingerprint_release,
	.unlocked_ioctl = widevine_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice widevine_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "qcom_widevine",
	.fops = &widevine_fops,
	.mode = 0600,
};

/*
 * Listeners: QSEE apps ask a userspace service to read and write their sealed
 * files. A request arrives while the caller of the app holds the QSEE call
 * lock, so the paths that receive and answer it must not take that lock.
 */
#define QSEE_LISTENER_TIMEOUT (10 * HZ)

enum qsee_listener_state {
	QSEE_LISTENER_IDLE,
	QSEE_LISTENER_REQUESTED,
	QSEE_LISTENER_RECEIVED,
	QSEE_LISTENER_ANSWERED,
};

struct qsee_listener {
	const u32 id;
	const u32 size;
	void *buffer;
	bool claimed;		/* an open file owns this listener */
	bool online;		/* registered, and the owner still exists */
	enum qsee_listener_state state;
	struct mutex lock;	/* state, online and buffer contents */
	wait_queue_head_t wait;
};

static struct qsee_listener qsee_listeners[] = {
	{ .id = 0x000a, .size = 0x5000 },	/* files */
	{ .id = 0x7000, .size = 0x7e000 },	/* GlobalPlatform objects */
};

static struct qcom_tzmem_pool *listener_pool;
static void *listener_table;
static struct wakeup_source *listener_ws;

phys_addr_t qcom_qsee_listener_table(void)
{
	return qcom_tzmem_to_phys(listener_table);
}

static struct qsee_listener *qsee_find_listener(u64 id)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(qsee_listeners); i++)
		if (qsee_listeners[i].id == id)
			return &qsee_listeners[i];

	return NULL;
}

/* Called with the QSEE call lock held. */
bool qcom_qsee_serve_listener(u64 id)
{
	struct qsee_listener *listener = qsee_find_listener(id);
	bool answered;

	if (!listener)
		return false;

	mutex_lock(&listener->lock);
	if (!listener->online) {
		mutex_unlock(&listener->lock);
		return false;
	}
	/* Read the request only after QSEE has returned it. */
	dma_rmb();
	listener->state = QSEE_LISTENER_REQUESTED;
	mutex_unlock(&listener->lock);

	/* Suspend would freeze the service before it can answer. */
	__pm_stay_awake(listener_ws);
	wake_up_all(&listener->wait);
	wait_event_timeout(listener->wait,
			   READ_ONCE(listener->state) == QSEE_LISTENER_ANSWERED ||
			   !READ_ONCE(listener->online), QSEE_LISTENER_TIMEOUT);
	__pm_relax(listener_ws);

	mutex_lock(&listener->lock);
	answered = listener->state == QSEE_LISTENER_ANSWERED;
	listener->state = QSEE_LISTENER_IDLE;
	mutex_unlock(&listener->lock);
	/* The answer must reach memory before QSEE is told about it. */
	dma_wmb();

	return answered;
}

static int qsee_listener_register(struct file *file, void __user *arg)
{
	struct qcom_qsee_listener request;
	struct qsee_listener *listener;
	struct qcom_scm_desc desc = {
		.owner = QSEE_OWNER_OS,
		.svc = QSEE_LISTENER_MGR,
		.cmd = QSEE_LISTENER_REGISTER,
		.arginfo = QCOM_SCM_ARGS(3, QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL),
		.allow_positive_status = true,
	};
	phys_addr_t phys;
	int ret;

	if (copy_from_user(&request, arg, sizeof(request)))
		return -EFAULT;

	listener = qsee_find_listener(request.id);
	if (!listener || request.size != listener->size)
		return -EINVAL;

	if (mutex_lock_interruptible(&skeymast_lock))
		return -ERESTARTSYS;

	if (file->private_data || listener->claimed) {
		ret = -EBUSY;
		goto unlock;
	}
	if (stopped_on_listener) {
		ret = -EOPNOTSUPP;
		goto unlock;
	}

	/* Kept for the next owner: the pool could be too fragmented by then. */
	if (!listener->buffer)
		listener->buffer = qcom_tzmem_alloc(listener_pool, listener->size,
						    GFP_KERNEL);
	if (!listener->buffer) {
		ret = -ENOMEM;
		goto unlock;
	}
	memset(listener->buffer, 0, listener->size);

	phys = qcom_tzmem_to_phys(listener->buffer);
	if (!phys || phys + listener->size - 1 > U32_MAX) {
		ret = -EFAULT;
		goto unlock;
	}

	desc.args[0] = listener->id;
	desc.args[1] = phys;
	desc.args[2] = listener->size;
	dma_wmb();
	ret = qcom_scm_skeymast_call(&desc, NULL);
	if (ret)
		goto unlock;

	mutex_lock(&listener->lock);
	listener->state = QSEE_LISTENER_IDLE;
	listener->online = true;
	mutex_unlock(&listener->lock);
	listener->claimed = true;
	smp_store_release(&file->private_data, listener);
unlock:
	mutex_unlock(&skeymast_lock);
	return ret;
}

static int qsee_listener_receive(struct qsee_listener *listener,
				 const struct qcom_qsee_message *message)
{
	int ret;

	do {
		ret = wait_event_interruptible(listener->wait,
				READ_ONCE(listener->state) == QSEE_LISTENER_REQUESTED);
		if (ret)
			return ret;

		mutex_lock(&listener->lock);
		if (listener->state != QSEE_LISTENER_REQUESTED) {
			ret = -EAGAIN;
		} else if (copy_to_user(u64_to_user_ptr(message->buffer),
					listener->buffer, message->size)) {
			ret = -EFAULT;
		} else {
			listener->state = QSEE_LISTENER_RECEIVED;
		}
		mutex_unlock(&listener->lock);
	} while (ret == -EAGAIN);

	return ret;
}

static int qsee_listener_respond(struct qsee_listener *listener,
				 const struct qcom_qsee_message *message)
{
	int ret = 0;

	mutex_lock(&listener->lock);
	if (listener->state != QSEE_LISTENER_RECEIVED) {
		/* The request timed out: QSEE no longer waits for it. */
		ret = -ETIMEDOUT;
	} else if (copy_from_user(listener->buffer, u64_to_user_ptr(message->buffer),
				  message->size)) {
		ret = -EFAULT;
	} else {
		memset(listener->buffer + message->size, 0,
		       listener->size - message->size);
		listener->state = QSEE_LISTENER_ANSWERED;
	}
	mutex_unlock(&listener->lock);
	wake_up_all(&listener->wait);

	return ret;
}

static long qsee_listener_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qsee_listener *listener;
	struct qcom_qsee_message message;

	if (cmd == QCOM_QSEE_LISTENER_REGISTER)
		return qsee_listener_register(file, (void __user *)arg);
	if (cmd != QCOM_QSEE_LISTENER_RECEIVE && cmd != QCOM_QSEE_LISTENER_RESPOND)
		return -ENOTTY;

	/* Pairs with the release in qsee_listener_register() */
	listener = smp_load_acquire(&file->private_data);
	if (!listener)
		return -ENOTCONN;
	if (copy_from_user(&message, (void __user *)arg, sizeof(message)))
		return -EFAULT;
	if (!message.size || message.size > listener->size || message.reserved)
		return -EINVAL;

	return cmd == QCOM_QSEE_LISTENER_RECEIVE ?
	       qsee_listener_receive(listener, &message) :
	       qsee_listener_respond(listener, &message);
}

static int qsee_listener_open(struct inode *inode, struct file *file)
{
	file->private_data = NULL;
	return nonseekable_open(inode, file);
}

static int qsee_listener_release(struct inode *inode, struct file *file)
{
	struct qsee_listener *listener = file->private_data;
	struct qcom_scm_desc desc = {
		.owner = QSEE_OWNER_OS,
		.svc = QSEE_LISTENER_MGR,
		.cmd = QSEE_LISTENER_DEREGISTER,
		.arginfo = QCOM_SCM_ARGS(1, QCOM_SCM_VAL),
		.allow_positive_status = true,
	};
	int ret;

	if (!listener)
		return 0;

	/* Fail a pending request first: its caller holds both QSEE locks. */
	mutex_lock(&listener->lock);
	listener->online = false;
	mutex_unlock(&listener->lock);
	wake_up_all(&listener->wait);

	mutex_lock(&skeymast_lock);
	desc.args[0] = listener->id;
	ret = stopped_on_listener ? -EOPNOTSUPP : qcom_scm_skeymast_call(&desc, NULL);
	if (ret)
		/* QSEE may still use the buffer: leave the listener claimed. */
		pr_err("qcom_qsee: failed to remove listener %#x: %d\n",
		       listener->id, ret);
	else
		listener->claimed = false;
	mutex_unlock(&skeymast_lock);

	return 0;
}

static const struct file_operations qsee_listener_fops = {
	.owner = THIS_MODULE,
	.open = qsee_listener_open,
	.release = qsee_listener_release,
	.unlocked_ioctl = qsee_listener_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice qsee_listener_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "qcom_qsee_listener",
	.fops = &qsee_listener_fops,
	.mode = 0600,
};

static int qsee_listener_init(struct device *dev)
{
	const struct qcom_tzmem_pool_config config = {
		.policy = QCOM_TZMEM_POLICY_ON_DEMAND,
		.max_size = SZ_1M,
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(qsee_listeners); i++) {
		mutex_init(&qsee_listeners[i].lock);
		init_waitqueue_head(&qsee_listeners[i].wait);
	}

	listener_pool = devm_qcom_tzmem_pool_new(dev, &config);
	if (IS_ERR(listener_pool))
		return PTR_ERR(listener_pool);

	/* Listeners never pass memory, so their scatter list table stays empty. */
	listener_table = qcom_tzmem_alloc(listener_pool, PAGE_SIZE, GFP_KERNEL);
	if (!listener_table)
		return -ENOMEM;
	memset(listener_table, 0, PAGE_SIZE);

	listener_ws = wakeup_source_register(dev, "qcom_qsee_listener");
	return 0;
}

static void widevine_register(struct device *dev)
{
	int ret;

	qsee_listener_misc.parent = dev;
	ret = misc_register(&qsee_listener_misc);
	if (!ret) {
		widevine_misc.parent = dev;
		ret = misc_register(&widevine_misc);
	}
	if (ret)
		dev_warn(dev, "Widevine QSEE device registration failed: %d\n", ret);
}

static void fingerprint_register(struct device *dev)
{
	const struct qcom_tzmem_pool_config firmware_config = {
		.policy = QCOM_TZMEM_POLICY_ON_DEMAND,
		.max_size = SKEYMAST_IMAGE_SIZE,
	};
	const struct qcom_tzmem_pool_config io_config = {
		.policy = QCOM_TZMEM_POLICY_STATIC,
		.initial_size = QCOM_FINGERPRINT_BUFFER_SIZE + PAGE_SIZE,
	};
	int ret;

	fingerprint_firmware_pool = devm_qcom_tzmem_pool_new(dev, &firmware_config);
	if (IS_ERR(fingerprint_firmware_pool)) {
		dev_warn(dev, "fingerprint firmware pool failed: %ld\n",
			 PTR_ERR(fingerprint_firmware_pool));
		return;
	}

	fingerprint_io_pool = devm_qcom_tzmem_pool_new(dev, &io_config);
	if (IS_ERR(fingerprint_io_pool)) {
		dev_warn(dev, "fingerprint I/O pool failed: %ld\n",
			 PTR_ERR(fingerprint_io_pool));
		return;
	}

	fingerprint_misc.parent = dev;
	ret = misc_register(&fingerprint_misc);
	if (ret)
		dev_warn(dev, "fingerprint QSEE device registration failed: %d\n", ret);

	/* Shares the pools above. */
	widevine_register(dev);
}

int qcom_scm_skeymast_init(struct device *dev)
{
	const struct qcom_tzmem_pool_config config = {
		.policy = QCOM_TZMEM_POLICY_ON_DEMAND,
		.max_size = 3 * SZ_1M,
	};
	struct qcom_scm_desc feature = {
		.owner = 2,
		.svc = 6,
		.cmd = 3,
		.arginfo = QCOM_SCM_ARGS(1, QCOM_SCM_VAL),
		.args[0] = QSEE_SGLIST_FEATURE,
	};
	struct qcom_scm_res res = {};
	int ret;

	ret = scm_smc_call(dev, &feature, &res, false);
	if (ret)
		return ret;
	if (res.result[0] < QSEE_SGLIST_MIN_VERSION)
		return -EOPNOTSUPP;

	skeymast_pool = devm_qcom_tzmem_pool_new(dev, &config);
	if (IS_ERR(skeymast_pool))
		return PTR_ERR(skeymast_pool);

	/* Every QSEE call may need the table to answer a listener request. */
	ret = qsee_listener_init(dev);
	if (ret)
		return ret;

	skeymast_misc.parent = dev;
	ret = misc_register(&skeymast_misc);
	if (ret)
		return ret;

	fingerprint_register(dev);
	return 0;
}

MODULE_IMPORT_NS("DMA_BUF");
