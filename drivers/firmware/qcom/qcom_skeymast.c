// SPDX-License-Identifier: GPL-2.0-only
#include <linux/dma-mapping.h>
#include <linux/elf.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/fs.h>
#include <linux/kernel_read_file.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <uapi/linux/qcom_skeymast.h>

#include "qcom_scm.h"

#define SKEYMAST_IMAGE_SIZE SZ_2M
#define SKEYMAST_SGLIST_SIZE 32
#define QSEE_OWNER_OS 50
#define QSEE_OWNER_APPS 48
#define QSEE_APP_MGR 1
#define QSEE_APP_START 1
#define QSEE_LOAD_COMMON 7
#define QSEE_APP_SEND_SGLIST 6
#define QSEE_SGLIST_FEATURE 15
#define QSEE_SGLIST_MIN_VERSION 0x400000

static DEFINE_MUTEX(skeymast_lock);
static struct qcom_tzmem_pool *skeymast_pool;
static bool common_loaded;
static bool stopped_on_listener;
static u32 skeymast_app_id;

static ssize_t skeymast_read_firmware(const char *path, void *dest, size_t room)
{
	void *firmware = NULL;
	ssize_t size;

	size = kernel_read_file_from_path_initns(path, 0, &firmware, room, NULL,
						READING_FIRMWARE);
	if (size > 0)
		memcpy(dest, firmware, size);
	vfree(firmware);

	return size;
}

static int qsee_load_signed_app(const char *name, u32 command, u32 *app_id)
{
	struct qcom_scm_desc desc = {
		.owner = QSEE_OWNER_OS,
		.svc = QSEE_APP_MGR,
		.cmd = command,
		.arginfo = QCOM_SCM_ARGS(3, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL),
		.allow_positive_status = true,
	};
	void *image __free(qcom_tzmem) = qcom_tzmem_alloc(skeymast_pool,
							 SKEYMAST_IMAGE_SIZE,
							 GFP_KERNEL);
	const struct elf32_hdr *elf32 = image;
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

	header_size = sizeof(struct elf32_phdr);
	if (metadata_size < sizeof(*elf32) || ident[EI_CLASS] != ELFCLASS32 ||
	    le16_to_cpu(elf32->e_machine) != EM_ARM ||
	    le16_to_cpu(elf32->e_phentsize) != header_size)
		return -ENOEXEC;
	segments = le16_to_cpu(elf32->e_phnum);
	first_header = le32_to_cpu(elf32->e_phoff);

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
	ret = qcom_scm_skeymast_call(&desc, app_id);
	if (ret == -EINPROGRESS) {
		stopped_on_listener = true;
		retain_and_null_ptr(image);
	}

	return ret;
}

static int skeymast_load(const char *name, u32 command, u32 *app_id)
{
	return qsee_load_signed_app(name, command, app_id);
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

	skeymast_misc.parent = dev;
	ret = misc_register(&skeymast_misc);
	if (ret)
		return ret;

	return 0;
}
