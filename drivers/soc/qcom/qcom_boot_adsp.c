// SPDX-License-Identifier: GPL-2.0-only
/*
 * /sys/kernel/boot_adsp/boot for Android vendor userspace written for the
 * downstream adsp-loader driver.
 *
 * QTI init scripts write 1 to this node to boot the ADSP, and the QTI thermal
 * HAL init script waits for it to exist before restarting the HAL; without
 * it, init stalls for the 5 s wait timeout on every boot. Here the ADSP is
 * booted by the remoteproc driver, so writes are accepted and ignored.
 */

#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/sysfs.h>

static struct kobject *boot_adsp_kobj;

static ssize_t boot_store(struct kobject *kobj, struct kobj_attribute *attr,
			  const char *buf, size_t count)
{
	return count;
}

static struct kobj_attribute boot_attr = __ATTR_WO(boot);

static int __init qcom_boot_adsp_init(void)
{
	int ret;

	boot_adsp_kobj = kobject_create_and_add("boot_adsp", kernel_kobj);
	if (!boot_adsp_kobj)
		return -ENOMEM;

	ret = sysfs_create_file(boot_adsp_kobj, &boot_attr.attr);
	if (ret)
		kobject_put(boot_adsp_kobj);

	return ret;
}
module_init(qcom_boot_adsp_init);

static void __exit qcom_boot_adsp_exit(void)
{
	kobject_put(boot_adsp_kobj);
}
module_exit(qcom_boot_adsp_exit);

MODULE_DESCRIPTION("Qualcomm downstream boot_adsp sysfs compatibility");
MODULE_LICENSE("GPL");
