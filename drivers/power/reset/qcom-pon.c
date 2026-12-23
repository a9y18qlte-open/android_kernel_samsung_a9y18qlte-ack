// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2017-18 Linaro Limited

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/panic.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/reboot-mode.h>
#include <linux/regmap.h>

#define PON_PS_HOLD_RESET_CTL		0x5a
#define PON_PS_HOLD_RESET_CTL2		0x5b
#define PON_PS_HOLD_RESET_EN		BIT(7)
#define PON_PS_HOLD_TYPE_MASK		GENMASK(3, 0)
#define PON_PS_HOLD_TYPE_WARM_RESET	0x1
#define PON_PS_HOLD_TYPE_HARD_RESET	0x7
#define PON_KPDPWR_RESIN_S2_CTL		0x4a
#define PON_KPDPWR_RESIN_S2_CTL2	0x4b
#define PON_SOFT_RB_SPARE		0x8f

#define GEN1_REASON_SHIFT		2
#define GEN2_REASON_SHIFT		1

#define NO_REASON_SHIFT			0

struct qcom_pon {
	struct device *dev;
	struct regmap *regmap;
	u32 baseaddr;
	struct reboot_mode_driver reboot_mode;
	long reason_shift;
	u32 recovery_magic;
	void __iomem *imem_restart_reason;
	u32 hard_reset_type;
	bool sec_restart_reasons;
};

static int qcom_pon_restart_prio = SYS_OFF_PRIO_HIGH;

static bool panic_recovery;
module_param(panic_recovery, bool, 0644);
MODULE_PARM_DESC(panic_recovery, "Restart into recovery after a kernel panic");

#define SEC_PON_NORMALBOOT		0x14
#define SEC_PON_KERNEL_PANIC		0x1c
#define SEC_RR_NORMAL			0x00000000
#define SEC_RR_REBOOT			0x77665501
#define SEC_RR_RECOVERY			0x77665502

struct sec_pon_reason {
	const char *cmd;
	u8 pon;
	bool imem_normal;
};

static const struct sec_pon_reason sec_pon_reasons[] = {
	{ "userrequested", 0x14 },
	{ "GlobalActions restart", 0x14 },
	{ "silent.sec", 0x14 },
	{ "download", 0x15 },
	{ "nvbackup", 0x16 },
	{ "nvrestore", 0x17 },
	{ "nverase", 0x18 },
	{ "nvrecovery", 0x19 },
	{ "cpmem_on", 0x35 },
	{ "cpmem_off", 0x36 },
	{ "mbsmem_on", 0x3e },
	{ "mbsmem_off", 0x3f },
	{ "sud", 0, true },
	{ "debug", 0, true },
	{ "cpdebug", 0, true },
	{ "forceupload", 0, true },
};

static u8 sec_pon_opt(const char *cmd, unsigned long opt)
{
	if (!strncmp(cmd, "sud", 3))
		return 0x20 | (opt & 0xf);
	if (!strncmp(cmd, "cpdebug", 7))
		return opt == 0x5500 ? 0x33 : opt == 0x55ff ? 0x34 : 0;
	if (!strncmp(cmd, "debug", 5))
		return opt == 0x4f4c ? 0x30 : opt == 0x494d ? 0x31 :
		       opt == 0x4948 ? 0x32 : 0;
	return opt ? 0x48 : 0x49;
}

static bool qcom_pon_need_warm(const char *cmd)
{
	return panic_in_progress() ||
	       (cmd && (!strncmp(cmd, "recovery", 8) || !strcmp(cmd, "edl")));
}

static void qcom_pon_sec_reason(struct qcom_pon *pon, const char *cmd)
{
	bool panic = panic_in_progress();
	u32 rr = SEC_RR_REBOOT;
	u8 reason = SEC_PON_NORMALBOOT;
	size_t i;

	if (panic && panic_recovery) {
		reason = pon->recovery_magic;
		rr = SEC_RR_RECOVERY;
	} else if (panic) {
		reason = SEC_PON_KERNEL_PANIC;
		rr = SEC_RR_NORMAL;
	} else if (!cmd || !*cmd) {
		rr = SEC_RR_NORMAL;
	} else if (!strncmp(cmd, "recovery", 8)) {
		reason = pon->recovery_magic;
		rr = SEC_RR_RECOVERY;
	} else {
		for (i = 0; i < ARRAY_SIZE(sec_pon_reasons); i++) {
			const struct sec_pon_reason *r = &sec_pon_reasons[i];
			size_t len = strlen(r->cmd);
			unsigned long opt;

			if (strncmp(cmd, r->cmd, len))
				continue;
			reason = r->pon;
			if (!reason)
				reason = kstrtoul(cmd + len, 0, &opt) ? 0 :
					 sec_pon_opt(cmd, opt);
			if (r->imem_normal)
				rr = SEC_RR_NORMAL;
			break;
		}
	}

	regmap_update_bits(pon->regmap, pon->baseaddr + PON_SOFT_RB_SPARE,
			   GENMASK(7, pon->reason_shift),
			   reason << pon->reason_shift);
	if (pon->imem_restart_reason)
		writel(rr, pon->imem_restart_reason);
}

static int qcom_pon_restart(struct sys_off_data *data)
{
	struct qcom_pon *pon = data->cb_data;
	u32 base = pon->baseaddr;
	u32 type = qcom_pon_need_warm(data->cmd) ?
		   PON_PS_HOLD_TYPE_WARM_RESET : pon->hard_reset_type;

	regmap_update_bits(pon->regmap, base + PON_PS_HOLD_RESET_CTL2,
			   PON_PS_HOLD_RESET_EN, 0);
	udelay(500);
	regmap_update_bits(pon->regmap, base + PON_PS_HOLD_RESET_CTL,
			   PON_PS_HOLD_TYPE_MASK, type);
	regmap_update_bits(pon->regmap, base + PON_PS_HOLD_RESET_CTL2,
			   PON_PS_HOLD_RESET_EN, PON_PS_HOLD_RESET_EN);

	if (pon->sec_restart_reasons && pon->reason_shift)
		qcom_pon_sec_reason(pon, data->cmd);

	return NOTIFY_DONE;
}

static int qcom_pon_reboot_mode_write(struct reboot_mode_driver *reboot,
				    unsigned int magic)
{
	struct qcom_pon *pon = container_of
			(reboot, struct qcom_pon, reboot_mode);
	int ret;

	ret = regmap_update_bits(pon->regmap,
				 pon->baseaddr + PON_SOFT_RB_SPARE,
				 GENMASK(7, pon->reason_shift),
				 magic << pon->reason_shift);
	if (ret < 0)
		dev_err(pon->dev, "update reboot mode bits failed\n");

	return ret;
}

static bool qcom_pon_has_modes(struct device_node *np)
{
	struct property *prop;

	for_each_property_of_node(np, prop)
		if (!strncmp(prop->name, "mode-", 5))
			return true;

	return false;
}

static int qcom_pon_probe(struct platform_device *pdev)
{
	struct qcom_pon *pon;
	long reason_shift;
	int error;

	pon = devm_kzalloc(&pdev->dev, sizeof(*pon), GFP_KERNEL);
	if (!pon)
		return -ENOMEM;

	pon->dev = &pdev->dev;

	pon->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!pon->regmap) {
		dev_err(&pdev->dev, "failed to locate regmap\n");
		return -ENODEV;
	}

	error = of_property_read_u32(pdev->dev.of_node, "reg",
				     &pon->baseaddr);
	if (error)
		return error;

	reason_shift = (long)of_device_get_match_data(&pdev->dev);

	/*
	 * The reboot-mode class names its device after the driver, so only one
	 * PON can register. A secondary PMIC has no modes and does not need it.
	 */
	if (reason_shift != NO_REASON_SHIFT &&
	    qcom_pon_has_modes(pdev->dev.of_node)) {
		pon->reboot_mode.dev = &pdev->dev;
		pon->reason_shift = reason_shift;
		pon->reboot_mode.write = qcom_pon_reboot_mode_write;
		error = devm_reboot_mode_register(&pdev->dev, &pon->reboot_mode);
		if (error) {
			dev_err(&pdev->dev, "can't register reboot mode\n");
			return error;
		}
	}

	of_property_read_u32(pdev->dev.of_node, "mode-recovery",
			     &pon->recovery_magic);

	pon->hard_reset_type = PON_PS_HOLD_TYPE_HARD_RESET;
	of_property_read_u32(pdev->dev.of_node, "qcom,hard-reset-type",
			     &pon->hard_reset_type);
	pon->sec_restart_reasons = of_property_read_bool(pdev->dev.of_node,
							 "qcom,sec-restart-reasons");

	{
		u32 imem;

		if (!of_property_read_u32(pdev->dev.of_node,
					  "qcom,imem-restart-reason", &imem))
			pon->imem_restart_reason = devm_ioremap(&pdev->dev, imem, 4);
	}

	if (of_property_read_bool(pdev->dev.of_node, "qcom,s2-warm-reset")) {
		u32 b = pon->baseaddr;
		unsigned int ctl = 0, ctl2 = 0;

		regmap_update_bits(pon->regmap, b + PON_KPDPWR_RESIN_S2_CTL2,
				   PON_PS_HOLD_RESET_EN, 0);
		udelay(500);
		regmap_update_bits(pon->regmap, b + PON_KPDPWR_RESIN_S2_CTL,
				   PON_PS_HOLD_TYPE_MASK, PON_PS_HOLD_TYPE_WARM_RESET);
		regmap_update_bits(pon->regmap, b + PON_KPDPWR_RESIN_S2_CTL2,
				   PON_PS_HOLD_RESET_EN, PON_PS_HOLD_RESET_EN);
		regmap_update_bits(pon->regmap, b + PON_PS_HOLD_RESET_CTL2,
				   PON_PS_HOLD_RESET_EN, 0);
		udelay(500);
		regmap_update_bits(pon->regmap, b + PON_PS_HOLD_RESET_CTL,
				   PON_PS_HOLD_TYPE_MASK, PON_PS_HOLD_TYPE_WARM_RESET);
		regmap_update_bits(pon->regmap, b + PON_PS_HOLD_RESET_CTL2,
				   PON_PS_HOLD_RESET_EN, PON_PS_HOLD_RESET_EN);
		regmap_read(pon->regmap, b + PON_KPDPWR_RESIN_S2_CTL, &ctl);
		regmap_read(pon->regmap, b + PON_KPDPWR_RESIN_S2_CTL2, &ctl2);
		dev_info(&pdev->dev, "kpdpwr+resin s2 ctl=%#x ctl2=%#x\n", ctl, ctl2);
	}

	if (of_property_read_bool(pdev->dev.of_node, "qcom,warm-reset")) {
		error = devm_register_sys_off_handler(&pdev->dev,
				SYS_OFF_MODE_RESTART, qcom_pon_restart_prio--,
				qcom_pon_restart, pon);
		if (error)
			return error;
	}

	platform_set_drvdata(pdev, pon);

	return devm_of_platform_populate(&pdev->dev);
}

static const struct of_device_id qcom_pon_id_table[] = {
	{ .compatible = "qcom,pm8916-pon", .data = (void *)GEN1_REASON_SHIFT },
	{ .compatible = "qcom,pm8941-pon", .data = (void *)NO_REASON_SHIFT },
	{ .compatible = "qcom,pms405-pon", .data = (void *)GEN1_REASON_SHIFT },
	{ .compatible = "qcom,pm8998-pon", .data = (void *)GEN2_REASON_SHIFT },
	{ .compatible = "qcom,pmk8350-pon", .data = (void *)GEN2_REASON_SHIFT },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_pon_id_table);

static struct platform_driver qcom_pon_driver = {
	.probe = qcom_pon_probe,
	.driver = {
		.name = "qcom-pon",
		.of_match_table = qcom_pon_id_table,
	},
};
module_platform_driver(qcom_pon_driver);

MODULE_DESCRIPTION("Qualcomm Power On driver");
MODULE_LICENSE("GPL v2");
