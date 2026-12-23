// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPU DVFS for SDM660 through the OSM (Operating State Manager) and the
 * CPRh voltage controllers, for devices where TrustZone owns the OSM
 * sequencer (no "qcom,osm-no-tz" downstream). Follows the downstream
 * clk-cpu-osm-660.c and cprh-kbss-regulator.c programming.
 *
 * Voltages are open-loop: every CPRh corner runs at the stock ceiling
 * voltage, without closed-loop CPR.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/interconnect.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq_work.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <dt-bindings/interconnect/qcom,rpm-icc.h>

/* OSM, one 8 KiB window per cluster */
#define OSM_CLUSTER_SIZE		0x2000
#define SEQ_REG(n)			(0x300 + (n) * 4)
#define ENABLE_REG			0x1004
#define CC_ZERO_BEHAV_CTRL		0x100c
#define SPM_CC_HYSTERESIS		0x101c
#define SPM_CC_DCVS_DISABLE		0x1020
#define SPM_CORE_RET_MAPPING		0x1024
#define LLM_FREQ_VOTE_HYSTERESIS	0x102c
#define LLM_VOLT_VOTE_HYSTERESIS	0x1030
#define LLM_INTF_DCVS_DISABLE		0x1034
#define SEQ_REG1_OFFSET			0x1048
#define PDN_FSM_CTRL_REG		0x1070
#define CC_BOOST_TIMER_REG0		0x1074
#define DCVS_BOOST_TIMER_REG0		0x1084
#define PS_BOOST_TIMER_REG0		0x1094
#define BOOST_PROG_SYNC_DELAY_REG	0x10a0
#define DROOP_CTRL_REG			0x10a4
#define DROOP_RELEASE_TIMER_CTRL	0x10a8
#define DROOP_UNSTALL_TIMER_CTRL_REG	0x10ac
#define DROOP_WAIT_TO_RELEASE_TIMER_CTRL0_REG 0x10b0
#define DCVS_DROOP_TIMER_CTRL		0x10b8
#define DROOP_PROG_SYNC_DELAY_REG	0x10bc
#define OSM_PLL_SW_OVERRIDE_EN		0x10c0
#define INDEX_REG			0x1150
#define FREQ_REG			0x1154
#define VOLT_REG			0x1158
#define OVERRIDE_REG			0x115c
#define SPARE_REG			0x1164
#define OSM_REG_SIZE			32
#define OSM_TABLE_SIZE			40
#define OSM_CYCLE_COUNTER_CTRL_REG	0x1f00
#define DCVS_PERF_STATE_DESIRED_REG	0x1f10

#define CC_BOOST_EN			BIT(0)
#define PS_BOOST_EN			BIT(1)
#define DCVS_BOOST_EN			BIT(2)
#define PC_RET_EXIT_DROOP_EN		BIT(3)
#define WFX_DROOP_EN			BIT(4)
#define DCVS_DROOP_EN			BIT(5)

#define OSM_SEQ_MINUS_ONE		0xff
#define OSM_CLK_RATE			200000000
#define XO_RATE				19200000
#define PLL_WAIT_LOCK_NS		10000
#define SAFE_FREQ_WAIT_NS		5000
#define DEXT_DECREMENT_WAIT_NS		1000

/* APCS common: OSM clock RCG (LMH_CMD_RCGR) */
#define OSM_RCG_CMD			0x12c
#define OSM_RCG_CFG			0x130

/* CPRh */
#define CPR3_REG_CPR_CTL		0x4
#define CPR3_CPR_CTL_LOOP_EN		BIT(0)
#define CPR3_REG_CPR_TIMER_AUTO_CONT	0xc
#define CPR3_REG_CPR_STEP_QUOT		0x14
#define CPR3_REG_GCNT(ro)		(0xa0 + 4 * (ro))
#define CPR3_REG_THRESH			0x808
#define CPR3_REG_RO_MASK		0x80c
#define CPR3_REG_TARGET_QUOT(ro)	(0x840 + 4 * (ro))
#define CPR4_REG_MISC			0x700
#define CPR4_MISC_RESET_STEP_QUOT_LOOP_EN BIT(2)
#define CPR4_REG_SAW_ERROR_STEP_LIMIT	0x7a4
#define CPR4_REG_MARGIN_TEMP_CORE_TIMERS 0x7a8
#define CPR4_SETTLE_VOLTAGE_COUNT	GENMASK(28, 18)
#define CPR4_REG_MARGIN_ADJ_CTL		0x7f8
#define CPR4_MARGIN_ADJ_HW_CLOSED_LOOP	BIT(4)
#define CPR4_MARGIN_ADJ_PER_RO_KV_MARGIN BIT(7)
#define CPR4_MARGIN_ADJ_PMIC_STEP_SIZE	GENMASK(16, 12)
#define CPRH_REG_CORNER(n)		(0x3a00 + 4 * (n))
#define CPRH_CORNER_INIT_VOLTAGE	GENMASK(7, 0)
#define CPRH_CORNER_FLOOR_VOLTAGE	GENMASK(15, 8)
#define CPRH_CORNER_QUOT_DELTA		GENMASK(24, 16)
#define CPRH_CORNER_RO_SEL		GENMASK(28, 25)
#define CPRH_CORNER_CPR_CL_DISABLE	BIT(29)
#define CPRH_REG_CTL			0x3aa0
#define CPRH_CTL_OSM_ENABLED		BIT(0)
#define CPRH_CTL_BASE_VOLTAGE		GENMASK(10, 1)
#define CPRH_CTL_MODE_SWITCH_DELAY	GENMASK(24, 17)
#define CPRH_CTL_VOLTAGE_MULTIPLIER	GENMASK(28, 25)
#define CPRH_REG_STATUS			0x3aa4

#define CPR_CLK_RATE			19200000
#define CPR_BASE_UV			400000
#define CPR_STEP_UV			4000
#define APM_THRESHOLD_UV		872000
#define APM_CROSSOVER_UV		872000

#define APM_HYSTERESIS_UV		20000
#define CPR_SENSOR_TIME_NS		1000
#define CPR_DELTA_QUOT_STEP		4
#define CPR_RO_COUNT			16
#define FUSE_CORNERS			5
#define FUSE_STEP_UV			10000
#define QUOT_OFFSET_SCALE		5

#define MAX_CORNERS			8

#define SAW_AVS_CTL			0x904
#define SAW_AVS_LIMIT			0x908
#define SAW_PMIC_STS			0xc18
#define SAW_AVS_LIMIT_VAL		0x4580458

struct osm_row {
	u32 freq_khz;
	u32 freq_data;
	u32 override;
	u8 spare;
	u8 vc;		/* 1-based virtual corner */
};

struct osm_fuse {
	u8 row, start, end;
};

/* Fused CPR parameters and the KBSS tuning from the stock device tree */
struct osm_cpr_data {
	struct osm_fuse ro_sel[FUSE_CORNERS][2];
	struct osm_fuse init_volt[FUSE_CORNERS][2];
	struct osm_fuse quot[FUSE_CORNERS][2];
	struct osm_fuse quot_offset[FUSE_CORNERS][2];
	u32 ref_uv[FUSE_CORNERS];
	s32 ol_adj_uv[FUSE_CORNERS];
	s32 cl_adj_uv[FUSE_CORNERS];
	u16 ro_scale[CPR_RO_COUNT];
	u8 fmax[FUSE_CORNERS];			/* highest corner of each fuse corner */
	u32 floor_range_uv[MAX_CORNERS];
	const u32 *corner_khz[8];		/* per speed bin */
};

struct osm_cluster_data {
	const char *name;
	const u32 *ceiling_uv;
	const u32 *floor_uv;
	unsigned int num_corners;
	const struct osm_cpr_data *cpr;
	u32 saw_avs_ctl;
	const struct osm_row *lut[8];	/* per speed bin */
	unsigned int lut_len[8];
};

#define ROW(f, d, o, s, v) { (f) / 1000, d, o, s, v }

static const struct osm_row pwrcl_lut_01[] = {
	ROW(300000000, 0x0004000f, 0x01200020, 1, 1),
	ROW(633600000, 0x05040021, 0x03200020, 1, 2),
	ROW(902400000, 0x0404002f, 0x04260026, 1, 3),
	ROW(1113600000, 0x0404003a, 0x052e002e, 2, 4),
	ROW(1401600000, 0x04040049, 0x073a003a, 2, 5),
	ROW(1536000000, 0x04040050, 0x08400040, 2, 6),
	ROW(1747200000, 0x0404005b, 0x09480048, 2, 7),
	ROW(1843200000, 0x04040060, 0x094c004c, 3, 8),
};

static const struct osm_row pwrcl_lut_3[] = {
	ROW(300000000, 0x0004000f, 0x01200020, 1, 1),
	ROW(633600000, 0x05040021, 0x03200020, 1, 2),
	ROW(902400000, 0x0404002f, 0x04260026, 1, 3),
	ROW(1113600000, 0x0404003a, 0x052e002e, 2, 4),
	ROW(1401600000, 0x04040049, 0x073a003a, 2, 5),
	ROW(1536000000, 0x04040050, 0x08400040, 2, 6),
	ROW(1612800000, 0x04040054, 0x09430043, 2, 7),
};

static const struct osm_row perfcl_lut_0[] = {
	ROW(300000000, 0x0004000f, 0x01200020, 1, 1),
	ROW(1113600000, 0x0404003a, 0x052e002e, 1, 2),
	ROW(1401600000, 0x04040049, 0x073a003a, 2, 3),
	ROW(1747200000, 0x0404005b, 0x09480048, 2, 4),
	ROW(1958400000, 0x04040066, 0x0a510051, 2, 5),
	ROW(2150400000U, 0x04040070, 0x0b590059, 2, 6),
	ROW(2457600000U, 0x04040080, 0x0c660066, 3, 7),
};

static const struct osm_row perfcl_lut_1[] = {
	ROW(300000000, 0x0004000f, 0x01200020, 1, 1),
	ROW(1113600000, 0x0404003a, 0x052e002e, 1, 2),
	ROW(1401600000, 0x04040049, 0x073a003a, 2, 3),
	ROW(1747200000, 0x0404005b, 0x09480048, 2, 4),
	ROW(1958400000, 0x04040066, 0x0a510051, 2, 5),
	ROW(2150400000U, 0x04040070, 0x0b590059, 2, 6),
	ROW(2208000000U, 0x04040073, 0x0b5c005c, 3, 7),
};

static const struct osm_row perfcl_lut_3[] = {
	ROW(300000000, 0x0004000f, 0x01200020, 1, 1),
	ROW(1113600000, 0x0404003a, 0x052e002e, 1, 2),
	ROW(1401600000, 0x04040049, 0x073a003a, 2, 3),
	ROW(1747200000, 0x0404005b, 0x09480048, 2, 4),
	ROW(1804800000, 0x0404005e, 0x094b004b, 2, 5),
};

static const struct osm_row perfcl_lut_4[] = {
	ROW(300000000, 0x0004000f, 0x01200020, 1, 1),
	ROW(1113600000, 0x0404003a, 0x052e002e, 1, 2),
	ROW(1401600000, 0x04040049, 0x073a003a, 2, 3),
	ROW(1747200000, 0x0404005b, 0x09480048, 2, 4),
	ROW(1958400000, 0x04040066, 0x0a510051, 2, 5),
};

static const u32 pwrcl_ceiling[] = {
	724000, 724000, 724000, 788000, 868000, 1068000, 1068000, 1068000,
};

static const u32 pwrcl_floor[] = {
	588000, 588000, 596000, 652000, 712000, 744000, 784000, 844000,
};

static const u32 perfcl_ceiling[] = {
	724000, 724000, 788000, 868000, 988000, 988000, 1068000,
};

static const u32 perfcl_floor[] = {
	588000, 596000, 652000, 712000, 744000, 784000, 844000,
};

static const u32 pwrcl_khz_0[] = {
	300000, 633600, 902400, 1113600, 1401600, 1536000, 1747200, 1843200,
};

static const u32 pwrcl_khz_3[] = {
	300000, 633600, 902400, 1113600, 1401600, 1536000, 1612800, 1843200,
};

static const u32 perfcl_khz_0[] = {
	300000, 1113600, 1401600, 1747200, 1958400, 2150400, 2457600,
};

static const u32 perfcl_khz_1[] = {
	300000, 1113600, 1401600, 1747200, 1958400, 2150400, 2208000,
};

static const u32 perfcl_khz_3[] = {
	300000, 1113600, 1401600, 1747200, 1804800, 2150400, 2208000,
};

static const struct osm_cpr_data pwrcl_cpr = {
	.ro_sel = { {{67, 12, 15}}, {{67, 8, 11}}, {{65, 56, 59}}, {{67, 4, 7}}, {{67, 0, 3}} },
	.init_volt = { {{67, 34, 39}}, {{67, 28, 33}}, {{71, 3, 8}}, {{67, 22, 27}}, {{67, 16, 21}} },
	.quot = { {{68, 12, 23}}, {{68, 0, 11}}, {{71, 9, 20}}, {{67, 52, 63}}, {{67, 40, 51}} },
	.quot_offset = { {}, {{68, 38, 44}}, {{71, 21, 27}}, {{68, 31, 37}}, {{68, 24, 30}} },
	.ref_uv = { 644000, 724000, 788000, 868000, 1068000 },
	.ol_adj_uv = { -4000, 4000, 7000, 19000, -8000 },
	.cl_adj_uv = { -32000, -30000, -29000, -23000, -21000 },
	.ro_scale = { 3600, 3600, 3830, 2430, 2520, 2700, 1790, 1760,
		      1970, 1880, 2110, 2010, 2510, 4900, 4370, 4780 },
	.fmax = { 1, 2, 3, 4, 7 },
	.floor_range_uv = { 32000, 32000, 32000, 40000, 44000, 40000, 40000, 40000 },
	.corner_khz = { pwrcl_khz_0, pwrcl_khz_0, NULL, pwrcl_khz_3, pwrcl_khz_0 },
};

static const struct osm_cpr_data perfcl_cpr = {
	.ro_sel = { {{68, 61, 63}, {69, 0, 0}}, {{69, 1, 4}}, {{68, 57, 60}}, {{68, 53, 56}},
		    {{66, 14, 17}} },
	.init_volt = { {{69, 17, 22}}, {{69, 23, 28}}, {{69, 11, 16}}, {{69, 5, 10}}, {{70, 42, 47}} },
	.quot = { {{69, 53, 63}, {70, 0, 0}}, {{70, 1, 12}}, {{69, 41, 52}}, {{69, 29, 40}},
		  {{70, 48, 59}} },
	.quot_offset = { {}, {{70, 27, 33}}, {{70, 20, 26}}, {{70, 13, 19}},
			 {{70, 60, 63}, {71, 0, 2}} },
	.ref_uv = { 724000, 788000, 868000, 988000, 1068000 },
	.ol_adj_uv = { 16000, 27000, 39000, 39000, 20000 },
	.cl_adj_uv = { -22000, -9000, -7000, -2000, 11000 },
	.ro_scale = { 4040, 4230, 0, 2210, 2560, 2450, 2230, 2220,
		      2410, 2300, 2560, 2470, 1600, 3120, 2620, 2280 },
	.fmax = { 1, 2, 3, 5, 6 },
	.floor_range_uv = { 40000, 40000, 40000, 40000, 66000, 66000, 40000 },
	.corner_khz = { perfcl_khz_0, perfcl_khz_1, NULL, perfcl_khz_3, perfcl_khz_1 },
};

static const struct osm_fuse speed_bin_fuse[2] = { {38, 29, 31} };
static const struct osm_fuse fusing_rev_fuse[2] = { {71, 28, 30} };

#define LUT(bin, t) .lut[bin] = t, .lut_len[bin] = ARRAY_SIZE(t)

static const struct osm_cluster_data osm_clusters[] = {
	{
		.name = "pwrcl",
		.ceiling_uv = pwrcl_ceiling,
		.floor_uv = pwrcl_floor,
		.num_corners = ARRAY_SIZE(pwrcl_ceiling),
		.cpr = &pwrcl_cpr,
		.saw_avs_ctl = 0x101c031,
		LUT(0, pwrcl_lut_01), LUT(1, pwrcl_lut_01),
		LUT(3, pwrcl_lut_3), LUT(4, pwrcl_lut_01),
	}, {
		.name = "perfcl",
		.ceiling_uv = perfcl_ceiling,
		.floor_uv = perfcl_floor,
		.num_corners = ARRAY_SIZE(perfcl_ceiling),
		.cpr = &perfcl_cpr,
		.saw_avs_ctl = 0x1010031,
		LUT(0, perfcl_lut_0), LUT(1, perfcl_lut_1),
		LUT(3, perfcl_lut_3), LUT(4, perfcl_lut_4),
	},
};

struct osm_cluster {
	struct device *dev;
	const struct osm_cluster_data *data;
	void __iomem *base;
	phys_addr_t base_phys;
	void __iomem *cpr;
	void __iomem *saw;
	const struct osm_row *lut;
	unsigned int lut_len;
	u32 volt_uv[MAX_CORNERS];
	u32 floor_uv[MAX_CORNERS];
	u32 quot[MAX_CORNERS];
	u8 ro[MAX_CORNERS];
	u32 apm_threshold_vc;
	u32 apm_threshold_pre_vc;
	u32 apm_crossover_vc;
	struct cpufreq_frequency_table *table;
};

struct osm_drv {
	struct device *dev;
	struct osm_cluster cluster[2];
	void __iomem *apcs_common;
	struct clk *rbcpr_clk;
	struct clk *gpll0_clk;
};

static struct osm_drv *osm_drv;

static u32 osm_ns(u32 ns)
{
	return div_u64((u64)OSM_CLK_RATE * ns, NSEC_PER_SEC);
}

static void osm_rmw_or(struct osm_cluster *c, u32 reg, u32 val)
{
	writel_relaxed(readl_relaxed(c->base + reg) | val, c->base + reg);
}

static void osm_scm_write(struct osm_cluster *c, u32 reg, u32 val)
{
	int ret = qcom_scm_io_writel(c->base_phys + reg, val);

	if (ret)
		dev_warn(c->dev, "%s: scm write %#x to %#x failed: %d\n",
			 c->data->name, val, reg, ret);
}

static void osm_dump(struct osm_cluster *c)
{
	int i;

	dev_dbg(c->dev, "%s: osm enable %#x desired %#x; cprh ctl %#x status %#x cpr_ctl %#x adj %#x\n",
		 c->data->name, readl_relaxed(c->base + ENABLE_REG),
		 readl_relaxed(c->base + DCVS_PERF_STATE_DESIRED_REG),
		 readl_relaxed(c->cpr + CPRH_REG_CTL),
		 readl_relaxed(c->cpr + CPRH_REG_STATUS),
		 readl_relaxed(c->cpr + CPR3_REG_CPR_CTL),
		 readl_relaxed(c->cpr + CPR4_REG_MARGIN_ADJ_CTL));
	dev_dbg(c->dev, "%s: saw avs ctl %#x pmic sts %#x; pstate %#x cycles %#x\n", c->data->name,
		 readl_relaxed(c->saw + SAW_AVS_CTL), readl_relaxed(c->saw + SAW_PMIC_STS),
		 readl_relaxed(c->base + 0x1c00), readl_relaxed(c->base + 0x1f04));
	for (i = 0; i < 10; i++)
		dev_dbg(c->dev, "%s: cprh corner[%d] %#010x\n", c->data->name,
			 i, readl_relaxed(c->cpr + CPRH_REG_CORNER(i)));
}

static bool closed_loop = true;
module_param(closed_loop, bool, 0444);
MODULE_PARM_DESC(closed_loop, "enable CPRh hardware closed-loop voltage control");

static u32 osm_fuse_read(void __iomem *efuse, const struct osm_fuse *f)
{
	u32 val = 0, bits = 0;
	int i;

	for (i = 0; i < 2 && f[i].row; i++) {
		u64 row = readq_relaxed(efuse + f[i].row * 8);
		u32 n = f[i].end - f[i].start + 1;

		val |= ((row >> f[i].start) & GENMASK_ULL(n - 1, 0)) << bits;
		bits += n;
	}

	return val;
}

static int osm_interp(u32 x1, int y1, u32 x2, int y2, u32 x)
{
	if (x1 >= x2 || y1 > y2 || x1 > x || x > x2)
		return y2;
	return y2 - div_u64((u64)(x2 - x) * (y2 - y1), x2 - x1);
}

static int osm_quot_adj(int ro_scale, int volt_uv)
{
	return div_s64((s64)ro_scale * volt_uv, 1000000);
}

/* Per-corner open-loop/floor voltages and CPR target quotients from fuses */
static void osm_cprh_calc(struct osm_cluster *c, void __iomem *efuse, unsigned int bin)
{
	const struct osm_cluster_data *d = c->data;
	const struct osm_cpr_data *p = d->cpr;
	const u32 *khz = p->corner_khz[bin];
	int fv[FUSE_CORNERS], qlo[FUSE_CORNERS], qhi[FUSE_CORNERS], rs[FUSE_CORNERS];
	u32 ro[FUSE_CORNERS], qo[FUSE_CORNERS];
	unsigned int i, j;

	for (i = 0; i < FUSE_CORNERS; i++) {
		u32 iv = osm_fuse_read(efuse, p->init_volt[i]);
		int steps = iv & BIT(5) ? -(int)(iv & 0x1f) : iv & 0x1f;

		ro[i] = osm_fuse_read(efuse, p->ro_sel[i]);
		qhi[i] = osm_fuse_read(efuse, p->quot[i]);
		qo[i] = osm_fuse_read(efuse, p->quot_offset[i]) * QUOT_OFFSET_SCALE;
		rs[i] = p->ro_scale[ro[i]];
		fv[i] = p->ref_uv[i] + steps * FUSE_STEP_UV + p->ol_adj_uv[i];
		if (i && fv[i] < fv[i - 1])
			fv[i] = fv[i - 1];
		dev_dbg(c->dev, "%s: fuse corner %u: open-loop %d uV, RO%u quot %d offset %u\n",
			d->name, i, fv[i], ro[i], qhi[i], qo[i]);
	}

	qlo[0] = qhi[0] = qhi[0] + osm_quot_adj(rs[0], p->cl_adj_uv[0]);
	for (i = 1; i < FUSE_CORNERS; i++) {
		qlo[i] = ro[i] == ro[i - 1] ? qhi[i - 1] : qhi[i] - qo[i];
		qhi[i] = max(qhi[i], qlo[i]);
	}
	for (i = 1; i < FUSE_CORNERS; i++) {
		qhi[i] += osm_quot_adj(rs[i], p->cl_adj_uv[i]);
		if (ro[i] == ro[i - 1])
			qlo[i] = qhi[i - 1];
		else
			qlo[i] += osm_quot_adj(rs[i], p->cl_adj_uv[i - 1]);
		qhi[i] = max(qhi[i], qlo[i]);
	}

	for (i = 0, j = 0; i < d->num_corners; i++) {
		int ol, fl = d->floor_uv[i], ceil = d->ceiling_uv[i];
		u32 q;

		while (j < FUSE_CORNERS - 1 && i > p->fmax[j])
			j++;
		if (j) {
			ol = osm_interp(khz[p->fmax[j - 1]], fv[j - 1], khz[p->fmax[j]], fv[j], khz[i]);
			q = osm_interp(khz[p->fmax[j - 1]], qlo[j], khz[p->fmax[j]], qhi[j], khz[i]);
		} else {
			ol = fv[0];
			q = qlo[0];
		}
		ol = clamp_t(int, roundup(ol, CPR_STEP_UV), fl, ceil);

		/* keep the corner on one side of the APM threshold */
		if (APM_THRESHOLD_UV > fl && APM_THRESHOLD_UV <= ceil && ol >= APM_THRESHOLD_UV)
			fl = max(fl, APM_THRESHOLD_UV - APM_HYSTERESIS_UV);
		/* the scaled open-loop voltage is the ceiling */
		fl = max_t(int, fl, roundup(ol - (int)p->floor_range_uv[i], CPR_STEP_UV));
		if (i && fl < c->floor_uv[i - 1])
			fl = c->floor_uv[i - 1];
		ol = max(ol, fl);

		if (i && ro[j] == c->ro[i - 1])
			q = max(q, c->quot[i - 1]);

		c->volt_uv[i] = ol;
		c->floor_uv[i] = fl;
		c->quot[i] = q;
		c->ro[i] = ro[j];
	}
}

static void osm_cprh_init(struct osm_cluster *c)
{
	const struct osm_cluster_data *d = c->data;
	void __iomem *cpr = c->cpr;
	unsigned int i, n = d->num_corners;
	u32 base[CPR_RO_COUNT], used = 0, val;

	memset(base, 0xff, sizeof(base));
	for (i = 0; i < n; i++) {
		used |= BIT(c->ro[i]);
		base[c->ro[i]] = min(base[c->ro[i]], c->quot[i]);
	}

	for (i = 0; i < CPR_RO_COUNT; i++)
		if (used & BIT(i))
			writel_relaxed(DIV_ROUND_UP(CPR_CLK_RATE / 1000 * CPR_SENSOR_TIME_NS,
						    1000000) - 1, cpr + CPR3_REG_GCNT(i));
	writel_relaxed(div_u64((u64)CPR_CLK_RATE * 5000000, NSEC_PER_SEC),
		       cpr + CPR3_REG_CPR_TIMER_AUTO_CONT);
	writel_relaxed(15 << 1 | 0 << 6 | 14 << 9, cpr + CPR3_REG_CPR_CTL);
	writel_relaxed(12 | 14 << 6, cpr + CPR3_REG_CPR_STEP_QUOT);
	/* consecutive up 0, down 2; up and down thresholds 2 */
	writel_relaxed(2 << 0 | 0 << 4 | 2 << 8 | 2 << 13, cpr + CPR3_REG_THRESH);

	writel_relaxed(GENMASK(CPR_RO_COUNT - 1, 0) & ~used, cpr + CPR3_REG_RO_MASK);
	for (i = 0; i < CPR_RO_COUNT; i++)
		writel_relaxed(used & BIT(i) ? base[i] : 0, cpr + CPR3_REG_TARGET_QUOT(i));

	val = readl_relaxed(cpr + CPR4_REG_MARGIN_ADJ_CTL);
	val &= ~(CPR4_MARGIN_ADJ_PMIC_STEP_SIZE | CPR4_MARGIN_ADJ_HW_CLOSED_LOOP |
		 GENMASK(31, 26));
	val |= FIELD_PREP(CPR4_MARGIN_ADJ_PMIC_STEP_SIZE, CPR_STEP_UV / 1000) |
	       CPR4_MARGIN_ADJ_PER_RO_KV_MARGIN;
	if (closed_loop)
		val |= CPR4_MARGIN_ADJ_HW_CLOSED_LOOP;
	writel_relaxed(val, cpr + CPR4_REG_MARGIN_ADJ_CTL);

	for (i = 0; i <= n; i++) {
		u32 ol = i < n ? c->volt_uv[i] : APM_CROSSOVER_UV;
		u32 fl = i < n ? c->floor_uv[i] : APM_CROSSOVER_UV;

		val = FIELD_PREP(CPRH_CORNER_INIT_VOLTAGE,
				 DIV_ROUND_UP(ol - CPR_BASE_UV, CPR_STEP_UV)) |
		      FIELD_PREP(CPRH_CORNER_FLOOR_VOLTAGE,
				 DIV_ROUND_UP(fl - CPR_BASE_UV, CPR_STEP_UV));
		if (i < n) {
			val |= FIELD_PREP(CPRH_CORNER_QUOT_DELTA,
					  DIV_ROUND_UP(c->quot[i] - base[c->ro[i]],
						       CPR_DELTA_QUOT_STEP)) |
			       FIELD_PREP(CPRH_CORNER_RO_SEL, c->ro[i]);
		}
		if (i == n || !closed_loop)
			val |= CPRH_CORNER_CPR_CL_DISABLE;
		writel_relaxed(val, cpr + CPRH_REG_CORNER(i));
		dev_dbg(c->dev, "%s: corner %u %#010x\n", d->name, i, val);
	}

	writel_relaxed(readl_relaxed(cpr + CPR4_REG_MISC) |
		       CPR4_MISC_RESET_STEP_QUOT_LOOP_EN, cpr + CPR4_REG_MISC);

	/* SAW error step limits: up 1, down 1 */
	val = readl_relaxed(cpr + CPR4_REG_SAW_ERROR_STEP_LIMIT) & ~GENMASK(9, 0);
	writel_relaxed(val | 1 | 1 << 5, cpr + CPR4_REG_SAW_ERROR_STEP_LIMIT);

	val = readl_relaxed(cpr + CPR4_REG_MARGIN_TEMP_CORE_TIMERS);
	val &= ~CPR4_SETTLE_VOLTAGE_COUNT;
	val |= FIELD_PREP(CPR4_SETTLE_VOLTAGE_COUNT,
			  div_u64((u64)CPR_CLK_RATE * 1760, NSEC_PER_SEC));
	writel_relaxed(val, cpr + CPR4_REG_MARGIN_TEMP_CORE_TIMERS);

	val = readl_relaxed(cpr + CPRH_REG_CTL);
	val &= ~(CPRH_CTL_MODE_SWITCH_DELAY | CPRH_CTL_BASE_VOLTAGE |
		 CPRH_CTL_VOLTAGE_MULTIPLIER);
	val |= FIELD_PREP(CPRH_CTL_MODE_SWITCH_DELAY,
			  div_u64((u64)CPR_CLK_RATE * 1042, NSEC_PER_SEC) / 4);
	val |= FIELD_PREP(CPRH_CTL_BASE_VOLTAGE, DIV_ROUND_UP(CPR_BASE_UV, CPR_STEP_UV));
	val |= FIELD_PREP(CPRH_CTL_VOLTAGE_MULTIPLIER, CPR_STEP_UV / 1000);
	val |= CPRH_CTL_OSM_ENABLED;
	writel_relaxed(val, cpr + CPRH_REG_CTL);

	writel_relaxed(readl_relaxed(cpr + CPR3_REG_CPR_CTL) | CPR3_CPR_CTL_LOOP_EN,
		       cpr + CPR3_REG_CPR_CTL);
	wmb();

	c->apm_crossover_vc = n;
}

static void osm_resolve_apm(struct osm_cluster *c)
{
	unsigned int i;

	c->apm_threshold_vc = 0;
	c->apm_threshold_pre_vc = 0;
	for (i = 0; i < c->lut_len; i++) {
		u32 vc = c->lut[i].vc - 1;

		if (c->volt_uv[vc] >= APM_THRESHOLD_UV) {
			c->apm_threshold_vc = vc;
			c->apm_threshold_pre_vc = vc ? vc - 1 : OSM_SEQ_MINUS_ONE;
			return;
		}
	}
	c->apm_threshold_vc = OSM_TABLE_SIZE - 1;
	c->apm_threshold_pre_vc = c->apm_threshold_vc - 1;
}

static void osm_setup_hw_table(struct osm_cluster *c)
{
	unsigned int i;

	for (i = 0; i < OSM_TABLE_SIZE; i++) {
		const struct osm_row *r = &c->lut[min(i, c->lut_len - 1)];
		u32 off = i * OSM_REG_SIZE;
		u32 vc = r->vc - 1;

		writel_relaxed(i, c->base + INDEX_REG + off);
		writel_relaxed(r->freq_data, c->base + FREQ_REG + off);
		writel_relaxed(FIELD_PREP(GENMASK(21, 16), vc) |
			       FIELD_PREP(GENMASK(11, 0), c->volt_uv[vc] / 1000),
			       c->base + VOLT_REG + off);
		writel_relaxed(r->override, c->base + OVERRIDE_REG + off);
		writel_relaxed(r->spare, c->base + SPARE_REG + off);
	}
}

static void osm_setup_policies(struct osm_cluster *c)
{
	/* qcom,down-timer = 1000 us, up-timer = 1000 us */
	osm_rmw_or(c, SPM_CC_HYSTERESIS, FIELD_PREP(GENMASK(31, 16), osm_ns(1000)));
	osm_rmw_or(c, SPM_CC_HYSTERESIS, FIELD_PREP(GENMASK(15, 0), osm_ns(1000)));
	writel_relaxed(0, c->base + CC_ZERO_BEHAV_CTRL);
	/* qcom,set-ret-inactive: treat cores in retention as active */
	writel_relaxed(0, c->base + SPM_CORE_RET_MAPPING);
	writel_relaxed(0, c->base + SPM_CC_DCVS_DISABLE);

	/* LLM frequency and voltage votes honoured, timers 327675 */
	osm_rmw_or(c, LLM_FREQ_VOTE_HYSTERESIS,
		   FIELD_PREP(GENMASK(31, 16), osm_ns(327675)) |
		   FIELD_PREP(GENMASK(15, 0), osm_ns(327675)));
	osm_rmw_or(c, LLM_VOLT_VOTE_HYSTERESIS,
		   FIELD_PREP(GENMASK(31, 16), osm_ns(327675)) |
		   FIELD_PREP(GENMASK(15, 0), osm_ns(327675)));

	/* cycle counter, OSM clock to XO ratio, XO edge */
	writel_relaxed(BIT(0) | FIELD_PREP(GENMASK(5, 1), OSM_CLK_RATE / XO_RATE - 1) |
		       BIT(8), c->base + OSM_CYCLE_COUNTER_CTRL_REG);
}

static void osm_boost_timers(struct osm_cluster *c, u32 reg0)
{
	osm_rmw_or(c, reg0, FIELD_PREP(GENMASK(15, 0), osm_ns(PLL_WAIT_LOCK_NS)) |
		   FIELD_PREP(GENMASK(31, 16), osm_ns(SAFE_FREQ_WAIT_NS)));
	osm_rmw_or(c, reg0 + 4, FIELD_PREP(GENMASK(15, 0), osm_ns(PLL_WAIT_LOCK_NS)) |
		   FIELD_PREP(GENMASK(31, 16), osm_ns(PLL_WAIT_LOCK_NS)));
	osm_rmw_or(c, reg0 + 8, FIELD_PREP(GENMASK(15, 0), osm_ns(DEXT_DECREMENT_WAIT_NS)));
}

/* boost, safe, ps, wfx, pc and droop FSMs, as enabled in the stock DT */
static void osm_setup_fsms(struct osm_cluster *c)
{
	osm_rmw_or(c, PDN_FSM_CTRL_REG, CC_BOOST_EN);
	osm_boost_timers(c, CC_BOOST_TIMER_REG0);
	osm_rmw_or(c, PDN_FSM_CTRL_REG, DCVS_BOOST_EN);
	osm_boost_timers(c, DCVS_BOOST_TIMER_REG0);
	osm_rmw_or(c, PDN_FSM_CTRL_REG, PS_BOOST_EN);
	osm_boost_timers(c, PS_BOOST_TIMER_REG0);
	writel_relaxed(0x5, c->base + BOOST_PROG_SYNC_DELAY_REG);

	osm_rmw_or(c, PDN_FSM_CTRL_REG, WFX_DROOP_EN);
	osm_rmw_or(c, DROOP_UNSTALL_TIMER_CTRL_REG, FIELD_PREP(GENMASK(31, 16), osm_ns(500)));
	osm_rmw_or(c, DROOP_WAIT_TO_RELEASE_TIMER_CTRL0_REG,
		   FIELD_PREP(GENMASK(31, 16), osm_ns(250)));

	osm_rmw_or(c, PDN_FSM_CTRL_REG, PC_RET_EXIT_DROOP_EN);
	osm_rmw_or(c, DROOP_UNSTALL_TIMER_CTRL_REG, FIELD_PREP(GENMASK(15, 0), osm_ns(500)));
	osm_rmw_or(c, DROOP_WAIT_TO_RELEASE_TIMER_CTRL0_REG,
		   FIELD_PREP(GENMASK(15, 0), osm_ns(250)));

	osm_rmw_or(c, PDN_FSM_CTRL_REG, DCVS_DROOP_EN);

	writel_relaxed(0x1, c->base + DROOP_PROG_SYNC_DELAY_REG);
	writel_relaxed(osm_ns(5), c->base + DROOP_RELEASE_TIMER_CTRL);
	writel_relaxed(osm_ns(500), c->base + DCVS_DROOP_TIMER_CTRL);
	osm_rmw_or(c, DROOP_CTRL_REG, BIT(31) | FIELD_PREP(GENMASK(22, 16), 0x2) |
		   FIELD_PREP(GENMASK(6, 0), 0x8));

	osm_rmw_or(c, OSM_PLL_SW_OVERRIDE_EN, BIT(0));
}

/* Secure sequencer registers: MEM-ACC levels and APM corners, through TZ. */
static void osm_setup_secure(struct osm_cluster *c)
{
	u32 map[3] = { 0, 0, 0 }, vc[4];
	unsigned int i, j = 0;
	u8 level = c->lut[0].spare;

	for (i = 0; i < c->lut_len && level != 3; i++) {
		if (c->lut[i].spare != level) {
			map[j++] = c->lut[i].vc - 2;
			level = c->lut[i].spare;
		}
	}
	vc[0] = map[0];
	vc[1] = map[0] + 1;
	vc[2] = map[1];
	vc[3] = map[1] + 1;
	for (i = 0; i < 4; i++)
		osm_scm_write(c, SEQ_REG(55 + i), vc[i]);
	for (i = 0; i < c->lut_len; i++)
		if (c->lut[i].vc - 1 == vc[3])
			osm_scm_write(c, SEQ_REG(32), c->lut[i].freq_data & 0xff);

	if (c->apm_threshold_vc)
		writel_relaxed(c->apm_threshold_vc, c->base + SEQ_REG1_OFFSET);
	osm_scm_write(c, SEQ_REG(72), c->apm_crossover_vc);
	osm_scm_write(c, SEQ_REG(15), c->apm_threshold_vc);
	osm_scm_write(c, SEQ_REG(31), c->apm_threshold_pre_vc);
	osm_scm_write(c, SEQ_REG(76), 0x39 | c->apm_threshold_vc << 6);

	dev_info(c->dev, "%s: mem-acc vc %u %u %u %u, apm threshold %u crossover %u\n",
		 c->data->name, vc[0], vc[1], vc[2], vc[3], c->apm_threshold_vc,
		 c->apm_crossover_vc);
}

/* OSM clock: 200 MHz from hmss_gpll0 (300 MHz) / 1.5 */
static int osm_setup_clk(struct osm_drv *drv)
{
	u32 val;

	writel_relaxed(1 << 8 | 2, drv->apcs_common + OSM_RCG_CFG);
	/* keep ROOT_EN (bit 1): the RCG has no branch voting for it */
	writel_relaxed(readl_relaxed(drv->apcs_common + OSM_RCG_CMD) | BIT(1) | BIT(0),
		       drv->apcs_common + OSM_RCG_CMD);
	return readl_relaxed_poll_timeout(drv->apcs_common + OSM_RCG_CMD, val,
					  !(val & BIT(0)), 1, 500);
}

static int osm_cluster_of_cpu(unsigned int cpu)
{
	struct device_node *np = of_cpu_device_node_get(cpu);
	const __be32 *reg;
	u64 hwid;

	if (!np)
		return -ENODEV;
	reg = of_get_property(np, "reg", NULL);
	hwid = reg ? of_read_number(reg, of_n_addr_cells(np)) : 0;
	of_node_put(np);

	return (hwid >> 8) & 0xff ? 1 : 0;
}

/*
 * Lowest DDR bandwidth for a CPU frequency, from the downstream
 * "mincpubw-cpufreq" maps. An entry applies up to and including its frequency,
 * the last one also above it.
 */
#define OSM_MBPS(mbps)		((u32)((u64)(mbps) * 1048576 / 1000))

struct osm_bw_map {
	u32 khz;
	u32 peak_kbps;
};

static const struct osm_bw_map osm_bw_maps[2][5] = {
	{	/* pwrcl */
		{ 633600, OSM_MBPS(762) },
		{ 1401600, OSM_MBPS(1571) },
		{ 1881600, OSM_MBPS(2929) },
	}, {	/* perfcl */
		{ 1113600, OSM_MBPS(762) },
		{ 1401600, OSM_MBPS(2086) },
		{ 1747200, OSM_MBPS(2929) },
		{ 2150400, OSM_MBPS(3879) },
		{ 2457600, OSM_MBPS(6881) },
	},
};

/* Lower the vote late, so that short dips do not flood the RPM */
#define OSM_BW_DOWN_DELAY	msecs_to_jiffies(20)

static struct {
	struct icc_path *path;
	struct workqueue_struct *wq;
	struct irq_work irq_work;
	struct delayed_work work;
	u32 want[2];
	u32 cur;
} osm_bw;

static u32 osm_bw_wanted(void)
{
	return max(READ_ONCE(osm_bw.want[0]), READ_ONCE(osm_bw.want[1]));
}

static void osm_bw_work(struct work_struct *work)
{
	u32 bw = osm_bw_wanted();

	if (bw == osm_bw.cur)
		return;
	if (!icc_set_bw(osm_bw.path, 0, bw))
		WRITE_ONCE(osm_bw.cur, bw);
}

static void osm_bw_irq_work(struct irq_work *work)
{
	if (osm_bw_wanted() > READ_ONCE(osm_bw.cur))
		mod_delayed_work(osm_bw.wq, &osm_bw.work, 0);
	else
		queue_delayed_work(osm_bw.wq, &osm_bw.work, OSM_BW_DOWN_DELAY);
}

/* Called with the runqueue lock held on a fast switch */
static void osm_bw_update(struct osm_cluster *c, unsigned int index)
{
	unsigned int cl = c - osm_drv->cluster;
	const struct osm_bw_map *map = osm_bw_maps[cl];
	u32 khz = c->lut[index].freq_khz;
	unsigned int i = 0;

	if (!osm_bw.path)
		return;

	while (i < ARRAY_SIZE(osm_bw_maps[0]) - 1 && map[i + 1].khz &&
	       map[i].khz < khz)
		i++;

	if (READ_ONCE(osm_bw.want[cl]) == map[i].peak_kbps)
		return;

	WRITE_ONCE(osm_bw.want[cl], map[i].peak_kbps);
	irq_work_queue(&osm_bw.irq_work);
}

static void osm_bw_exit(void *data)
{
	irq_work_sync(&osm_bw.irq_work);
	cancel_delayed_work_sync(&osm_bw.work);
	destroy_workqueue(osm_bw.wq);
	memset(&osm_bw, 0, sizeof(osm_bw));
}

static int osm_bw_init(struct device *dev)
{
	struct icc_path *path;

	path = devm_of_icc_get(dev, "cpu-mem");
	if (IS_ERR_OR_NULL(path))
		return PTR_ERR_OR_ZERO(path);

	/* The CPUs need no memory while they sleep */
	icc_set_tag(path, RPM_ACTIVE_TAG);

	osm_bw.wq = alloc_workqueue("osm_bw", WQ_HIGHPRI | WQ_UNBOUND | WQ_FREEZABLE, 1);
	if (!osm_bw.wq)
		return -ENOMEM;

	init_irq_work(&osm_bw.irq_work, osm_bw_irq_work);
	INIT_DELAYED_WORK(&osm_bw.work, osm_bw_work);
	osm_bw.path = path;

	return devm_add_action_or_reset(dev, osm_bw_exit, NULL);
}

static int osm_cpufreq_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	struct osm_cluster *c = policy->driver_data;

	writel_relaxed(index, c->base + DCVS_PERF_STATE_DESIRED_REG);
	osm_bw_update(c, index);
	return 0;
}

static unsigned int osm_cpufreq_fast_switch(struct cpufreq_policy *policy,
					    unsigned int target_freq)
{
	struct osm_cluster *c = policy->driver_data;
	unsigned int index = policy->cached_resolved_idx;

	writel_relaxed(index, c->base + DCVS_PERF_STATE_DESIRED_REG);
	osm_bw_update(c, index);
	return policy->freq_table[index].frequency;
}

static unsigned int osm_cpufreq_get(unsigned int cpu)
{
	struct cpufreq_policy *policy = cpufreq_cpu_get_raw(cpu);
	struct osm_cluster *c;
	u32 index;

	if (!policy)
		return 0;
	c = policy->driver_data;
	index = readl_relaxed(c->base + DCVS_PERF_STATE_DESIRED_REG);
	return index < c->lut_len ? c->lut[index].freq_khz : 0;
}

static int osm_cpufreq_init(struct cpufreq_policy *policy)
{
	int cl = osm_cluster_of_cpu(policy->cpu);
	struct osm_cluster *c;
	unsigned int cpu;

	if (cl < 0)
		return cl;
	c = &osm_drv->cluster[cl];

	for_each_possible_cpu(cpu)
		if (osm_cluster_of_cpu(cpu) == cl)
			cpumask_set_cpu(cpu, policy->cpus);

	policy->driver_data = c;
	policy->freq_table = c->table;
	policy->cpuinfo.transition_latency = 50 * NSEC_PER_USEC;
	policy->fast_switch_possible = true;

	return 0;
}

static struct cpufreq_driver osm_cpufreq_driver = {
	.name		= "sdm660-osm",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_HAVE_GOVERNOR_PER_POLICY |
			  CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= osm_cpufreq_target_index,
	.fast_switch	= osm_cpufreq_fast_switch,
	.get		= osm_cpufreq_get,
	.init		= osm_cpufreq_init,
};

static int osm_build_table(struct osm_cluster *c)
{
	unsigned int i;

	c->table = devm_kcalloc(c->dev, c->lut_len + 1, sizeof(*c->table), GFP_KERNEL);
	if (!c->table)
		return -ENOMEM;
	for (i = 0; i < c->lut_len; i++) {
		c->table[i].driver_data = i;
		c->table[i].frequency = c->lut[i].freq_khz;
	}
	c->table[i].frequency = CPUFREQ_TABLE_END;

	return 0;
}

static int osm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct osm_drv *drv;
	struct resource *res;
	void __iomem *osm, *efuse;
	struct resource fuse_res;
	unsigned int bin, rev, i;
	int ret;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	drv = devm_kzalloc(dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return -ENOMEM;
	drv->dev = dev;

	osm = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(osm))
		return PTR_ERR(osm);
	drv->apcs_common = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(drv->apcs_common))
		return PTR_ERR(drv->apcs_common);

	/* the QFPROM is also mapped by nvmem */
	ret = of_address_to_resource(dev->of_node, 4, &fuse_res);
	if (ret)
		return ret;
	efuse = devm_ioremap(dev, fuse_res.start, resource_size(&fuse_res));
	if (!efuse)
		return -ENOMEM;
	bin = osm_fuse_read(efuse, speed_bin_fuse);
	rev = osm_fuse_read(efuse, fusing_rev_fuse);

	drv->rbcpr_clk = devm_clk_get_enabled(dev, "rbcpr");
	if (IS_ERR(drv->rbcpr_clk))
		return dev_err_probe(dev, PTR_ERR(drv->rbcpr_clk), "no rbcpr clock\n");
	drv->gpll0_clk = devm_clk_get(dev, "gpll0");
	if (IS_ERR(drv->gpll0_clk))
		return dev_err_probe(dev, PTR_ERR(drv->gpll0_clk), "no gpll0 clock\n");

	ret = osm_bw_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up the DDR vote\n");

	for (i = 0; i < 2; i++) {
		struct osm_cluster *c = &drv->cluster[i];

		c->dev = dev;
		c->data = &osm_clusters[i];
		c->base = osm + i * OSM_CLUSTER_SIZE;
		c->base_phys = res->start + i * OSM_CLUSTER_SIZE;
		c->cpr = devm_platform_ioremap_resource(pdev, 2 + i);
		if (IS_ERR(c->cpr))
			return PTR_ERR(c->cpr);
		c->saw = devm_platform_ioremap_resource(pdev, 5 + i);
		if (IS_ERR(c->saw))
			return PTR_ERR(c->saw);
		if (bin >= ARRAY_SIZE(c->data->lut) || !c->data->lut[bin])
			return dev_err_probe(dev, -EINVAL, "unsupported speed bin %u\n", bin);
		c->lut = c->data->lut[bin];
		c->lut_len = c->data->lut_len[bin];
		osm_cprh_calc(c, efuse, bin);
		ret = osm_build_table(c);
		if (ret)
			return ret;
	}
	devm_iounmap(dev, efuse);

	/* Already running (module reload): only rebuild the tables */
	if (readl_relaxed(drv->cluster[0].base + ENABLE_REG) &&
	    readl_relaxed(drv->cluster[1].base + ENABLE_REG)) {
		goto register_cpufreq;
	}

	for (i = 0; i < 2; i++) {
		struct osm_cluster *c = &drv->cluster[i];

		osm_cprh_init(c);
		osm_resolve_apm(c);
		osm_setup_policies(c);
		osm_setup_hw_table(c);
		osm_setup_fsms(c);
		osm_setup_secure(c);
	}

	ret = clk_set_rate(drv->gpll0_clk, 300000000);
	if (!ret)
		ret = clk_prepare_enable(drv->gpll0_clk);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up hmss_gpll0\n");
	ret = osm_setup_clk(drv);
	if (ret) {
		clk_disable_unprepare(drv->gpll0_clk);
		return dev_err_probe(dev, ret, "OSM clock update timed out\n");
	}

	for (i = 0; i < 2; i++) {
		struct osm_cluster *c = &drv->cluster[i];

		writel_relaxed(c->data->saw_avs_ctl, c->saw + SAW_AVS_CTL);
		writel_relaxed(SAW_AVS_LIMIT_VAL, c->saw + SAW_AVS_LIMIT);
		writel_relaxed(0, c->base + DCVS_PERF_STATE_DESIRED_REG);
		wmb();
		udelay(5);
		writel_relaxed(1, c->base + ENABLE_REG);
		wmb();
		udelay(5);
		osm_dump(c);
	}
	dev_info(dev, "OSM enabled, speed bin %u, CPR fusing rev %u, %s-loop CPR\n",
		 bin, rev, closed_loop ? "closed" : "open");

register_cpufreq:
	osm_drv = drv;
	platform_set_drvdata(pdev, drv);
	ret = cpufreq_register_driver(&osm_cpufreq_driver);
	if (ret) {
		osm_drv = NULL;
		return dev_err_probe(dev, ret, "failed to register cpufreq\n");
	}

	return 0;
}

static void osm_remove(struct platform_device *pdev)
{
	cpufreq_unregister_driver(&osm_cpufreq_driver);
	if (osm_bw.path)
		irq_work_sync(&osm_bw.irq_work);
	osm_drv = NULL;
}

static const struct of_device_id osm_match[] = {
	{ .compatible = "qcom,sdm660-osm-cprh" },
	{ }
};
MODULE_DEVICE_TABLE(of, osm_match);

static struct platform_driver osm_driver = {
	.probe = osm_probe,
	.remove = osm_remove,
	.driver = {
		.name = "qcom-cpufreq-osm-sdm660",
		.of_match_table = osm_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(osm_driver);

MODULE_DESCRIPTION("SDM660 OSM/CPRh CPU frequency driver");
MODULE_LICENSE("GPL");
