// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SDM660 OSM CPUFreq and CPRh Open-Loop Voltage Scaling Driver
 * for mainline Linux 6.12 (Samsung Galaxy A9 2018 / a9y18qlte).
 */

#define pr_fmt(fmt) "qcom-osm-sdm660: " fmt

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/interconnect.h>
#include <linux/io.h>
#include <linux/irq_work.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/workqueue.h>
#include <asm/cputype.h>
#include <asm/smp_plat.h>

#define OSM_TABLE_SIZE				40
#define OSM_CLUSTER_OFFSET			0x2000
#define OSM_REG_SIZE				32

#define OSM_ENABLE_REG				0x1004
#define OSM_CC_ZERO_BEHAV_CTRL			0x100C
#define OSM_SPM_CC_HYSTERESIS			0x101C
#define OSM_SPM_CC_DCVS_DISABLE			0x1020
#define OSM_SPM_CORE_RET_MAPPING		0x1024
#define OSM_LLM_FREQ_VOTE_HYSTERESIS		0x102C
#define OSM_LLM_VOLT_VOTE_HYSTERESIS		0x1030
#define OSM_LLM_INTF_DCVS_DISABLE		0x1034
#define OSM_SEQ_REG1_OFFSET			0x1048
#define OSM_PDN_FSM_CTRL_REG			0x1070
#define OSM_CC_BOOST_TIMER_REG0			0x1074
#define OSM_CC_BOOST_TIMER_REG1			0x1078
#define OSM_CC_BOOST_TIMER_REG2			0x107C
#define OSM_DCVS_BOOST_TIMER_REG0		0x1084
#define OSM_DCVS_BOOST_TIMER_REG1		0x1088
#define OSM_DCVS_BOOST_TIMER_REG2		0x108C
#define OSM_PS_BOOST_TIMER_REG0			0x1094
#define OSM_PS_BOOST_TIMER_REG1			0x1098
#define OSM_PS_BOOST_TIMER_REG2			0x109C
#define OSM_BOOST_PROG_SYNC_DELAY_REG		0x10A0
#define OSM_DROOP_CTRL_REG			0x10A4
#define OSM_DROOP_RELEASE_TIMER_CTRL		0x10A8
#define OSM_DROOP_UNSTALL_TIMER_CTRL_REG	0x10AC
#define OSM_DROOP_WAIT_TO_RELEASE_TIMER0	0x10B0
#define OSM_DCVS_DROOP_TIMER_CTRL		0x10B8
#define OSM_DROOP_PROG_SYNC_DELAY_REG		0x10BC
#define OSM_PLL_SW_OVERRIDE_EN			0x10C0

#define OSM_INDEX_REG				0x1150
#define OSM_FREQ_REG				0x1154
#define OSM_VOLT_REG				0x1158
#define OSM_OVERRIDE_REG			0x115C
#define OSM_SPARE_REG				0x1164

#define OSM_CYCLE_COUNTER_CTRL_REG		0x1F00
#define OSM_CYCLE_COUNTER_STATUS_REG		0x1F04
#define OSM_DCVS_PERF_STATE_DESIRED_REG		0x1F10
#define OSM_DCVSH_LIMIT_REG			0x1B04
#define OSM_WDOG_PSTATE_STATUS_REG		0x1C00

#define LMH_NODE_DCVS				0x44435653
#define LMH_CLUSTER0_NODE_ID			0x6370302D
#define LMH_CLUSTER1_NODE_ID			0x6370312D
#define LMH_SUB_FN_CRNT				0x43524E54
#define LMH_SUB_FN_REL				0x52454C00
#define LMH_SUB_FN_BCL				0x42434C00
#define LMH_SUB_FN_THERMAL			0x54484D4C
#define LMH_ALGO_MODE_ENABLE			0x454E424C
#define LMH_TH_HI_THRESHOLD			0x48494748
#define LMH_TH_LOW_THRESHOLD			0x4C4F5700
#define LMH_TH_ARM_THRESHOLD			0x41524D00
#define SDM660_LMH_TEMP_ARM_MC			65000
#define SDM660_LMH_TEMP_LOW_MC			94500
#define SDM660_LMH_TEMP_HIGH_MC			95000

#define SAW4_AVS_CTL				0x904
#define SAW4_AVS_LIMIT				0x908
#define SAW4_PMIC_STS				0xC18

#define OSM_SEQ_REG(n)				(0x300 + (n) * 4)

#define APCS_OSM_CMD_RCGR			0x12C
#define APCS_OSM_CFG_RCGR			0x130
#define APCS_ITM_PRESENT			0x43C

#define CPR3_REG_CPR_CTL			0x4
#define CPR3_CPR_CTL_LOOP_EN			BIT(0)
#define CPR3_CPR_CTL_IDLE_CLOCKS_SHIFT		1
#define CPR3_CPR_CTL_COUNT_MODE_SHIFT		6
#define CPR3_CPR_CTL_COUNT_REPEAT_SHIFT		9
#define CPR3_REG_CPR_TIMER_AUTO_CONT		0xC
#define CPR3_REG_CPR_STEP_QUOT			0x14
#define CPR3_REG_GCNT(ro)			(0xA0 + 4 * (ro))
#define CPR3_REG_SENSOR_OWNER(s)		(0x200 + 4 * (s))
#define CPR3_REG_THRESH(t)			(0x808 + 0x440 * (t))
#define CPR3_REG_RO_MASK(t)			(0x80C + 0x440 * (t))
#define CPR3_REG_RESULT0(t)			(0x810 + 0x440 * (t))
#define CPR3_REG_TARGET_QUOT(t, ro)		(0x840 + 0x440 * (t) + 4 * (ro))
#define CPR4_REG_MISC				0x700
#define CPR4_MISC_RESET_STEP_QUOT_LOOP_EN	BIT(2)
#define CPR4_MISC_MARGIN_TABLE_ROW_SELECT_MASK	GENMASK(23, 20)
#define CPR4_MISC_MARGIN_TABLE_ROW_SELECT_SHIFT	20
#define CPR4_REG_SAW_ERROR_STEP_LIMIT		0x7A4
#define CPR4_REG_MARGIN_TEMP_CORE_TIMERS	0x7A8
#define CPR4_REG_MARGIN_ADJ_CTL			0x7F8
#define CPR4_MARGIN_ADJ_CTL_CORE_ADJ_EN		BIT(1)
#define CPR4_MARGIN_ADJ_CTL_TEMP_ADJ_EN		BIT(2)
#define CPR4_MARGIN_ADJ_CTL_BOOST_EN		BIT(0)
#define CPR4_MARGIN_ADJ_CTL_HW_CLOSED_LOOP_EN	BIT(4)
#define CPR4_MARGIN_ADJ_CTL_PER_RO_KV_MARGIN_EN	BIT(7)
#define CPR4_MARGIN_ADJ_CTL_KV_MARGIN_ADJ_EN	BIT(8)
#define CPR4_MARGIN_ADJ_CTL_PMIC_STEP_SIZE_MASK	GENMASK(16, 12)
#define CPR4_MARGIN_ADJ_CTL_PMIC_STEP_SIZE_SHIFT 12
#define CPR4_MARGIN_ADJ_CTL_MAX_NUM_CORES_MASK	GENMASK(25, 22)
#define CPR4_MARGIN_ADJ_CTL_MAX_NUM_CORES_SHIFT	22
#define CPR4_MARGIN_ADJ_CTL_KV_STEP_QUOT_MASK	GENMASK(31, 26)
#define CPRH_REG_CORNER(c)			(0x3A00 + 4 * (c))
#define CPRH_CORNER_INIT_VOLT_MASK		GENMASK(7, 0)
#define CPRH_CORNER_FLOOR_VOLT_SHIFT		8
#define CPRH_CORNER_FLOOR_VOLT_MASK		GENMASK(15, 8)
#define CPRH_CORNER_QUOT_DELTA_SHIFT		16
#define CPRH_CORNER_QUOT_DELTA_MASK		GENMASK(24, 16)
#define CPRH_CORNER_RO_SEL_SHIFT		25
#define CPRH_CORNER_RO_SEL_MASK			GENMASK(28, 25)
#define CPRH_CORNER_CPR_CL_DISABLE		BIT(29)

#define CPRH_REG_CTL				0x3AA0
#define CPRH_REG_STATUS				0x3AA4
#define CPRH_CTL_OSM_ENABLED			BIT(0)
#define CPRH_CTL_BASE_VOLT_SHIFT		1
#define CPRH_CTL_MODE_SWITCH_DELAY_SHIFT	17
#define CPRH_CTL_VOLT_MULT_SHIFT		25

#define CPR3_RO_COUNT				16
#define CPRH_DELTA_QUOT_STEP_FACTOR		4
#define CPRH_KBSS_QUOT_OFFSET_SCALE		5
#define SDM660_APM_HYST_UV			20000
#define SDM660_PWR_SENSOR_COUNT			6
#define SDM660_PERF_SENSOR_COUNT		9

#define SDM660_CPR_BASE_UV			400000
#define SDM660_CPR_STEP_UV			4000
#define SDM660_FUSE_STEP_UV			10000
#define SDM660_FUSE_LEN				6
#define SDM660_APM_CROSSOVER_UV			872000

#define MAX_CORNERS				8

struct osm_lut_entry {
	u32 freq_hz;
	u32 freq_data;
	u32 override_data;
	u32 spare_data;
	u32 vc; /* 0-based corner index */
};

struct fuse_seg {
	u32 row;
	u8 start;
	u8 end;
};

struct osm_cluster_data {
	int cluster_id; /* 0 = pwr, 1 = perf */
	void __iomem *osm_base;
	void __iomem *cprh_base;
	void __iomem *saw_base;
	phys_addr_t osm_pbase;
	const struct osm_lut_entry *lut;
	int num_entries;
	u32 apm_threshold_vc;
	u32 apm_threshold_pre_vc;
	u32 apm_crossover_vc;
	u32 open_loop_uv[MAX_CORNERS];
	struct cpufreq_frequency_table *freq_table;
	cpumask_t cpus;
	struct cpufreq_policy *policy;
};

static struct osm_cluster_data osm_clusters[2];
static struct icc_path *osm_ddr_icc;
static struct work_struct osm_ddr_work;
static struct irq_work osm_ddr_irq_work;
static u32 osm_last_ddr_peak_kbps;

static u32 osm_calc_ddr_peak_kbps(void)
{
	u32 max_khz = 0, ddr_khz;
	int i;

	for (i = 0; i < 2; i++) {
		struct osm_cluster_data *c = &osm_clusters[i];
		u32 idx, khz;

		if (!c->osm_base || !c->lut || !c->num_entries)
			continue;
		idx = readl_relaxed(c->osm_base + OSM_DCVS_PERF_STATE_DESIRED_REG);
		if (idx >= c->num_entries)
			idx = 0;
		khz = c->lut[idx].freq_hz / 1000;
		if (khz > max_khz)
			max_khz = khz;
	}

	/* Map max CPU cluster freq to stock SDM660 BIMC LPDDR4X rates (buswidth=4) */
	if (max_khz >= 1958400)
		ddr_khz = 1804800;
	else if (max_khz >= 1747200)
		ddr_khz = 1555200;
	else if (max_khz >= 1401600)
		ddr_khz = 1353600;
	else if (max_khz >= 1113600)
		ddr_khz = 1017600;
	else if (max_khz >= 902400)
		ddr_khz = 768000;
	else
		ddr_khz = 412800;

	return ddr_khz * 4;
}

static void osm_ddr_work_fn(struct work_struct *work)
{
	u32 peak_kbps, avg_kbps;
	int ret;

	if (!osm_ddr_icc)
		return;

	peak_kbps = osm_calc_ddr_peak_kbps();
	avg_kbps = peak_kbps / 3;
	if (peak_kbps == READ_ONCE(osm_last_ddr_peak_kbps))
		return;

	ret = icc_set_bw(osm_ddr_icc, avg_kbps, peak_kbps);
	if (!ret)
		WRITE_ONCE(osm_last_ddr_peak_kbps, peak_kbps);
}

static void osm_ddr_irq_work_fn(struct irq_work *work)
{
	schedule_work(&osm_ddr_work);
}

static const struct osm_lut_entry pwrcl_lut_bin014[] = {
	{  300000000, 0x0004000f, 0x01200020, 0x1, 0 },
	{  633600000, 0x05040021, 0x03200020, 0x1, 1 },
	{  902400000, 0x0404002f, 0x04260026, 0x1, 2 },
	{ 1113600000, 0x0404003a, 0x052e002e, 0x2, 3 },
	{ 1401600000, 0x04040049, 0x073a003a, 0x2, 4 },
	{ 1536000000, 0x04040050, 0x08400040, 0x2, 5 },
	{ 1747200000, 0x0404005b, 0x09480048, 0x2, 6 },
	{ 1843200000, 0x04040060, 0x094c004c, 0x3, 7 },
};

static const struct osm_lut_entry pwrcl_lut_bin3[] = {
	{  300000000, 0x0004000f, 0x01200020, 0x1, 0 },
	{  633600000, 0x05040021, 0x03200020, 0x1, 1 },
	{  902400000, 0x0404002f, 0x04260026, 0x1, 2 },
	{ 1113600000, 0x0404003a, 0x052e002e, 0x2, 3 },
	{ 1401600000, 0x04040049, 0x073a003a, 0x2, 4 },
	{ 1536000000, 0x04040050, 0x08400040, 0x2, 5 },
	{ 1612800000, 0x04040054, 0x09430043, 0x2, 6 },
};

static const struct osm_lut_entry perfcl_lut_bin0[] = {
	{  300000000, 0x0004000f, 0x01200020, 0x1, 0 },
	{ 1113600000, 0x0404003a, 0x052e002e, 0x1, 1 },
	{ 1401600000, 0x04040049, 0x073a003a, 0x2, 2 },
	{ 1747200000, 0x0404005b, 0x09480048, 0x2, 3 },
	{ 1958400000, 0x04040066, 0x0a510051, 0x2, 4 },
	{ 2150400000, 0x04040070, 0x0b590059, 0x2, 5 },
	{ 2457600000, 0x04040080, 0x0c660066, 0x3, 6 },
};

static const struct osm_lut_entry perfcl_lut_bin1[] = {
	{  300000000, 0x0004000f, 0x01200020, 0x1, 0 },
	{ 1113600000, 0x0404003a, 0x052e002e, 0x1, 1 },
	{ 1401600000, 0x04040049, 0x073a003a, 0x2, 2 },
	{ 1747200000, 0x0404005b, 0x09480048, 0x2, 3 },
	{ 1958400000, 0x04040066, 0x0a510051, 0x2, 4 },
	{ 2150400000, 0x04040070, 0x0b590059, 0x2, 0x5 },
	{ 2208000000, 0x04040073, 0x0b5c005c, 0x3, 6 },
};

static const struct osm_lut_entry perfcl_lut_bin3[] = {
	{  300000000, 0x0004000f, 0x01200020, 0x1, 0 },
	{ 1113600000, 0x0404003a, 0x052e002e, 0x1, 1 },
	{ 1401600000, 0x04040049, 0x073a003a, 0x2, 2 },
	{ 1747200000, 0x0404005b, 0x09480048, 0x2, 3 },
	{ 1804800000, 0x0404005e, 0x094b004b, 0x2, 4 },
};

static const struct osm_lut_entry perfcl_lut_bin4[] = {
	{  300000000, 0x0004000f, 0x01200020, 0x1, 0 },
	{ 1113600000, 0x0404003a, 0x052e002e, 0x1, 1 },
	{ 1401600000, 0x04040049, 0x073a003a, 0x2, 2 },
	{ 1747200000, 0x0404005b, 0x09480048, 0x2, 3 },
	{ 1958400000, 0x04040066, 0x0a510051, 0x2, 4 },
};

static const struct fuse_seg pwrcl_init_v_fuse[5] = {
	{ 67, 34, 39 },
	{ 67, 28, 33 },
	{ 71,  3,  8 },
	{ 67, 22, 27 },
	{ 67, 16, 21 },
};

static const struct fuse_seg perfcl_init_v_fuse[5] = {
	{ 69, 17, 22 },
	{ 69, 23, 28 },
	{ 69, 11, 16 },
	{ 69,  5, 10 },
	{ 70, 42, 47 },
};

static const int pwrcl_ref_uv[5]   = { 644000, 724000, 788000, 868000, 1068000 };
static const int perfcl_ref_uv[5]  = { 724000, 788000, 868000, 988000, 1068000 };
static const int pwrcl_adj_uv[5]   = { -4000, 4000, 7000, 19000, -8000 };
static const int perfcl_adj_uv[5]  = { 16000, 27000, 39000, 39000, 20000 };

static const struct fuse_seg pwrcl_ro_sel_fuse[5][3] = {
	{ { 67, 12, 15 }, { } },
	{ { 67,  8, 11 }, { } },
	{ { 65, 56, 59 }, { } },
	{ { 67,  4,  7 }, { } },
	{ { 67,  0,  3 }, { } },
};

static const struct fuse_seg perfcl_ro_sel_fuse[5][3] = {
	{ { 68, 61, 63 }, { 69,  0,  0 }, { } },
	{ { 69,  1,  4 }, { } },
	{ { 68, 57, 60 }, { } },
	{ { 68, 53, 56 }, { } },
	{ { 66, 14, 17 }, { } },
};

static const struct fuse_seg pwrcl_tquot_fuse[5][3] = {
	{ { 68, 12, 23 }, { } },
	{ { 68,  0, 11 }, { } },
	{ { 71,  9, 20 }, { } },
	{ { 67, 52, 63 }, { } },
	{ { 67, 40, 51 }, { } },
};

static const struct fuse_seg perfcl_tquot_fuse[5][3] = {
	{ { 69, 53, 63 }, { 70,  0,  0 }, { } },
	{ { 70,  1, 12 }, { } },
	{ { 69, 41, 52 }, { } },
	{ { 69, 29, 40 }, { } },
	{ { 70, 48, 59 }, { } },
};

static const struct fuse_seg pwrcl_qoff_fuse[5][3] = {
	{ { } },
	{ { 68, 38, 44 }, { } },
	{ { 71, 21, 27 }, { } },
	{ { 68, 31, 37 }, { } },
	{ { 68, 24, 30 }, { } },
};

static const struct fuse_seg perfcl_qoff_fuse[5][3] = {
	{ { } },
	{ { 70, 27, 33 }, { } },
	{ { 70, 20, 26 }, { } },
	{ { 70, 13, 19 }, { } },
	{ { 70, 60, 63 }, { 71,  0,  2 }, { } },
};

static const int pwrcl_ro_scale[CPR3_RO_COUNT] = {
	3600, 3600, 3830, 2430, 2520, 2700, 1790, 1760,
	1970, 1880, 2110, 2010, 2510, 4900, 4370, 4780,
};

static const int perfcl_ro_scale[CPR3_RO_COUNT] = {
	4040, 4230,    0, 2210, 2560, 2450, 2230, 2220,
	2410, 2300, 2560, 2470, 1600, 3120, 2620, 2280,
};

static const int pwrcl_cl_adj_uv[5]  = { -32000, -30000, -29000, -23000, -21000 };
static const int perfcl_cl_adj_uv[5] = { -22000,  -9000,  -7000,  -2000,  11000 };

static const u32 pwrcl_max_range_uv[8] = {
	32000, 32000, 32000, 40000, 44000, 40000, 40000, 40000
};
static const u32 perfcl_max_range_uv[7] = {
	40000, 40000, 40000, 40000, 66000, 66000, 40000
};

static const u32 pwrcl_floor_uv[8] = {
	588000, 588000, 596000, 652000, 712000, 744000, 784000, 844000
};
static const u32 pwrcl_ceil_uv[8] = {
	724000, 724000, 724000, 788000, 868000, 1068000, 1068000, 1068000
};
static const u32 perfcl_floor_uv[7] = {
	588000, 596000, 652000, 712000, 744000, 784000, 844000
};
static const u32 perfcl_ceil_uv[7] = {
	724000, 724000, 788000, 868000, 988000, 988000, 1068000
};

static inline u32 read_fuse_bits(void __iomem *efuse_base,
				 const struct fuse_seg *seg)
{
	u64 row_val = readq_relaxed(efuse_base + seg->row * 8);
	u8 bits = seg->end - seg->start + 1;

	return (u32)((row_val >> seg->start) & ((1ULL << bits) - 1));
}

static u64 read_fuse_param(void __iomem *efuse_base,
			   const struct fuse_seg *segs)
{
	u64 val = 0;
	int bits_total = 0;

	while (segs->row || segs->start || segs->end) {
		u64 row_val = readq_relaxed(efuse_base + segs->row * 8);
		u8 bits = segs->end - segs->start + 1;
		u64 chunk = (row_val >> segs->start) & ((1ULL << bits) - 1);

		val |= chunk << bits_total;
		bits_total += bits;
		segs++;
	}

	return val;
}

static int cpr3_quot_adj(int ro_scale, int volt_adj_uv)
{
	s64 tmp = (s64)ro_scale * (s64)volt_adj_uv;

	return (int)div_s64(tmp, 1000000);
}

static int decode_open_loop_fuse(int ref_uv, u32 fuse)
{
	int sign = (fuse & BIT(SDM660_FUSE_LEN - 1)) ? -1 : 1;
	int steps = fuse & (BIT(SDM660_FUSE_LEN - 1) - 1);

	return ref_uv + sign * steps * SDM660_FUSE_STEP_UV;
}

static u32 interpolate_uv(u64 x1, u64 y1, u64 x2, u64 y2, u64 x)
{
	u64 temp;

	if (x1 >= x2 || y1 > y2 || x1 > x || x > x2)
		return (u32)y2;

	temp = (x2 - x) * (y2 - y1);
	do_div(temp, (u32)(x2 - x1));
	return (u32)(y2 - temp);
}

static u32 volt_to_cprh_steps(u32 uv)
{
	if (uv <= SDM660_CPR_BASE_UV)
		return 0;

	return min_t(u32, 255,
		     DIV_ROUND_UP(uv - SDM660_CPR_BASE_UV, SDM660_CPR_STEP_UV));
}

static void init_cluster_cprh(struct osm_cluster_data *c, void __iomem *efuse,
			      u32 speedbin)
{
	int fuse_uv[5];
	u32 ro_sel[5], tquot[5], qoff[5];
	s64 raw_hi[5], raw_lo[5], q_hi[5], q_lo[5];
	u32 corner_floor_uv[MAX_CORNERS];
	u32 corner_ro[MAX_CORNERS] = { };
	u32 corner_tquot[MAX_CORNERS] = { };
	u32 delta_quot_steps[MAX_CORNERS] = { };
	u32 base_quots[CPR3_RO_COUNT] = { };
	u32 ro_used = 0;
	int fmax[5];
	const struct fuse_seg *segs = c->cluster_id == 0 ?
		pwrcl_init_v_fuse : perfcl_init_v_fuse;
	const struct fuse_seg (*ro_segs)[3] = c->cluster_id == 0 ?
		pwrcl_ro_sel_fuse : perfcl_ro_sel_fuse;
	const struct fuse_seg (*tq_segs)[3] = c->cluster_id == 0 ?
		pwrcl_tquot_fuse : perfcl_tquot_fuse;
	const struct fuse_seg (*qo_segs)[3] = c->cluster_id == 0 ?
		pwrcl_qoff_fuse : perfcl_qoff_fuse;
	const int *ref_uv = c->cluster_id == 0 ? pwrcl_ref_uv : perfcl_ref_uv;
	const int *adj_uv = c->cluster_id == 0 ? pwrcl_adj_uv : perfcl_adj_uv;
	const int *ro_scale = c->cluster_id == 0 ? pwrcl_ro_scale : perfcl_ro_scale;
	const int *cl_adj = c->cluster_id == 0 ? pwrcl_cl_adj_uv : perfcl_cl_adj_uv;
	const u32 *max_range = c->cluster_id == 0 ? pwrcl_max_range_uv : perfcl_max_range_uv;
	const u32 *floor_tbl = c->cluster_id == 0 ?
		pwrcl_floor_uv : perfcl_floor_uv;
	const u32 *ceil_tbl = c->cluster_id == 0 ?
		pwrcl_ceil_uv : perfcl_ceil_uv;
	int i, f, s, ro, n_corners = c->num_entries;
	int sensor_count = c->cluster_id ? SDM660_PERF_SENSOR_COUNT : SDM660_PWR_SENSOR_COUNT;
	bool cl_ok = true;
	u32 reg, cpr_ctl;

	for (i = 0; i < 5; i++) {
		u32 raw = read_fuse_bits(efuse, &segs[i]);

		fuse_uv[i] = decode_open_loop_fuse(ref_uv[i], raw) + adj_uv[i];
		ro_sel[i] = (u32)read_fuse_param(efuse, ro_segs[i]);
		tquot[i] = (u32)read_fuse_param(efuse, tq_segs[i]);
		qoff[i] = (u32)read_fuse_param(efuse, qo_segs[i]);
		if (c->cluster_id == 1 && speedbin == 3 && i == 4) {
			fuse_uv[i] = fuse_uv[3];
			ro_sel[i] = ro_sel[3];
			tquot[i] = tquot[3];
			qoff[i] = qoff[3];
		}
		if (i > 0 && fuse_uv[i] < fuse_uv[i - 1])
			fuse_uv[i] = fuse_uv[i - 1];
	}

	if (c->cluster_id == 0) {
		/* pwrcl: 8 corners (or 7 for bin 3); fmax_map = <2 3 4 5 8> (0-based: 1,2,3,4,max) */
		c->open_loop_uv[0] = fuse_uv[0];
		c->open_loop_uv[1] = fuse_uv[0];
		c->open_loop_uv[2] = fuse_uv[1];
		c->open_loop_uv[3] = fuse_uv[2];
		c->open_loop_uv[4] = fuse_uv[3];
		if (n_corners == 7) {
			c->open_loop_uv[5] = interpolate_uv(
				c->lut[4].freq_hz, fuse_uv[3],
				c->lut[6].freq_hz, fuse_uv[4],
				c->lut[5].freq_hz);
			c->open_loop_uv[6] = fuse_uv[4];
		} else {
			c->open_loop_uv[5] = interpolate_uv(
				c->lut[4].freq_hz, fuse_uv[3],
				c->lut[7].freq_hz, fuse_uv[4],
				c->lut[5].freq_hz);
			c->open_loop_uv[6] = interpolate_uv(
				c->lut[4].freq_hz, fuse_uv[3],
				c->lut[7].freq_hz, fuse_uv[4],
				c->lut[6].freq_hz);
			c->open_loop_uv[7] = fuse_uv[4];
		}
		fmax[0] = 1;
		fmax[1] = 2;
		fmax[2] = 3;
		fmax[3] = 4;
		fmax[4] = n_corners - 1;
	} else {
		/* perfcl: fmax_map = <2 3 4 6 7> (0-based: 1,2,3,5,6) */
		c->open_loop_uv[0] = fuse_uv[0];
		c->open_loop_uv[1] = fuse_uv[0];
		c->open_loop_uv[2] = fuse_uv[1];
		c->open_loop_uv[3] = fuse_uv[2];
		if (n_corners >= 7) {
			c->open_loop_uv[4] = interpolate_uv(
				c->lut[3].freq_hz, fuse_uv[2],
				c->lut[5].freq_hz, fuse_uv[3],
				c->lut[4].freq_hz);
			c->open_loop_uv[5] = fuse_uv[3];
			c->open_loop_uv[6] = fuse_uv[4];
			fmax[0] = 1;
			fmax[1] = 2;
			fmax[2] = 3;
			fmax[3] = 5;
			fmax[4] = 6;
		} else {
			c->open_loop_uv[4] = fuse_uv[3];
			fmax[0] = 1;
			fmax[1] = 2;
			fmax[2] = 3;
			fmax[3] = 4;
			fmax[4] = 4;
		}
	}

	/* Compute quantized open-loop and closed-loop floor voltages per corner */
	c->apm_threshold_vc = 0;
	c->apm_threshold_pre_vc = 0;
	for (i = 0; i < n_corners; i++) {
		u32 fl = floor_tbl[i];
		u32 ce = ceil_tbl[i];
		u32 ol = clamp(c->open_loop_uv[i], fl, ce);
		u32 ol_step = volt_to_cprh_steps(ol);

		ol = SDM660_CPR_BASE_UV + ol_step * SDM660_CPR_STEP_UV;
		c->open_loop_uv[i] = ol;

		if (ol > max_range[i] && ol - max_range[i] > fl)
			fl = ol - max_range[i];
		if (ol >= SDM660_APM_CROSSOVER_UV && fl < SDM660_APM_CROSSOVER_UV)
			fl = max_t(u32, fl, SDM660_APM_CROSSOVER_UV - SDM660_APM_HYST_UV);
		if (fl > ol)
			fl = ol;
		corner_floor_uv[i] = fl;

		if (!c->apm_threshold_vc && ol >= SDM660_APM_CROSSOVER_UV) {
			c->apm_threshold_vc = i;
			c->apm_threshold_pre_vc = i > 0 ? i - 1 : 0;
		}
	}

	/* Validate RO selects and compute per-corner target quotients */
	for (f = 0; f < 5; f++) {
		if (ro_sel[f] >= CPR3_RO_COUNT) {
			cl_ok = false;
			break;
		}
	}

	if (cl_ok) {
		raw_hi[0] = raw_lo[0] = tquot[0];
		q_hi[0] = q_lo[0] = (s64)tquot[0] + cpr3_quot_adj(ro_scale[ro_sel[0]], cl_adj[0]);
		if (q_hi[0] < 0)
			q_hi[0] = q_lo[0] = 0;

		for (f = 1; f < 5; f++) {
			raw_hi[f] = tquot[f];
			if (ro_sel[f] == ro_sel[f - 1])
				raw_lo[f] = raw_hi[f - 1];
			else
				raw_lo[f] = max_t(s64, 0, raw_hi[f] -
						  (s64)qoff[f] * CPRH_KBSS_QUOT_OFFSET_SCALE);
			if (raw_hi[f] < raw_lo[f])
				raw_hi[f] = raw_lo[f];

			q_hi[f] = raw_hi[f] + cpr3_quot_adj(ro_scale[ro_sel[f]], cl_adj[f]);
			if (ro_sel[f] == ro_sel[f - 1])
				q_lo[f] = q_hi[f - 1];
			else
				q_lo[f] = raw_lo[f] + cpr3_quot_adj(ro_scale[ro_sel[f]], cl_adj[f - 1]);
			if (q_hi[f] < q_lo[f])
				q_hi[f] = q_lo[f];
			if (q_lo[f] < 0)
				q_lo[f] = 0;
			if (q_hi[f] < 0)
				q_hi[f] = 0;
		}

		for (i = 0; i <= fmax[0] && i < n_corners; i++) {
			corner_ro[i] = ro_sel[0];
			corner_tquot[i] = (u32)q_hi[0];
		}
		for (f = 1; f < 5; f++) {
			u64 freq_low = c->lut[fmax[f - 1]].freq_hz;
			u64 freq_high = c->lut[fmax[f]].freq_hz;

			for (i = fmax[f - 1] + 1; i <= fmax[f] && i < n_corners; i++) {
				corner_ro[i] = ro_sel[f];
				if (q_lo[f] <= q_hi[f] && freq_low < freq_high)
					corner_tquot[i] = interpolate_uv(freq_low, (u64)q_lo[f],
									 freq_high, (u64)q_hi[f],
									 c->lut[i].freq_hz);
				else
					corner_tquot[i] = (u32)q_hi[f];
			}
		}

		for (ro = 0; ro < CPR3_RO_COUNT; ro++) {
			u32 min_q = UINT_MAX;

			for (i = 0; i < n_corners; i++) {
				if (corner_ro[i] == ro && corner_tquot[i])
					min_q = min(min_q, corner_tquot[i]);
			}
			if (min_q != UINT_MAX) {
				base_quots[ro] = min_q;
				ro_used |= BIT(ro);
			}
		}

		if (!ro_used)
			cl_ok = false;

		for (i = 0; i < n_corners && cl_ok; i++) {
			ro = corner_ro[i];
			if (ro >= CPR3_RO_COUNT || !corner_tquot[i] ||
			    corner_tquot[i] < base_quots[ro]) {
				cl_ok = false;
				break;
			}
			delta_quot_steps[i] = DIV_ROUND_UP(corner_tquot[i] - base_quots[ro],
							   CPRH_DELTA_QUOT_STEP_FACTOR);
			if (delta_quot_steps[i] > 511) {
				cl_ok = false;
				break;
			}
		}
	}

	if (!cl_ok) {
		pr_warn("cluster%d CPRh closed-loop validation failed; falling back to open-loop\n",
			c->cluster_id);
	} else {
		/* Program CPR3 controller registers before enabling LOOP_EN */
		for (ro = 0; ro < CPR3_RO_COUNT; ro++) {
			if (ro_used & BIT(ro))
				writel_relaxed(19, c->cprh_base + CPR3_REG_GCNT(ro));
		}
		writel_relaxed(96000, c->cprh_base + CPR3_REG_CPR_TIMER_AUTO_CONT);
		writel_relaxed((15 << CPR3_CPR_CTL_IDLE_CLOCKS_SHIFT) |
			       (0 << CPR3_CPR_CTL_COUNT_MODE_SHIFT) |
			       (14 << CPR3_CPR_CTL_COUNT_REPEAT_SHIFT),
			       c->cprh_base + CPR3_REG_CPR_CTL);
		writel_relaxed(12 | (14 << 6), c->cprh_base + CPR3_REG_CPR_STEP_QUOT);
		for (s = 0; s < sensor_count; s++)
			writel_relaxed(0, c->cprh_base + CPR3_REG_SENSOR_OWNER(s));
		writel_relaxed(2 | (0 << 4) | (2 << 8) | (2 << 13),
			       c->cprh_base + CPR3_REG_THRESH(0));
		writel_relaxed(0xFFFF & ~ro_used, c->cprh_base + CPR3_REG_RO_MASK(0));
		for (ro = 0; ro < CPR3_RO_COUNT; ro++)
			writel_relaxed(base_quots[ro],
				       c->cprh_base + CPR3_REG_TARGET_QUOT(0, ro));
	}

	for (i = 0; i < n_corners; i++) {
		u32 ol_step = volt_to_cprh_steps(c->open_loop_uv[i]);
		u32 fl_step = volt_to_cprh_steps(cl_ok ? corner_floor_uv[i] : floor_tbl[i]);

		if (cl_ok) {
			reg = (ol_step & CPRH_CORNER_INIT_VOLT_MASK) |
			      ((fl_step << CPRH_CORNER_FLOOR_VOLT_SHIFT) & CPRH_CORNER_FLOOR_VOLT_MASK) |
			      ((delta_quot_steps[i] << CPRH_CORNER_QUOT_DELTA_SHIFT) & CPRH_CORNER_QUOT_DELTA_MASK) |
			      ((corner_ro[i] << CPRH_CORNER_RO_SEL_SHIFT) & CPRH_CORNER_RO_SEL_MASK);
			pr_info("cluster%d CPRh c%d %uMHz ol=%u fl=%u uV ro=%u tquot=%u dstep=%u\n",
				c->cluster_id, i, c->lut[i].freq_hz / 1000000,
				c->open_loop_uv[i], corner_floor_uv[i],
				corner_ro[i], corner_tquot[i], delta_quot_steps[i]);
		} else {
			reg = (ol_step & CPRH_CORNER_INIT_VOLT_MASK) |
			      ((fl_step << CPRH_CORNER_FLOOR_VOLT_SHIFT) & CPRH_CORNER_FLOOR_VOLT_MASK) |
			      CPRH_CORNER_CPR_CL_DISABLE;
		}
		writel_relaxed(reg, c->cprh_base + CPRH_REG_CORNER(i));
	}

	/* Appended APM crossover virtual corner at corner_count (always open-loop) */
	c->apm_crossover_vc = n_corners;
	{
		u32 apm_step = volt_to_cprh_steps(SDM660_APM_CROSSOVER_UV);

		reg = (apm_step & CPRH_CORNER_INIT_VOLT_MASK) |
		      ((apm_step << CPRH_CORNER_FLOOR_VOLT_SHIFT) & CPRH_CORNER_FLOOR_VOLT_MASK) |
		      CPRH_CORNER_CPR_CL_DISABLE;
		writel_relaxed(reg, c->cprh_base + CPRH_REG_CORNER(c->apm_crossover_vc));
	}

	/* Reset step quot loop, configure PMIC step size & settling timers */
	reg = readl_relaxed(c->cprh_base + CPR4_REG_MISC);
	reg &= ~CPR4_MISC_MARGIN_TABLE_ROW_SELECT_MASK;
	reg |= CPR4_MISC_RESET_STEP_QUOT_LOOP_EN;
	if (cl_ok)
		reg |= (4 << CPR4_MISC_MARGIN_TABLE_ROW_SELECT_SHIFT);
	writel_relaxed(reg, c->cprh_base + CPR4_REG_MISC);

	reg = readl_relaxed(c->cprh_base + CPR4_REG_MARGIN_ADJ_CTL);
	reg &= ~(CPR4_MARGIN_ADJ_CTL_PMIC_STEP_SIZE_MASK |
		 CPR4_MARGIN_ADJ_CTL_KV_STEP_QUOT_MASK |
		 CPR4_MARGIN_ADJ_CTL_MAX_NUM_CORES_MASK |
		 CPR4_MARGIN_ADJ_CTL_PER_RO_KV_MARGIN_EN |
		 CPR4_MARGIN_ADJ_CTL_KV_MARGIN_ADJ_EN |
		 CPR4_MARGIN_ADJ_CTL_HW_CLOSED_LOOP_EN |
		 CPR4_MARGIN_ADJ_CTL_CORE_ADJ_EN |
		 CPR4_MARGIN_ADJ_CTL_TEMP_ADJ_EN |
		 CPR4_MARGIN_ADJ_CTL_BOOST_EN);
	reg |= (SDM660_CPR_STEP_UV / 1000) << CPR4_MARGIN_ADJ_CTL_PMIC_STEP_SIZE_SHIFT;
	if (cl_ok) {
		reg |= (4 << CPR4_MARGIN_ADJ_CTL_MAX_NUM_CORES_SHIFT) |
		       CPR4_MARGIN_ADJ_CTL_HW_CLOSED_LOOP_EN |
		       CPR4_MARGIN_ADJ_CTL_PER_RO_KV_MARGIN_EN |
		       CPR4_MARGIN_ADJ_CTL_KV_MARGIN_ADJ_EN;
	}
	writel_relaxed(reg, c->cprh_base + CPR4_REG_MARGIN_ADJ_CTL);

	reg = readl_relaxed(c->cprh_base + CPR4_REG_SAW_ERROR_STEP_LIMIT);
	reg &= ~GENMASK(9, 0);
	reg |= (1 << 0) | (1 << 5);
	writel_relaxed(reg, c->cprh_base + CPR4_REG_SAW_ERROR_STEP_LIMIT);

	reg = readl_relaxed(c->cprh_base + CPR4_REG_MARGIN_TEMP_CORE_TIMERS);
	reg &= ~GENMASK(28, 18);
	reg |= 33 << 18; /* (19.2 MHz * 1760 ns) / 1e9 */
	writel_relaxed(reg, c->cprh_base + CPR4_REG_MARGIN_TEMP_CORE_TIMERS);

	/* Configure CPRh controller base voltage (400mV), step (4mV), switch delay, and OSM iface */
	reg = readl_relaxed(c->cprh_base + CPRH_REG_CTL);
	reg &= ~(GENMASK(10, 1) | GENMASK(24, 17) | GENMASK(28, 25));
	reg |= (100 << CPRH_CTL_BASE_VOLT_SHIFT) |
	       (5 << CPRH_CTL_MODE_SWITCH_DELAY_SHIFT) |
	       (4 << CPRH_CTL_VOLT_MULT_SHIFT) |
	       CPRH_CTL_OSM_ENABLED;
	writel_relaxed(reg, c->cprh_base + CPRH_REG_CTL);

	/* Enable SAW4 AVS hardware before CPRh+OSM start requesting corner voltages */
	if (c->saw_base) {
		writel_relaxed(0x4580458, c->saw_base + SAW4_AVS_LIMIT);
		writel_relaxed(0x1010031, c->saw_base + SAW4_AVS_CTL);
		mb();
	}

	cpr_ctl = readl_relaxed(c->cprh_base + CPR3_REG_CPR_CTL);
	cpr_ctl |= CPR3_CPR_CTL_LOOP_EN;
	writel_relaxed(cpr_ctl, c->cprh_base + CPR3_REG_CPR_CTL);
	mb();

	pr_info("cluster%d CPRh initialized (%d corners, %s [%u..%u] uV, ro_mask=0x%x, apm_thr=%u)\n",
		c->cluster_id, n_corners,
		cl_ok ? "HW closed-loop" : "open-loop",
		c->open_loop_uv[0], c->open_loop_uv[n_corners - 1],
		ro_used, c->apm_threshold_vc);
}

static inline u32 osm_ns_to_ticks(u32 ns)
{
	/* At 200 MHz OSM clock: 1 tick = 5 ns */
	return min_t(u32, 0xffff, DIV_ROUND_UP(ns, 5));
}

static void osm_scm_write_checked(struct osm_cluster_data *c, u32 reg_off,
				  u32 val, const char *tag)
{
	int ret = qcom_scm_io_writel(c->osm_pbase + reg_off, val);

	if (ret)
		pr_warn("cluster%d scm_io_write %s (0x%x=0x%x) failed: %d\n",
			c->cluster_id, tag, reg_off, val, ret);
}

static void program_cluster_mem_acc(struct osm_cluster_data *c)
{
	u32 curr_level = c->lut[0].spare_data;
	u32 mem_acc_level_map[3] = { 0, 0, 0 };
	u32 threshold_vc[4];
	int i, j = 0;

	if (!qcom_scm_is_available())
		return;

	for (i = 0; i < c->num_entries && j < 3; i++) {
		if (c->lut[i].spare_data != curr_level) {
			mem_acc_level_map[j++] =
				c->lut[i].vc > 0 ? c->lut[i].vc - 1 : 0;
			curr_level = c->lut[i].spare_data;
		}
	}

	threshold_vc[0] = mem_acc_level_map[0];
	threshold_vc[1] = mem_acc_level_map[0] + 1;
	threshold_vc[2] = mem_acc_level_map[1];
	threshold_vc[3] = mem_acc_level_map[1] + 1;

	osm_scm_write_checked(c, OSM_SEQ_REG(55), threshold_vc[0], "mem_acc_t0");
	osm_scm_write_checked(c, OSM_SEQ_REG(56), threshold_vc[1], "mem_acc_t1");
	osm_scm_write_checked(c, OSM_SEQ_REG(57), threshold_vc[2], "mem_acc_t2");
	osm_scm_write_checked(c, OSM_SEQ_REG(58), threshold_vc[3], "mem_acc_t3");

	for (i = 0; i < c->num_entries; i++) {
		if (threshold_vc[3] == c->lut[i].vc) {
			osm_scm_write_checked(c, OSM_SEQ_REG(32),
					      c->lut[i].freq_data & GENMASK(7, 0),
					      "mem_acc_lval");
			break;
		}
	}
}

static void init_cluster_osm(struct osm_cluster_data *c)
{
	void __iomem *base = c->osm_base;
	int i, last = c->num_entries - 1;
	u32 off, enabled;
	u32 pll_wait, safe_wait, dext_wait, unstall, rel_wait;
	u32 cyc0, cyc1, cpr_sts;
	u32 saw_avs = 0, saw_lim = 0, saw_pmic = 0;

	enabled = readl_relaxed(base + OSM_ENABLE_REG);
	if (enabled & BIT(0)) {
		pr_info("cluster%d OSM already enabled by bootloader/TZ\n",
			c->cluster_id);
		return;
	}

	/* Enable cycle counter using XO edge with 200MHz/19.2MHz = 10 ratio */
	writel_relaxed(BIT(8) | ((10 - 1) << 1) | BIT(0),
		       base + OSM_CYCLE_COUNTER_CTRL_REG);

	/* Populate 40-row OSM hardware LUT */
	for (i = 0; i < OSM_TABLE_SIZE; i++) {
		int idx = min(i, last);
		u32 vc = c->lut[idx].vc;
		u32 mv = c->open_loop_uv[vc] / 1000;

		off = i * OSM_REG_SIZE;
		writel_relaxed(i, base + OSM_INDEX_REG + off);
		writel_relaxed(c->lut[idx].freq_data, base + OSM_FREQ_REG + off);
		writel_relaxed(((vc & 0x3f) << 16) | (mv & 0xfff),
			       base + OSM_VOLT_REG + off);
		writel_relaxed(c->lut[idx].override_data, base + OSM_OVERRIDE_REG + off);
		writel_relaxed(c->lut[idx].spare_data, base + OSM_SPARE_REG + off);
	}

	/* Policies matching Qualcomm sdm660.dtsi */
	writel_relaxed((osm_ns_to_ticks(1000) << 16) | osm_ns_to_ticks(1000),
		       base + OSM_SPM_CC_HYSTERESIS);
	writel_relaxed(0, base + OSM_CC_ZERO_BEHAV_CTRL);
	writel_relaxed(0, base + OSM_SPM_CORE_RET_MAPPING);
	writel_relaxed(0, base + OSM_SPM_CC_DCVS_DISABLE);

	writel_relaxed((osm_ns_to_ticks(327675) << 16) | osm_ns_to_ticks(327675),
		       base + OSM_LLM_FREQ_VOTE_HYSTERESIS);
	writel_relaxed(0, base + OSM_LLM_INTF_DCVS_DISABLE);
	writel_relaxed((osm_ns_to_ticks(327675) << 16) | osm_ns_to_ticks(327675),
		       base + OSM_LLM_VOLT_VOTE_HYSTERESIS);

	/* Droop and Boost FSM timers matching clk-cpu-osm.c (200 MHz OSM clk) */
	pll_wait = osm_ns_to_ticks(10000);
	safe_wait = osm_ns_to_ticks(5000);
	dext_wait = osm_ns_to_ticks(1000);
	unstall = osm_ns_to_ticks(500);
	rel_wait = osm_ns_to_ticks(250);

	writel_relaxed((safe_wait << 16) | pll_wait, base + OSM_CC_BOOST_TIMER_REG0);
	writel_relaxed((pll_wait << 16) | pll_wait, base + OSM_CC_BOOST_TIMER_REG1);
	writel_relaxed(dext_wait, base + OSM_CC_BOOST_TIMER_REG2);

	writel_relaxed((safe_wait << 16) | pll_wait, base + OSM_DCVS_BOOST_TIMER_REG0);
	writel_relaxed((pll_wait << 16) | pll_wait, base + OSM_DCVS_BOOST_TIMER_REG1);
	writel_relaxed(dext_wait, base + OSM_DCVS_BOOST_TIMER_REG2);

	writel_relaxed((safe_wait << 16) | pll_wait, base + OSM_PS_BOOST_TIMER_REG0);
	writel_relaxed((pll_wait << 16) | pll_wait, base + OSM_PS_BOOST_TIMER_REG1);
	writel_relaxed(dext_wait, base + OSM_PS_BOOST_TIMER_REG2);

	writel_relaxed(0x5, base + OSM_BOOST_PROG_SYNC_DELAY_REG);

	writel_relaxed(1, base + OSM_DROOP_PROG_SYNC_DELAY_REG);
	writel_relaxed(osm_ns_to_ticks(5), base + OSM_DROOP_RELEASE_TIMER_CTRL);
	writel_relaxed(unstall, base + OSM_DCVS_DROOP_TIMER_CTRL);
	writel_relaxed((unstall << 16) | unstall, base + OSM_DROOP_UNSTALL_TIMER_CTRL_REG);
	writel_relaxed((rel_wait << 16) | rel_wait, base + OSM_DROOP_WAIT_TO_RELEASE_TIMER0);
	writel_relaxed(BIT(31) | (0x2 << 16) | 0x8, base + OSM_DROOP_CTRL_REG);
	writel_relaxed(BIT(0), base + OSM_PLL_SW_OVERRIDE_EN);

	/* CC boost, PS boost, DCVS boost, PC/RET, WFx & DCVS droop FSM enable */
	writel_relaxed(BIT(0) | BIT(1) | BIT(2) | BIT(3) | BIT(4) | BIT(5),
		       base + OSM_PDN_FSM_CTRL_REG);

	program_cluster_mem_acc(c);

	/* Program APM threshold & crossover virtual corners */
	if (c->apm_threshold_vc) {
		writel_relaxed(c->apm_threshold_vc, base + OSM_SEQ_REG1_OFFSET);
		if (qcom_scm_is_available()) {
			osm_scm_write_checked(c, OSM_SEQ_REG(72),
					      c->apm_crossover_vc, "apm_xover");
			osm_scm_write_checked(c, OSM_SEQ_REG(15),
					      c->apm_threshold_vc, "apm_thr");
			osm_scm_write_checked(c, OSM_SEQ_REG(31),
					      c->apm_threshold_pre_vc, "apm_pre");
			osm_scm_write_checked(c, OSM_SEQ_REG(76),
					      0x39 | (c->apm_threshold_vc << 6),
					      "apm_cfg");
		}
	}

	/* Ensure index 0 (safe 300 MHz aux clock) before enabling OSM */
	writel_relaxed(0, base + OSM_DCVS_PERF_STATE_DESIRED_REG);
	mb();
	udelay(5);
	writel_relaxed(1, base + OSM_ENABLE_REG);
	mb();
	udelay(5);

	cyc0 = readl_relaxed(base + OSM_CYCLE_COUNTER_STATUS_REG);
	udelay(200);
	cyc1 = readl_relaxed(base + OSM_CYCLE_COUNTER_STATUS_REG);
	cpr_sts = readl_relaxed(c->cprh_base + CPRH_REG_STATUS);
	if (c->saw_base) {
		saw_avs = readl_relaxed(c->saw_base + SAW4_AVS_CTL);
		saw_lim = readl_relaxed(c->saw_base + SAW4_AVS_LIMIT);
		saw_pmic = readl_relaxed(c->saw_base + SAW4_PMIC_STS);
	}

	pr_info("cluster%d OSM enabled (%u - %u MHz) idx=0 dcyc=%u cpr_sts=0x%x saw(avs=0x%x lim=0x%x pmic=0x%x)\n",
		c->cluster_id, c->lut[0].freq_hz / 1000000,
		c->lut[last].freq_hz / 1000000,
		cyc1 - cyc0, cpr_sts, saw_avs, saw_lim, saw_pmic);
}

static void init_cluster_lmh(struct osm_cluster_data *c)
{
	u32 node_id, lim_raw;
	int r_crnt, r_rel, r_bcl, r_thml, r_prof, r_arm, r_hi, r_lo;

	if (!qcom_scm_is_available() || !qcom_scm_lmh_dcvsh_available()) {
		pr_warn("cluster%d LMh-DCVS SCM interface unavailable\n",
			c->cluster_id);
		return;
	}

	node_id = c->cluster_id ? LMH_CLUSTER1_NODE_ID : LMH_CLUSTER0_NODE_ID;

	r_crnt = qcom_scm_lmh_dcvsh(LMH_SUB_FN_CRNT, LMH_ALGO_MODE_ENABLE, 1,
				    LMH_NODE_DCVS, node_id, 0);
	r_rel = qcom_scm_lmh_dcvsh(LMH_SUB_FN_REL, LMH_ALGO_MODE_ENABLE, 1,
				   LMH_NODE_DCVS, node_id, 0);
	r_bcl = qcom_scm_lmh_dcvsh(LMH_SUB_FN_BCL, LMH_ALGO_MODE_ENABLE, 1,
				   LMH_NODE_DCVS, node_id, 0);
	r_thml = qcom_scm_lmh_dcvsh(LMH_SUB_FN_THERMAL, LMH_ALGO_MODE_ENABLE, 1,
				    LMH_NODE_DCVS, node_id, 0);
	r_prof = qcom_scm_lmh_profile_change(0x1);
	r_arm = qcom_scm_lmh_dcvsh(LMH_SUB_FN_THERMAL, LMH_TH_ARM_THRESHOLD,
				   SDM660_LMH_TEMP_ARM_MC,
				   LMH_NODE_DCVS, node_id, 0);
	r_hi = qcom_scm_lmh_dcvsh(LMH_SUB_FN_THERMAL, LMH_TH_HI_THRESHOLD,
				  SDM660_LMH_TEMP_HIGH_MC,
				  LMH_NODE_DCVS, node_id, 0);
	r_lo = qcom_scm_lmh_dcvsh(LMH_SUB_FN_THERMAL, LMH_TH_LOW_THRESHOLD,
				  SDM660_LMH_TEMP_LOW_MC,
				  LMH_NODE_DCVS, node_id, 0);

	lim_raw = readl_relaxed(c->osm_base + OSM_DCVSH_LIMIT_REG);
	pr_info("cluster%d LMh-DCVS init (crnt=%d rel=%d bcl=%d thml=%d prof=%d arm=%d hi=%d lo=%d, lim_reg=0x%x -> %u kHz)\n",
		c->cluster_id, r_crnt, r_rel, r_bcl, r_thml, r_prof,
		r_arm, r_hi, r_lo, lim_raw, (lim_raw & 0x3ff) * 19200);
}

static ssize_t osm_status_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	int i, len = 0;

	for (i = 0; i < 2; i++) {
		struct osm_cluster_data *c = &osm_clusters[i];
		u32 idx, req_khz, lim_raw, lim_khz, pstate, llm_dis;
		u32 cpr_sts, res0 = 0, saw_pmic = 0;

		if (!c->osm_base || !c->lut)
			continue;
		idx = readl_relaxed(c->osm_base + OSM_DCVS_PERF_STATE_DESIRED_REG);
		req_khz = (idx < c->num_entries) ? (c->lut[idx].freq_hz / 1000) : 0;
		lim_raw = readl_relaxed(c->osm_base + OSM_DCVSH_LIMIT_REG);
		lim_khz = (lim_raw & 0x3ff) * 19200;
		pstate = readl_relaxed(c->osm_base + OSM_WDOG_PSTATE_STATUS_REG);
		llm_dis = readl_relaxed(c->osm_base + OSM_LLM_INTF_DCVS_DISABLE);
		if (c->cprh_base) {
			cpr_sts = readl_relaxed(c->cprh_base + CPRH_REG_STATUS);
			res0 = readl_relaxed(c->cprh_base + CPR3_REG_RESULT0(0));
		} else {
			cpr_sts = 0;
		}
		if (c->saw_base)
			saw_pmic = readl_relaxed(c->saw_base + SAW4_PMIC_STS);

		len += sysfs_emit_at(buf, len,
			"cl%d: idx=%u req=%u lim_reg=0x%08x lim=%u pstate=0x%08x llm_dis=0x%x cpr=0x%x res0=0x%x saw=0x%x saw_mv=%u\n",
			i, idx, req_khz, lim_raw, lim_khz, pstate, llm_dis,
			cpr_sts, res0, saw_pmic, saw_pmic & 0x3ff);
	}
	return len;
}
static DEVICE_ATTR_RO(osm_status);

static int sdm660_osm_cpufreq_target_index(struct cpufreq_policy *policy,
					   unsigned int index)
{
	struct osm_cluster_data *c = policy->driver_data;

	if (!c || index >= c->num_entries)
		return -EINVAL;

	writel_relaxed(index, c->osm_base + OSM_DCVS_PERF_STATE_DESIRED_REG);
	/* Ensure frequency request reaches OSM before returning */
	wmb();
	if (osm_ddr_icc &&
	    osm_calc_ddr_peak_kbps() != READ_ONCE(osm_last_ddr_peak_kbps))
		schedule_work(&osm_ddr_work);
	return 0;
}

static unsigned int sdm660_osm_cpufreq_fast_switch(struct cpufreq_policy *policy,
						   unsigned int target_freq)
{
	struct osm_cluster_data *c = policy->driver_data;
	int idx;

	if (!c || !c->num_entries)
		return 0;

	idx = cpufreq_table_find_index_l(policy, target_freq, false);
	if (idx < 0 || idx >= c->num_entries)
		return 0;

	writel_relaxed(idx, c->osm_base + OSM_DCVS_PERF_STATE_DESIRED_REG);
	wmb();
	if (osm_ddr_icc &&
	    osm_calc_ddr_peak_kbps() != READ_ONCE(osm_last_ddr_peak_kbps))
		irq_work_queue(&osm_ddr_irq_work);

	return c->lut[idx].freq_hz / 1000;
}

static unsigned int sdm660_osm_cpufreq_get(unsigned int cpu)
{
	struct cpufreq_policy *policy = cpufreq_cpu_get_raw(cpu);
	struct osm_cluster_data *c;
	u32 idx, req_khz, lim_khz;

	if (!policy)
		return 0;

	c = policy->driver_data;
	idx = readl_relaxed(c->osm_base + OSM_DCVS_PERF_STATE_DESIRED_REG);
	if (idx >= c->num_entries)
		req_khz = c->lut[0].freq_hz / 1000;
	else
		req_khz = c->lut[idx].freq_hz / 1000;

	lim_khz = (readl_relaxed(c->osm_base + OSM_DCVSH_LIMIT_REG) & 0x3ff) * 19200;
	if (lim_khz >= 300000 && lim_khz < req_khz)
		return lim_khz;

	return req_khz;
}

static int sdm660_osm_cpufreq_init(struct cpufreq_policy *policy)
{
	u64 mpidr = cpu_logical_map(policy->cpu);
	int cluster_id = MPIDR_AFFINITY_LEVEL(mpidr, 1) ? 1 : 0;
	struct osm_cluster_data *c = &osm_clusters[cluster_id];
	struct device *cpu_dev = get_cpu_device(policy->cpu);
	int i, ret;

	if (!c->osm_base || !c->freq_table)
		return -ENODEV;

	cpumask_copy(policy->cpus, &c->cpus);
	policy->driver_data = c;
	policy->freq_table = c->freq_table;
	policy->cpuinfo.transition_latency = 50000;
	policy->dvfs_possible_from_any_cpu = true;
	policy->fast_switch_possible = true;
	c->policy = policy;

	if (cpu_dev) {
		for (i = 0; i < c->num_entries; i++)
			dev_pm_opp_add(cpu_dev, c->lut[i].freq_hz,
				       c->open_loop_uv[i]);
		ret = dev_pm_opp_set_sharing_cpus(cpu_dev, policy->cpus);
		if (ret)
			dev_warn(cpu_dev, "failed to share OPPs: %d\n", ret);
	}

	return 0;
}

static void sdm660_osm_cpufreq_exit(struct cpufreq_policy *policy)
{
	struct device *cpu_dev = get_cpu_device(policy->cpu);

	if (cpu_dev)
		dev_pm_opp_remove_all_dynamic(cpu_dev);
}

static struct cpufreq_driver sdm660_osm_cpufreq_driver = {
	.name		= "qcom-osm-sdm660",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= sdm660_osm_cpufreq_target_index,
	.fast_switch	= sdm660_osm_cpufreq_fast_switch,
	.get		= sdm660_osm_cpufreq_get,
	.init		= sdm660_osm_cpufreq_init,
	.exit		= sdm660_osm_cpufreq_exit,
	.attr		= cpufreq_generic_attr,
};

static int enable_osm_clock(struct platform_device *pdev,
			    void __iomem *apcs_common)
{
	struct clk *aux_clk, *rbcpr_clk;
	u32 cfg, cmd;
	int i, ret;

	aux_clk = devm_clk_get_optional(&pdev->dev, "aux");
	if (IS_ERR(aux_clk))
		return PTR_ERR(aux_clk);
	if (aux_clk) {
		clk_set_rate(aux_clk, 300000000);
		ret = clk_prepare_enable(aux_clk);
		if (ret)
			return ret;
	}

	rbcpr_clk = devm_clk_get_optional(&pdev->dev, "rbcpr");
	if (IS_ERR(rbcpr_clk))
		return PTR_ERR(rbcpr_clk);
	if (rbcpr_clk) {
		clk_set_rate(rbcpr_clk, 19200000);
		ret = clk_prepare_enable(rbcpr_clk);
		if (ret)
			return ret;
	}

	/* Ensure APCS osm_clk_src runs at 200 MHz from hmss_gpll0_clk_src */
	cfg = readl_relaxed(apcs_common + APCS_OSM_CFG_RCGR);
	if (!(cfg & GENMASK(10, 8))) {
		writel_relaxed(0x102, apcs_common + APCS_OSM_CFG_RCGR);
		writel_relaxed(0x1, apcs_common + APCS_OSM_CMD_RCGR);
		for (i = 0; i < 100; i++) {
			cmd = readl_relaxed(apcs_common + APCS_OSM_CMD_RCGR);
			if (!(cmd & BIT(0)))
				break;
			udelay(1);
		}
	}
	dev_info(&pdev->dev, "APCS OSM CFG_RCGR: 0x%x -> 0x%x\n",
		 cfg, readl_relaxed(apcs_common + APCS_OSM_CFG_RCGR));

	return 0;
}

static void __iomem *osm_ioremap_byname(struct platform_device *pdev,
					const char *name,
					phys_addr_t *pbase)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return NULL;
	if (pbase)
		*pbase = res->start;
	return devm_ioremap(&pdev->dev, res->start, resource_size(res));
}

static int sdm660_osm_cpufreq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	phys_addr_t osm_phys = 0;
	void __iomem *osm_base, *apcs_common, *efuse, *cprh_pwr, *cprh_perf;
	u32 speedbin;
	int cpu, i, j, ret;

	osm_base = osm_ioremap_byname(pdev, "osm", &osm_phys);
	apcs_common = osm_ioremap_byname(pdev, "apcs", NULL);
	cprh_pwr = osm_ioremap_byname(pdev, "cprh-pwr", NULL);
	cprh_perf = osm_ioremap_byname(pdev, "cprh-perf", NULL);
	efuse = osm_ioremap_byname(pdev, "efuse", NULL);
	if (!osm_base || !apcs_common || !cprh_pwr || !cprh_perf || !efuse)
		return -ENODEV;

	/* Acquire optional BIMC DDR interconnect before touching CPRh/OSM HW */
	osm_ddr_icc = devm_of_icc_get(dev, "ddr");
	if (IS_ERR(osm_ddr_icc)) {
		ret = PTR_ERR(osm_ddr_icc);
		osm_ddr_icc = NULL;
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_warn(dev, "DDR interconnect unavailable (%d); skipping BIMC voting\n", ret);
	}
	INIT_WORK(&osm_ddr_work, osm_ddr_work_fn);
	init_irq_work(&osm_ddr_irq_work, osm_ddr_irq_work_fn);

	ret = enable_osm_clock(pdev, apcs_common);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable OSM clocks\n");

	speedbin = (readl_relaxed(efuse + 0x130) >> 29) & 0x7;
	dev_info(dev, "SDM660 speedbin=%u\n", speedbin);

	/* Cluster 0: PWR (MPIDR aff1 == 0) */
	osm_clusters[0].cluster_id = 0;
	osm_clusters[0].osm_pbase = osm_phys;
	osm_clusters[0].osm_base = osm_base;
	osm_clusters[0].cprh_base = cprh_pwr;
	osm_clusters[0].saw_base = devm_ioremap(dev, 0x17912000, 0x1000);
	if (speedbin == 3) {
		osm_clusters[0].lut = pwrcl_lut_bin3;
		osm_clusters[0].num_entries = ARRAY_SIZE(pwrcl_lut_bin3);
	} else {
		osm_clusters[0].lut = pwrcl_lut_bin014;
		osm_clusters[0].num_entries = ARRAY_SIZE(pwrcl_lut_bin014);
	}

	/* Cluster 1: PERF (MPIDR aff1 == 1) */
	osm_clusters[1].cluster_id = 1;
	osm_clusters[1].osm_pbase = osm_phys + OSM_CLUSTER_OFFSET;
	osm_clusters[1].osm_base = osm_base + OSM_CLUSTER_OFFSET;
	osm_clusters[1].cprh_base = cprh_perf;
	osm_clusters[1].saw_base = devm_ioremap(dev, 0x17812000, 0x1000);
	switch (speedbin) {
	case 0:
		osm_clusters[1].lut = perfcl_lut_bin0;
		osm_clusters[1].num_entries = ARRAY_SIZE(perfcl_lut_bin0);
		break;
	case 3:
		osm_clusters[1].lut = perfcl_lut_bin3;
		osm_clusters[1].num_entries = ARRAY_SIZE(perfcl_lut_bin3);
		break;
	case 4:
		osm_clusters[1].lut = perfcl_lut_bin4;
		osm_clusters[1].num_entries = ARRAY_SIZE(perfcl_lut_bin4);
		break;
	default:
		osm_clusters[1].lut = perfcl_lut_bin1;
		osm_clusters[1].num_entries = ARRAY_SIZE(perfcl_lut_bin1);
		break;
	}

	for (i = 0; i < 2; i++) {
		struct osm_cluster_data *c = &osm_clusters[i];

		cpumask_clear(&c->cpus);
		c->freq_table = devm_kcalloc(dev, c->num_entries + 1,
					     sizeof(*c->freq_table),
					     GFP_KERNEL);
		if (!c->freq_table)
			return -ENOMEM;

		for (j = 0; j < c->num_entries; j++)
			c->freq_table[j].frequency = c->lut[j].freq_hz / 1000;
		c->freq_table[j].frequency = CPUFREQ_TABLE_END;

		init_cluster_cprh(c, efuse, speedbin);
		init_cluster_osm(c);
		init_cluster_lmh(c);
	}

	for_each_possible_cpu(cpu) {
		int cid = MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1) ? 1 : 0;

		cpumask_set_cpu(cpu, &osm_clusters[cid].cpus);
	}

	ret = cpufreq_register_driver(&sdm660_osm_cpufreq_driver);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register cpufreq\n");

	if (device_create_file(dev, &dev_attr_osm_status))
		dev_warn(dev, "failed to create osm_status sysfs file\n");

	if (osm_ddr_icc) {
		dev_info(dev, "BIMC DDR interconnect scaling enabled\n");
		schedule_work(&osm_ddr_work);
	}

	return 0;
}

static const struct of_device_id sdm660_osm_of_match[] = {
	{ .compatible = "qcom,sdm660-osm-cpufreq" },
	{ }
};
MODULE_DEVICE_TABLE(of, sdm660_osm_of_match);

static struct platform_driver sdm660_osm_cpufreq_plat = {
	.driver = {
		.name = "qcom-osm-sdm660-cpufreq",
		.of_match_table = sdm660_osm_of_match,
	},
	.probe = sdm660_osm_cpufreq_probe,
};
builtin_platform_driver(sdm660_osm_cpufreq_plat);
