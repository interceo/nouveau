// SPDX-License-Identifier: MIT
/*
 * Pascal (GP107) zero-PMU NAFLL core/fabric clock control, telemetry, and
 * dynamic thermal safety watchdog.
 *
 * Uses CPU-writable PTRIM NAFLL registers (GPC 0x132a58, XBAR 0x136458,
 * SYS 0x136e58) and hardware frequency counters (GPC FR counter 0x132a74/78,
 * DRAMCLK counter 0x132128/2c) without requiring signed PMU RTOS firmware.
 *
 * In default mode (no voltage modification), pstate 0x05 programs the NAFLLs
 * to HW VF LUT USE_MIN (0x10200905), allowing the on-die ADC/LUT to boost
 * core and fabric clocks safely within stock P8 NVVDD while retraining PCIe
 * to Gen3 (8.0 GT/s). A periodic thermal watchdog automatically steps back
 * to P8 if die temperature reaches 83 C.
 */
#include "priv.h"

#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/workqueue.h>

#include <core/option.h>
#include <subdev/therm.h>
#include <subdev/timer.h>
#include <subdev/volt.h>

#define GP107_PTRIM_DRAM_CNTR_CFG		0x132128
#define GP107_PTRIM_DRAM_CNTR_CNT		0x13212c

#define GP107_PTRIM_GPC_NAFLL_LUT_STATUS	0x132a50
#define GP107_PTRIM_GPC_NAFLL_SW_FREQ_REQ	0x132a58
#define GP107_PTRIM_GPC_NAFLL_FR_CNT_LO		0x132a74
#define GP107_PTRIM_GPC_NAFLL_FR_CNT_HI		0x132a78

#define GP107_PTRIM_XBAR_NAFLL_SW_FREQ_REQ	0x136458
#define GP107_PTRIM_SYS_NAFLL_SW_FREQ_REQ	0x136e58

#define GP107_NAFLL_USE_MIN			0x10200905u

#define GP107_BOOST_ENTRY_MAX_TEMP_C		75
#define GP107_THERM_EMERGENCY_TEMP_C		83
#define GP107_THERM_POLL_MS			2000

#define GP107_PSTATE_P8				0x08
#define GP107_PSTATE_SAFE_NAFLL			0x05

#define gp107_clk(p) container_of((p), struct gp107_clk, base)

struct gp107_clk {
	struct nvkm_clk base;
	struct delayed_work therm_work;

	bool saved_defaults;
	bool boosted;

	u32 orig_gpc_req;
	u32 orig_xbar_req;
	u32 orig_sys_req;

	/* Staged target from calc() -> prog() */
	u32 target_gpc2_khz;
	u32 target_mclk_khz;
	u8  target_pstate;
};

static u64
gp107_clk_read_gpc_fr_cnt(struct nvkm_device *device)
{
	u32 hi1, lo, hi2;
	int tries = 8;

	do {
		hi1 = nvkm_rd32(device, GP107_PTRIM_GPC_NAFLL_FR_CNT_HI);
		lo  = nvkm_rd32(device, GP107_PTRIM_GPC_NAFLL_FR_CNT_LO);
		hi2 = nvkm_rd32(device, GP107_PTRIM_GPC_NAFLL_FR_CNT_HI);
	} while (hi1 != hi2 && --tries > 0);

	return ((u64)hi2 << 32) | lo;
}

static int
gp107_clk_measure_gpc2_khz(struct nvkm_device *device)
{
	u64 t0, t1, c0, c1;

	t0 = nvkm_timer_read(device->timer);
	c0 = gp107_clk_read_gpc_fr_cnt(device);
	usleep_range(5000, 6000);
	t1 = nvkm_timer_read(device->timer);
	c1 = gp107_clk_read_gpc_fr_cnt(device);

	if (t1 > t0 && c1 > c0)
		return (int)div64_u64((c1 - c0) * 1000000ULL, t1 - t0);

	{
		u32 ndiv = (nvkm_rd32(device, GP107_PTRIM_GPC_NAFLL_LUT_STATUS) >> 8) & 0x1ff;

		return (int)div_u64((u64)ndiv * 405000ULL, 16);
	}
}

static int
gp107_clk_measure_mclk_khz(struct nvkm_device *device)
{
	u32 cnt;

	nvkm_wr32(device, GP107_PTRIM_DRAM_CNTR_CFG, BIT(24) | 0x30000000u);
	(void)nvkm_rd32(device, GP107_PTRIM_DRAM_CNTR_CFG);
	udelay(200);

	nvkm_wr32(device, GP107_PTRIM_DRAM_CNTR_CFG,
		  0x30000000u | BIT(20) | BIT(16) | 2700u);
	(void)nvkm_rd32(device, GP107_PTRIM_DRAM_CNTR_CFG);
	usleep_range(5000, 6000);

	cnt = nvkm_rd32(device, GP107_PTRIM_DRAM_CNTR_CNT) & 0x000fffffu;
	return (int)(cnt * 40u);
}

static void
gp107_clk_save_defaults(struct gp107_clk *clk)
{
	struct nvkm_device *device = clk->base.subdev.device;

	if (clk->saved_defaults)
		return;

	clk->orig_gpc_req  = nvkm_rd32(device, GP107_PTRIM_GPC_NAFLL_SW_FREQ_REQ);
	clk->orig_xbar_req = nvkm_rd32(device, GP107_PTRIM_XBAR_NAFLL_SW_FREQ_REQ);
	clk->orig_sys_req  = nvkm_rd32(device, GP107_PTRIM_SYS_NAFLL_SW_FREQ_REQ);
	clk->saved_defaults = true;
}

static void
gp107_clk_therm_watchdog(struct work_struct *work)
{
	struct gp107_clk *clk = container_of(work, struct gp107_clk, therm_work.work);
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	int temp;

	if (!clk->boosted)
		return;

	if (device->therm) {
		temp = nvkm_therm_temp_get(device->therm);
		if (temp >= GP107_THERM_EMERGENCY_TEMP_C) {
			nvkm_warn(subdev,
				  "thermal limit reached (%dC >= %dC), stepping down to P8\n",
				  temp, GP107_THERM_EMERGENCY_TEMP_C);
			nvkm_clk_ustate(&clk->base, GP107_PSTATE_P8, 1);
			nvkm_clk_ustate(&clk->base, GP107_PSTATE_P8, 0);
			return;
		}
	}

	schedule_delayed_work(&clk->therm_work, msecs_to_jiffies(GP107_THERM_POLL_MS));
}

static int
gp107_clk_read(struct nvkm_clk *base, enum nv_clk_src src)
{
	struct nvkm_device *device = base->subdev.device;

	switch (src) {
	case nv_clk_src_crystal:
		return device->crystal;
	case nv_clk_src_gpc:
		return gp107_clk_measure_gpc2_khz(device);
	case nv_clk_src_mem:
		return gp107_clk_measure_mclk_khz(device);
	default:
		return -EINVAL;
	}
}

static int
gp107_clk_calc(struct nvkm_clk *base, struct nvkm_cstate *cstate)
{
	struct gp107_clk *clk = gp107_clk(base);

	clk->target_gpc2_khz = cstate->domain[nv_clk_src_gpc];
	clk->target_mclk_khz = cstate->domain[nv_clk_src_mem];
	clk->target_pstate   = cstate->id;
	return 0;
}

static void
gp107_clk_restore_nafll(struct gp107_clk *clk)
{
	struct nvkm_device *device = clk->base.subdev.device;

	if (!clk->saved_defaults || !clk->boosted)
		return;

	nvkm_wr32(device, GP107_PTRIM_GPC_NAFLL_SW_FREQ_REQ,  clk->orig_gpc_req);
	nvkm_wr32(device, GP107_PTRIM_XBAR_NAFLL_SW_FREQ_REQ, clk->orig_xbar_req);
	nvkm_wr32(device, GP107_PTRIM_SYS_NAFLL_SW_FREQ_REQ,  clk->orig_sys_req);
	(void)nvkm_rd32(device, GP107_PTRIM_GPC_NAFLL_SW_FREQ_REQ);
	usleep_range(10000, 12000);
	clk->boosted = false;
}

static int
gp107_clk_prog(struct nvkm_clk *base)
{
	struct gp107_clk *clk = gp107_clk(base);
	struct nvkm_subdev *subdev = &base->subdev;
	struct nvkm_device *device = subdev->device;
	int temp;

	gp107_clk_save_defaults(clk);

	if (clk->target_pstate == GP107_PSTATE_P8) {
		cancel_delayed_work(&clk->therm_work);
		gp107_clk_restore_nafll(clk);
		nvkm_info(subdev, "restored native P8 (SM=%d MHz, MCLK=%d MHz)\n",
			  gp107_clk_measure_gpc2_khz(device) / 2000,
			  gp107_clk_measure_mclk_khz(device) / 1000);
		return 0;
	}

	if (device->therm) {
		temp = nvkm_therm_temp_get(device->therm);
		if (temp >= GP107_BOOST_ENTRY_MAX_TEMP_C) {
			nvkm_warn(subdev, "refusing NAFLL boost at %dC (limit %dC)\n",
				  temp, GP107_BOOST_ENTRY_MAX_TEMP_C);
			return -EOVERFLOW;
		}
	}

	nvkm_wr32(device, GP107_PTRIM_XBAR_NAFLL_SW_FREQ_REQ, GP107_NAFLL_USE_MIN);
	nvkm_wr32(device, GP107_PTRIM_SYS_NAFLL_SW_FREQ_REQ,  GP107_NAFLL_USE_MIN);
	nvkm_wr32(device, GP107_PTRIM_GPC_NAFLL_SW_FREQ_REQ,  GP107_NAFLL_USE_MIN);
	(void)nvkm_rd32(device, GP107_PTRIM_GPC_NAFLL_SW_FREQ_REQ);
	usleep_range(15000, 20000);
	clk->boosted = true;
	schedule_delayed_work(&clk->therm_work, msecs_to_jiffies(GP107_THERM_POLL_MS));

	nvkm_info(subdev, "NAFLL HW VF LUT active (SM=%d MHz, MCLK=%d MHz)\n",
		  gp107_clk_measure_gpc2_khz(device) / 2000,
		  gp107_clk_measure_mclk_khz(device) / 1000);
	return 0;
}

static void
gp107_clk_tidy(struct nvkm_clk *base)
{
}

static void
gp107_clk_fini(struct nvkm_clk *base)
{
	struct gp107_clk *clk = gp107_clk(base);

	cancel_delayed_work_sync(&clk->therm_work);
	gp107_clk_restore_nafll(clk);
}

static int
gp107_clk_add_pstate(struct nvkm_clk *clk, u8 id, u8 volt_id,
		     u32 sm_mhz, u32 mclk_mhz, enum nvkm_pcie_speed pcie_speed)
{
	struct nvkm_pstate *pstate;

	pstate = kzalloc_obj(*pstate);
	if (!pstate)
		return -ENOMEM;

	INIT_LIST_HEAD(&pstate->list);
	pstate->pstate = id;
	pstate->pcie_speed = pcie_speed;
	pstate->pcie_width = 16;
	pstate->base.id = id;
	pstate->base.voltage = volt_id;
	pstate->base.domain[nv_clk_src_gpc] = sm_mhz * 2000u;
	pstate->base.domain[nv_clk_src_mem] = mclk_mhz * 1000u;

	list_add_tail(&pstate->head, &clk->states);
	clk->state_nr++;
	return 0;
}

static int
gp107_clk_parse_mode(struct nvkm_clk *clk, const char *mode, int arglen)
{
	struct nvkm_pstate *pstate;
	char buf[16];
	long req;
	int i = 0;

	if (!mode || arglen <= 0 || arglen >= sizeof(buf))
		return -1;
	if (!strncasecmp(mode, "disabled", arglen))
		return -1;
	if (!strncasecmp(mode, "auto", arglen))
		return -2;

	memcpy(buf, mode, arglen);
	buf[arglen] = '\0';
	if (kstrtol(buf, 0, &req))
		return -1;

	list_for_each_entry(pstate, &clk->states, head) {
		if (pstate->pstate == req)
			return i;
		i++;
	}
	return -1;
}

static const struct nvkm_clk_func
gp107_clk = {
	.fini = gp107_clk_fini,
	.read = gp107_clk_read,
	.calc = gp107_clk_calc,
	.prog = gp107_clk_prog,
	.tidy = gp107_clk_tidy,
	.domains = {
		{ nv_clk_src_crystal, 0xff },
		{ nv_clk_src_gpc,     0x00, NVKM_CLK_DOM_FLAG_CORE, "core", 2000 },
		{ nv_clk_src_mem,     0x03, 0,                      "memory", 1000 },
		{ nv_clk_src_max }
	}
};

int
gp107_clk_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
	      struct nvkm_clk **pclk)
{
	struct gp107_clk *clk;
	const char *mode;
	int ret, arglen;

	clk = kzalloc_obj(*clk);
	if (!clk)
		return -ENOMEM;
	INIT_DELAYED_WORK(&clk->therm_work, gp107_clk_therm_watchdog);
	*pclk = &clk->base;

	ret = nvkm_clk_ctor(&gp107_clk, device, type, inst, true, &clk->base);
	if (ret)
		return ret;

	/*
	 * Pascal uses VBIOS perf table v5.0 which nvkm_pstate_new() does not
	 * parse; populate verified zero-PMU operating points when empty.
	 */
	if (clk->base.state_nr == 0) {
		ret = gp107_clk_add_pstate(&clk->base, GP107_PSTATE_P8, 0,
					   653, 405, NVKM_PCIE_SPEED_2_5);
		if (ret)
			return ret;

		ret = gp107_clk_add_pstate(&clk->base, GP107_PSTATE_SAFE_NAFLL, 0,
					   1238, 405, NVKM_PCIE_SPEED_8_0);
		if (ret)
			return ret;
	}

	mode = nvkm_stropt(device->cfgopt, "NvClkMode", &arglen);
	if (mode) {
		int idx = gp107_clk_parse_mode(&clk->base, mode, arglen);

		clk->base.ustate_ac = idx;
		clk->base.ustate_dc = idx;
	}

	mode = nvkm_stropt(device->cfgopt, "NvClkModeAC", &arglen);
	if (mode)
		clk->base.ustate_ac = gp107_clk_parse_mode(&clk->base, mode, arglen);

	mode = nvkm_stropt(device->cfgopt, "NvClkModeDC", &arglen);
	if (mode)
		clk->base.ustate_dc = gp107_clk_parse_mode(&clk->base, mode, arglen);

	return 0;
}
