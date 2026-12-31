// SPDX-License-Identifier: MIT
/*
 * Pascal (GP107) zero-PMU NAFLL core/fabric clock control, dynamic thermal
 * watchdog, and opt-in P0/OC + GDDR5 MCLK reclocking (405/810/3504 MHz).
 *
 * Voltage control is delegated to the gp100 nvkm_volt subdev via standard
 * nvkm_cstate_prog() sequencing (raise NVVDD before clocks, drop clocks and
 * MCLK before lowering NVVDD).
 *
 * Opt-in modes (via nouveau.config=...):
 *   - NvVoltSor=1: handled by gp100_volt; unlocks pstate 0x00 (Full P0,
 *     ~1784 MHz SM @ 1050 mV) and 0x0f (Overdrive ~1923 MHz SM when NvBoost=2).
 *   - NvMclk=1: enables GDDR5 MCLK switching (810 MHz pstate 0x04 at stock
 *     NVVDD; 3504 MHz / 7008 MT/s on pstate 0x00/0x0f when paired with
 *     NvVoltSor=1) on verified GP107 2048 MiB GDDR5 strap 6 boards.
 */
#include "priv.h"
#include "gp107_mclk_patram.h"

#include <linux/delay.h>
#include <linux/irqflags.h>
#include <linux/math64.h>
#include <linux/workqueue.h>

#include <core/option.h>
#include <subdev/therm.h>
#include <subdev/timer.h>
#include <subdev/volt.h>

#define GP107_PMC_BOOT_0			0x000000
#define GP107_PMGR_GPIO_OUTPUT_CNTL_TRIGGER	0x00d604
#define GP107_PMGR_GPIO_MEM_6			0x00d628
#define GP107_PMGR_GPIO_MEM_FBVDDQ		0x00d630
#define GP107_PMGR_GPIO_MEM_VREF		0x00d638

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

#define GP107_MCLK_P8_MHZ			405u
#define GP107_MCLK_P5_MHZ			810u
#define GP107_MCLK_P0_MHZ			3504u
#define GP107_STRAP_GDDR5_GROUP6		6u

#define GP107_PSTATE_P8				0x08
#define GP107_PSTATE_SAFE_NAFLL			0x05
#define GP107_PSTATE_MCLK_810			0x04
#define GP107_PSTATE_P0				0x00
#define GP107_PSTATE_OC				0x0f

#define gp107_clk(p) container_of((p), struct gp107_clk, base)

struct gp107_clk {
	struct nvkm_clk base;
	struct delayed_work therm_work;

	bool allow_mclk;
	bool saved_defaults;
	bool boosted;
	bool patram_loaded;

	u32 cur_mclk_mhz;

	/* Saved native register state for clean restore */
	u32 orig_gpc_req;
	u32 orig_xbar_req;
	u32 orig_sys_req;
	u32 orig_gpio6;
	u32 orig_gpio8;
	u32 orig_gpio10;

	/* Staged target from calc() -> prog() */
	u32 target_gpc2_khz;
	u32 target_mclk_khz;
	u8  target_pstate;
};

static inline void
gp107_flush(struct nvkm_device *device)
{
	(void)nvkm_rd32(device, GP107_PMC_BOOT_0);
}

static inline void
gp107_wr_Q(struct nvkm_device *device, u32 val)
{
	nvkm_wr32(device, 0x900910, val);
	nvkm_wr32(device, 0x900914, val);
	nvkm_wr32(device, 0x904910, val);
	nvkm_wr32(device, 0x904914, val);
}

static int
gp107_poll_eq_us(struct nvkm_device *device, u32 reg, u32 mask, u32 exp,
		 u32 timeout_us)
{
	u64 end = nvkm_timer_read(device->timer) + (u64)timeout_us * 1000ULL;

	while (nvkm_timer_read(device->timer) < end) {
		u32 v = nvkm_rd32(device, reg);

		if ((v & 0xffff0000u) == 0xbadf0000u)
			return -EIO;
		if ((v & mask) == exp)
			return 0;
		cpu_relax();
	}

	return -ETIMEDOUT;
}

static u64
gp107_vidmem_mb(struct nvkm_device *device)
{
	u32 data = nvkm_rd32(device, 0x100ce0);
	u64 size_mb = (u64)((data & 0x000003f0u) >> 4) << (data & 0x0000000fu);

	if (data & 0x40000000u)
		return size_mb / 16 * 15;
	return size_mb;
}

static int
gp107_clk_check_mclk_board(struct gp107_clk *clk)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 strap = nvkm_rd32(device, 0x10ebb0) & 0x1fu;
	u64 vram_mb = gp107_vidmem_mb(device);

	if (strap != GP107_STRAP_GDDR5_GROUP6 || vram_mb != 2048ULL) {
		nvkm_warn(subdev,
			  "NvMclk: requires GP107 2048 MiB strap 6 (found %llu MiB strap %u)\n",
			  vram_mb, strap);
		return -EOPNOTSUPP;
	}

	return 0;
}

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
	clk->orig_gpio6    = nvkm_rd32(device, GP107_PMGR_GPIO_MEM_6) & ~BIT(14);
	clk->orig_gpio8    = nvkm_rd32(device, GP107_PMGR_GPIO_MEM_FBVDDQ) & ~BIT(14);
	clk->orig_gpio10   = nvkm_rd32(device, GP107_PMGR_GPIO_MEM_VREF) & ~BIT(14);
	clk->cur_mclk_mhz  = GP107_MCLK_P8_MHZ;
	clk->saved_defaults = true;
}

static void
gp107_mclk_load_patram_once(struct gp107_clk *clk)
{
	struct nvkm_device *device = clk->base.subdev.device;
	size_t i;

	if (clk->patram_loaded)
		return;

	for (i = 0; i < ARRAY_SIZE(gp107_mclk_patram); i++)
		nvkm_wr32(device, gp107_mclk_patram[i].reg,
			  gp107_mclk_patram[i].val);
	gp107_flush(device);
	clk->patram_loaded = true;
}

/* Clean restore from 810 MHz (P5) or 3504 MHz (P0) back to native 405 MHz (P8) */
static int
gp107_mclk_restore_405(struct gp107_clk *clk)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	bool from_high = (clk->cur_mclk_mhz == GP107_MCLK_P0_MHZ);
	unsigned long flags;
	int rc1, rc2, rc3;

	if (clk->cur_mclk_mhz == GP107_MCLK_P8_MHZ)
		return 0;

	local_irq_save(flags);

	nvkm_wr32(device, 0x137300, 0x20000103u);

	/* Enter self-refresh */
	nvkm_wr32(device, 0x9a0200, from_high ? 0x1a8f1000u : 0x028f9000u);
	gp107_wr_Q(device, from_high ? 0x240c0000u : 0x080c0000u);
	nvkm_wr32(device, 0x9a0210, 0x00000000u);
	gp107_flush(device);
	udelay(1);
	nvkm_wr32(device, 0x9a0310, 0x00000001u);
	gp107_flush(device);
	udelay(1);
	nvkm_wr32(device, 0x9a0200, from_high ? 0x9a8f1000u : 0x828f9000u);
	nvkm_wr32(device, 0x9a0314, 0x00000001u);
	nvkm_wr32(device, 0x9a0200, from_high ? 0x1a8f1000u : 0x028f9000u);
	nvkm_wr32(device, 0x9a0090, 0x00000061u);
	nvkm_wr32(device, 0x9a0090, 0xc000007fu);
	gp107_flush(device);
	udelay(1);

	if (from_high) {
		nvkm_wr32(device, 0x9a0698, 0x00000000u);
		nvkm_wr32(device, 0x9a069c, 0x00000000u);
		nvkm_wr32(device, 0x9a0824, 0xf78f8f85u);
		nvkm_wr32(device, 0x9a1f38, 0x00010000u);
		nvkm_wr32(device, 0x9a1f34, 0x00010000u);
		nvkm_wr32(device, 0x9a0d34, 0x00000000u);
		nvkm_wr32(device, 0x9a0824, 0xf78f8fe7u);
		nvkm_wr32(device, 0x9a0d40, 0x0001e000u);
		nvkm_wr32(device, 0x9a0824, 0x40878fe7u);
		nvkm_wr32(device, 0x9a0808, 0x4aa00070u);
		nvkm_wr32(device, 0x9a0200, 0x028f9000u);
		nvkm_wr32(device, 0x9a0800, 0x00000004u);
		nvkm_wr32(device, 0x9a0830, 0x01672090u);
		nvkm_wr32(device, 0x9a0830, 0x00672090u);

		nvkm_wr32(device, 0x1373f4, 0x00001112u);
		nvkm_wr32(device, 0x1373f4, 0x00001110u);
		nvkm_wr32(device, 0x1373f4, 0x00001100u);
		nvkm_wr32(device, 0x132000, 0x98030000u);
		nvkm_wr32(device, 0x132000, 0x98030002u);
	} else {
		nvkm_wr32(device, 0x1373f4, 0x00011111u);
		nvkm_wr32(device, 0x1373f4, 0x00011110u);
		nvkm_wr32(device, 0x1373f4, 0x00011100u);
	}

	/* Switch REFMPLL back to 405 MHz (P8) */
	nvkm_wr32(device, 0x132020, 0x20030000u);
	nvkm_wr32(device, 0x137320, 0x00000000u);
	nvkm_wr32(device, 0x132030, 0x10000006u);
	nvkm_wr32(device, 0x132034, 0x06671000u);
	nvkm_wr32(device, 0x132024, 0x00043b01u);
	nvkm_wr32(device, 0x13202c, 0x00000100u);
	nvkm_wr32(device, 0x132028, 0x10080010u);
	nvkm_wr32(device, 0x132020, 0x20030001u);
	gp107_flush(device);
	rc1 = gp107_poll_eq_us(device, 0x137390, 0x00020000u, 0x00020000u, 1000);

	nvkm_wr32(device, 0x13202c, 0x00000300u);
	nvkm_wr32(device, 0x132028, 0x10040010u);
	nvkm_wr32(device, 0x1373f4, 0x00011100u);
	nvkm_wr32(device, 0x1373f4, 0x00011110u);
	nvkm_wr32(device, 0x1373f0, 0x00000001u);
	nvkm_wr32(device, 0x1373ec, 0x00010000u);
	nvkm_wr32(device, 0x1373f4, 0x00011111u);
	nvkm_wr32(device, 0x1373f4, 0x00001111u);

	/* Restore P8 PHY, VREF_RX, delays, and T46 timings */
	nvkm_wr32(device, 0x9a0830, 0x00272091u);
	nvkm_wr32(device, 0x9a065c, 0x00000000u);
	nvkm_wr32(device, 0x9a070c, 0x00001414u);
	nvkm_wr32(device, 0x9a0698, 0x06060606u);
	nvkm_wr32(device, 0x9a069c, 0x06060606u);
	nvkm_wr32(device, 0x9a06a0, 0x1c1c1c1cu);
	nvkm_wr32(device, 0x9a06a4, 0x1c1c1c1cu);
	nvkm_wr32(device, 0x9a06a8, 0x0f0f0f0fu);
	nvkm_wr32(device, 0x9a06ac, 0x0f0f0f0fu);
	nvkm_wr32(device, 0x9a060c, 0xfd002050u);
	nvkm_wr32(device, 0x9a0ed4, 0x40000000u);
	nvkm_wr32(device, 0x9a0ed4, 0x00000000u);
	nvkm_wr32(device, 0x9a0824, 0x40848fe7u);
	gp107_flush(device);
	udelay(12);

	nvkm_wr32(device, 0x900050, 0xff100447u);
	nvkm_wr32(device, 0x904050, 0xff100445u);
	nvkm_wr32(device, 0x9a0400, 0x00001707u);
	nvkm_wr32(device, 0x9a0410, 0x30018707u);
	nvkm_wr32(device, 0x9a0420, 0x00000142u);
	nvkm_wr32(device, 0x9a0440, 0x22444f40u);
	nvkm_wr32(device, 0x9a0444, 0x0466001fu);
	nvkm_wr32(device, 0x9a0468, 0x39c01005u);
	nvkm_wr32(device, 0x9a082c, 0x00150000u);
	nvkm_wr32(device, 0x9a0830, 0x00271091u);
	nvkm_wr32(device, 0x9a0248, 0x041455a6u);
	nvkm_wr32(device, 0x9a0290, 0x0410190cu);
	nvkm_wr32(device, 0x9a0294, 0x24310289u);
	nvkm_wr32(device, 0x9a0298, 0x88050411u);
	nvkm_wr32(device, 0x9a029c, 0x2200134cu);
	nvkm_wr32(device, 0x9a02a0, 0xd3610032u);
	nvkm_wr32(device, 0x9a02a4, 0xa6b27092u);
	nvkm_wr32(device, 0x9a02a8, 0x0100860bu);
	nvkm_wr32(device, 0x9a02cc, 0x0c023900u);
	nvkm_wr32(device, 0x9a0604, 0x00000201u);
	nvkm_wr32(device, 0x9a0614, 0x30033e77u);
	nvkm_wr32(device, 0x9a0610, 0x30033e77u);
	nvkm_wr32(device, 0x9a0808, 0x48000070u);
	nvkm_wr32(device, 0x100710, 0x802e5e56u);
	nvkm_wr32(device, 0x100714, 0x00001517u);
	nvkm_wr32(device, 0x100778, 0x82000333u);
	nvkm_wr32(device, 0x137270, 0x87100004u);
	nvkm_wr32(device, 0x137474, 0x10100008u);
	nvkm_wr32(device, 0x137478, 0x00080804u);
	nvkm_wr32(device, 0x9a0250, 0x000000a3u);
	nvkm_wr32(device, 0x9a024c, 0x09050c85u);
	nvkm_wr32(device, 0x9a1f30, 0x002c1603u);
	nvkm_wr32(device, 0x9a08e0, 0x00000000u);
	nvkm_wr32(device, 0x9a0090, 0x4000007eu);
	gp107_flush(device);
	udelay(2);

	/* Exit self-refresh & apply P8 MRs + restore saved memory GPIOs */
	nvkm_wr32(device, 0x9a0314, 0x00000001u);
	nvkm_wr32(device, 0x9a0310, 0x00000001u);
	nvkm_wr32(device, 0x9a0210, 0x80000000u);
	nvkm_wr32(device, 0x9a0338, 0x00300023u);
	nvkm_wr32(device, 0x9a033c, 0x004007afu);
	nvkm_wr32(device, 0x9a0300, 0x00000125u);
	nvkm_wr32(device, 0x9a0354, 0x00800000u);
	gp107_flush(device);
	udelay(1);
	nvkm_wr32(device, 0x9a0330, 0x00100030u);
	nvkm_wr32(device, 0x9a0344, 0x00600008u);
	nvkm_wr32(device, 0x9a0348, 0x00700088u);
	if (from_high) {
		nvkm_wr32(device, GP107_PMGR_GPIO_MEM_6, clk->orig_gpio6);
		nvkm_wr32(device, GP107_PMGR_GPIO_MEM_FBVDDQ, clk->orig_gpio8);
		nvkm_wr32(device, GP107_PMGR_GPIO_MEM_VREF, clk->orig_gpio10);
		nvkm_wr32(device, GP107_PMGR_GPIO_OUTPUT_CNTL_TRIGGER, 1u);
		gp107_flush(device);
		udelay(20);
	}
	nvkm_wr32(device, 0x9a0200, 0x828f9000u);
	nvkm_wr32(device, 0x9a0318, 0x00000001u);
	nvkm_wr32(device, 0x9a0200, 0x028f9000u);
	gp107_flush(device);
	udelay(1);

	/* P8 WCK2CK training */
	nvkm_wr32(device, 0x9a0978, 0x887a3e0fu);
	nvkm_wr32(device, 0x9a0830, 0x00271091u);
	gp107_wr_Q(device, 0x880a0000u);
	gp107_flush(device);
	rc2 = gp107_poll_eq_us(device, 0x900974, 0x0000000fu, 0u, 5000);
	rc3 = gp107_poll_eq_us(device, 0x904974, 0x0000000fu, 0u, 5000);
	nvkm_wr32(device, 0x9a0830, 0x01271091u);
	nvkm_wr32(device, 0x9a0830, 0x00271091u);
	gp107_wr_Q(device, 0x08020000u);
	nvkm_wr32(device, 0x9a0200, 0x028f9800u);
	gp107_flush(device);

	local_irq_restore(flags);

	clk->cur_mclk_mhz = GP107_MCLK_P8_MHZ;
	nvkm_info(subdev, "MCLK restored to 405 MHz (P8, polls=%d,%d,%d)\n",
		  rc1, rc2, rc3);
	return (rc1 || rc2 || rc3) ? -EIO : 0;
}

/* Switch 405 MHz (P8) -> 810 MHz (P5, REFMPLL P=2, GP107 T45) */
static int
gp107_mclk_set_810(struct gp107_clk *clk)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	unsigned long flags;
	int rc, rc1, rc2, rc3;

	if (clk->cur_mclk_mhz == GP107_MCLK_P5_MHZ)
		return 0;
	if (clk->cur_mclk_mhz != GP107_MCLK_P8_MHZ) {
		rc = gp107_mclk_restore_405(clk);
		if (rc)
			return rc;
	}

	local_irq_save(flags);

	nvkm_wr32(device, 0x137300, 0x20000103u);
	nvkm_wr32(device, 0x9a0200, 0x028f9000u);
	gp107_wr_Q(device, 0x080c0000u);
	nvkm_wr32(device, 0x9a0210, 0x00000000u);
	gp107_flush(device);
	udelay(1);
	nvkm_wr32(device, 0x9a0310, 0x00000001u);
	gp107_flush(device);
	udelay(1);
	nvkm_wr32(device, 0x9a0200, 0x828f9000u);
	nvkm_wr32(device, 0x9a0314, 0x00000001u);
	nvkm_wr32(device, 0x9a0200, 0x028f9000u);
	nvkm_wr32(device, 0x9a0090, 0x00000061u);
	nvkm_wr32(device, 0x9a0090, 0xc000007fu);
	gp107_flush(device);
	udelay(1);

	nvkm_wr32(device, 0x1373f4, 0x00011111u);
	nvkm_wr32(device, 0x1373f4, 0x00011110u);
	nvkm_wr32(device, 0x1373f4, 0x00011100u);
	nvkm_wr32(device, 0x132020, 0x20030000u);
	nvkm_wr32(device, 0x137320, 0x00000000u);
	nvkm_wr32(device, 0x132024, 0x00023b01u);
	nvkm_wr32(device, 0x13202c, 0x00000100u);
	nvkm_wr32(device, 0x132028, 0x10080010u);
	nvkm_wr32(device, 0x132020, 0x20030001u);
	gp107_flush(device);
	rc1 = gp107_poll_eq_us(device, 0x137390, 0x00020000u, 0x00020000u, 1000);

	nvkm_wr32(device, 0x13202c, 0x00000300u);
	nvkm_wr32(device, 0x132028, 0x10040010u);
	nvkm_wr32(device, 0x1373f4, 0x00011110u);
	nvkm_wr32(device, 0x1373ec, 0x00010000u);
	nvkm_wr32(device, 0x1373f4, 0x00011111u);
	nvkm_wr32(device, 0x1373f4, 0x00001111u);

	nvkm_wr32(device, 0x9a065c, 0x00000011u);
	nvkm_wr32(device, 0x9a070c, 0x00001414u);
	nvkm_wr32(device, 0x9006a0, 0x10101010u);
	nvkm_wr32(device, 0x9006a4, 0x10101010u);
	nvkm_wr32(device, 0x9046a0, 0x10101010u);
	nvkm_wr32(device, 0x9046a4, 0x10101010u);
	nvkm_wr32(device, 0x9a0ed4, 0x40000000u);
	nvkm_wr32(device, 0x9a0ed4, 0x00000000u);
	gp107_flush(device);
	udelay(12);

	nvkm_wr32(device, 0x9a0248, 0x070c4442u);
	nvkm_wr32(device, 0x9a0290, 0x07183114u);
	nvkm_wr32(device, 0x9a0294, 0x24620288u);
	nvkm_wr32(device, 0x9a0298, 0x88070411u);
	nvkm_wr32(device, 0x9a029c, 0x2200194au);
	nvkm_wr32(device, 0x9a02a0, 0xd3620032u);
	nvkm_wr32(device, 0x9a02a4, 0xa6b270a2u);
	nvkm_wr32(device, 0x9a02cc, 0x0d023900u);
	nvkm_wr32(device, 0x9a024c, 0x09050c85u);
	nvkm_wr32(device, 0x9a0090, 0x4000007eu);
	gp107_flush(device);
	udelay(2);

	nvkm_wr32(device, 0x9a0314, 0x00000001u);
	nvkm_wr32(device, 0x9a0310, 0x00000001u);
	nvkm_wr32(device, 0x9a0210, 0x80000000u);
	nvkm_wr32(device, 0x9a0338, 0x00300123u);
	nvkm_wr32(device, 0x9a0300, 0x0000031du);
	gp107_flush(device);
	udelay(1);
	nvkm_wr32(device, 0x9a0200, 0x828f9000u);
	nvkm_wr32(device, 0x9a0318, 0x00000001u);
	nvkm_wr32(device, 0x9a0200, 0x028f9000u);
	gp107_flush(device);
	udelay(1);

	nvkm_wr32(device, 0x9a0978, 0x887a1e0bu);
	nvkm_wr32(device, 0x9a0830, 0x00271091u);
	gp107_wr_Q(device, 0x980a0000u);
	gp107_flush(device);
	rc2 = gp107_poll_eq_us(device, 0x900974, 0x0000000fu, 0u, 5000);
	rc3 = gp107_poll_eq_us(device, 0x904974, 0x0000000fu, 0u, 5000);
	nvkm_wr32(device, 0x9a0830, 0x01271091u);
	nvkm_wr32(device, 0x9a0830, 0x00271091u);
	gp107_wr_Q(device, 0x19080000u);
	nvkm_wr32(device, 0x9a0200, 0x028f9800u);
	gp107_flush(device);

	local_irq_restore(flags);

	clk->cur_mclk_mhz = GP107_MCLK_P5_MHZ;
	nvkm_info(subdev, "MCLK boosted to 810 MHz (P5, polls=%d,%d,%d)\n",
		  rc1, rc2, rc3);
	return (rc1 || rc2 || rc3) ? -EIO : 0;
}

/* Switch 405 MHz (P8) -> 3504 MHz (P0, 7008 MT/s GDDR5, GP107 strap 6) */
static int
gp107_mclk_set_3504(struct gp107_clk *clk)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	unsigned long flags;
	int rc, rc1, rc2, rc3, rc4, rc5, rc6;

	if (clk->cur_mclk_mhz == GP107_MCLK_P0_MHZ)
		return 0;

	if (clk->cur_mclk_mhz != GP107_MCLK_P8_MHZ) {
		rc = gp107_mclk_restore_405(clk);
		if (rc)
			return rc;
	}

	gp107_mclk_load_patram_once(clk);

	/* Host pre-writes & GP107 P0 memory power/VREF GPIOs (settle before SR) */
	nvkm_wr32(device, 0x132000, 0x98010000u);
	(void)nvkm_rd32(device, 0x132000);
	(void)nvkm_rd32(device, 0x132000);
	nvkm_wr32(device, 0x137300, 0x20000103u);

	nvkm_wr32(device, 0x9a0330, 0x00100014u);
	nvkm_wr32(device, GP107_PMGR_GPIO_MEM_6, 0x00003000u);
	nvkm_wr32(device, GP107_PMGR_GPIO_MEM_FBVDDQ, 0x00003000u);
	nvkm_wr32(device, GP107_PMGR_GPIO_MEM_VREF, 0x00002000u);
	nvkm_wr32(device, GP107_PMGR_GPIO_OUTPUT_CNTL_TRIGGER, 1u);
	gp107_flush(device);
	usleep_range(3000, 4000);

	local_irq_save(flags);

	/* Enter self-refresh */
	nvkm_wr32(device, 0x9a0200, 0x028f9000u);
	gp107_wr_Q(device, 0x000c0000u);
	nvkm_wr32(device, 0x9a0210, 0x00000000u);
	gp107_flush(device);
	udelay(1);
	nvkm_wr32(device, 0x9a0310, 0x00000001u);
	gp107_flush(device);
	udelay(1);
	nvkm_wr32(device, 0x9a0348, 0x00700088u);
	nvkm_wr32(device, 0x9a0200, 0x828f9000u);
	nvkm_wr32(device, 0x9a0314, 0x00000001u);
	nvkm_wr32(device, 0x9a0200, 0x028f9000u);
	nvkm_wr32(device, 0x9a0090, 0x00000061u);
	nvkm_wr32(device, 0x9a0090, 0xc000007fu);
	gp107_flush(device);
	udelay(1);

	/* Pre-PLL PHY prep */
	nvkm_wr32(device, 0x9a0698, 0x00000000u);
	nvkm_wr32(device, 0x9a069c, 0x00000000u);
	nvkm_wr32(device, 0x9a0824, 0xf78c8fe7u);
	nvkm_wr32(device, 0x9a0d40, 0x0001e020u);
	nvkm_wr32(device, 0x9a0200, 0x1a8f9000u);
	nvkm_wr32(device, 0x9a0800, 0x00000000u);
	nvkm_wr32(device, 0x1373f0, 0x00000003u);
	nvkm_wr32(device, 0x9a0830, 0x00679090u);

	/* Park mux & lock REFMPLL at 292.000 MHz */
	nvkm_wr32(device, 0x1373f4, 0x00010011u);
	nvkm_wr32(device, 0x1373f4, 0x00010010u);
	nvkm_wr32(device, 0x1373f4, 0x00010000u);
	nvkm_wr32(device, 0x132020, 0x20030000u);
	nvkm_wr32(device, 0x137320, 0x00000000u);
	nvkm_wr32(device, 0x132030, 0xf25f1009u);
	nvkm_wr32(device, 0x132034, 0xeb74f25fu);
	nvkm_wr32(device, 0x132024, 0x00053601u);
	nvkm_wr32(device, 0x13202c, 0x00000100u);
	nvkm_wr32(device, 0x132028, 0x10080010u);
	nvkm_wr32(device, 0x132020, 0x20030001u);
	gp107_flush(device);
	rc1 = gp107_poll_eq_us(device, 0x137390, 0x00020000u, 0x00020000u, 1000);

	/* Lock DRAMPLL x12 -> 3504.0 MHz */
	nvkm_wr32(device, 0x13202c, 0x00000300u);
	nvkm_wr32(device, 0x132028, 0x10040010u);
	nvkm_wr32(device, 0x1373f4, 0x00000000u);
	nvkm_wr32(device, 0x132000, 0x98010000u);
	nvkm_wr32(device, 0x132004, 0x00010c01u);
	nvkm_wr32(device, 0x132000, 0x98010001u);
	gp107_flush(device);
	rc2 = gp107_poll_eq_us(device, 0x137390, 0x00000002u, 0x00000002u, 1000);

	/* Unpark mux onto DRAMPLL */
	nvkm_wr32(device, 0x1373f4, 0x00001100u);
	nvkm_wr32(device, 0x1373f4, 0x00001110u);
	nvkm_wr32(device, 0x1373ec, 0x00030000u);
	nvkm_wr32(device, 0x1373f0, 0x00000002u);
	nvkm_wr32(device, 0x1373f4, 0x00001112u);
	nvkm_wr32(device, 0x1373f4, 0x00000012u);

	/* Post-PLL PHY, VREF_RX (0x4d4d -> 0x9a1700..5c), delays & GP107 P0 timings */
	nvkm_wr32(device, 0x9a0808, 0x48080070u);
	nvkm_wr32(device, 0x9a0200, 0x1a8f1000u);
	nvkm_wr32(device, 0x9a0824, 0xf78c8fe5u);
	nvkm_wr32(device, 0x9a0808, 0x4aa80070u);
	nvkm_wr32(device, 0x9a0824, 0xf78c8f85u);
	nvkm_wr32(device, 0x9a1f38, 0x00010000u);
	nvkm_wr32(device, 0x9a1f34, 0x00010000u);
	nvkm_wr32(device, 0x9a0d34, 0x00000000u);
	gp107_flush(device);
	udelay(1);

	nvkm_wr32(device, 0x9a065c, 0x00000022u);
	nvkm_wr32(device, 0x9a060c, 0xfd0020d0u);
	nvkm_wr32(device, 0x9a070c, 0x00004d4du);
	nvkm_wr32(device, 0x9a06a0, 0x03030303u);
	nvkm_wr32(device, 0x9a06a4, 0x03030303u);
	nvkm_wr32(device, 0x9a06a8, 0x03030303u);
	nvkm_wr32(device, 0x9a06ac, 0x03030303u);
	nvkm_wr32(device, 0x9a0ed4, 0x40000000u);
	nvkm_wr32(device, 0x9a0ed4, 0x00000000u);
	gp107_flush(device);
	udelay(1);

	nvkm_wr32(device, 0x900050, 0xff101047u);
	nvkm_wr32(device, 0x904050, 0xff101045u);
	nvkm_wr32(device, 0x9a0400, 0x0000171fu);
	nvkm_wr32(device, 0x9a0410, 0x30018507u);
	nvkm_wr32(device, 0x9a0420, 0x00000143u);
	nvkm_wr32(device, 0x9a0440, 0x22e4ff40u);
	nvkm_wr32(device, 0x9a0444, 0x0466443fu);
	nvkm_wr32(device, 0x9a0468, 0x39c40040u);
	nvkm_wr32(device, 0x9a082c, 0x00050000u);
	nvkm_wr32(device, 0x9a0830, 0x0067a090u);
	nvkm_wr32(device, 0x9a0248, 0x52104426u);
	nvkm_wr32(device, 0x9a0290, 0x1962ae4au);
	nvkm_wr32(device, 0x9a0294, 0x25264294u);
	nvkm_wr32(device, 0x9a0298, 0x881b0b00u);
	nvkm_wr32(device, 0x9a029c, 0x220041f5u);
	nvkm_wr32(device, 0x9a02a0, 0xd5840032u);
	nvkm_wr32(device, 0x9a02a4, 0xa6b270d2u);
	nvkm_wr32(device, 0x9a02a8, 0x0200860fu);
	nvkm_wr32(device, 0x9a02cc, 0x12093900u);
	nvkm_wr32(device, 0x9a0604, 0x00000001u);
	nvkm_wr32(device, 0x9a0614, 0x40044e77u);
	nvkm_wr32(device, 0x9a0610, 0x40044e77u);
	nvkm_wr32(device, 0x100710, 0x802e5c58u);
	nvkm_wr32(device, 0x100714, 0x00001617u);
	nvkm_wr32(device, 0x100778, 0x82000444u);
	nvkm_wr32(device, 0x137270, 0x87100003u);
	nvkm_wr32(device, 0x137474, 0x20200080u);
	nvkm_wr32(device, 0x137478, 0x00101020u);
	nvkm_wr32(device, 0x9a0250, 0x00000123u);
	nvkm_wr32(device, 0x9a024c, 0x46050c85u);
	nvkm_wr32(device, 0x9a1f30, 0x002c1803u);
	nvkm_wr32(device, 0x9a08e0, 0x00000000u);
	nvkm_wr32(device, 0x9a0390, 0x00000000u);
	nvkm_wr32(device, 0x9a0394, 0x00000000u);
	nvkm_wr32(device, 0x9a0b00, 0x22222206u);
	nvkm_wr32(device, 0x9a0090, 0x4000007eu);
	gp107_flush(device);
	udelay(2);

	/* Exit self-refresh & Pass 1 WCK2CK training */
	nvkm_wr32(device, 0x9a0314, 0x00000001u);
	nvkm_wr32(device, 0x9a0310, 0x00000001u);
	nvkm_wr32(device, 0x9a0210, 0x80000000u);
	nvkm_wr32(device, 0x9a0390, 0x00000000u);
	gp107_wr_Q(device, 0xa4010000u);
	gp107_flush(device);
	rc3 = gp107_poll_eq_us(device, 0x900974, 0x0000000fu, 0u, 5000);
	rc4 = gp107_poll_eq_us(device, 0x904974, 0x0000000fu, 0u, 5000);
	udelay(1);

	/* Apply P0 GDDR5 Mode Registers + ZQCAL */
	nvkm_wr32(device, 0x9a0338, 0x00300103u);
	nvkm_wr32(device, 0x9a033c, 0x004007afu);
	nvkm_wr32(device, 0x9a0300, 0x0000077du);
	nvkm_wr32(device, 0x9a0354, 0x00800002u);
	gp107_flush(device);
	udelay(1);
	nvkm_wr32(device, 0x9a0344, 0x00600118u);
	nvkm_wr32(device, 0x9a0348, 0x00700000u);
	nvkm_wr32(device, 0x9a0200, 0x9a8f1000u);
	nvkm_wr32(device, 0x9a0318, 0x00000001u);
	nvkm_wr32(device, 0x9a0200, 0x1a8f1000u);
	gp107_flush(device);
	udelay(1);

	/* Pass 2 RD/WR/VREF per-lane eye training */
	nvkm_wr32(device, 0x9a0978, 0x887e1e0fu);
	gp107_wr_Q(device, 0xa40e0000u);
	gp107_flush(device);
	rc5 = gp107_poll_eq_us(device, 0x900974, 0x00000005u, 0u, 5000);
	rc6 = gp107_poll_eq_us(device, 0x904974, 0x00000005u, 0u, 5000);
	udelay(200);

	nvkm_wr32(device, 0x9a0200, 0x3a8f1000u);
	gp107_wr_Q(device, 0x250c0000u);
	nvkm_wr32(device, 0x9a0800, 0x00000004u);
	nvkm_wr32(device, 0x9a0200, 0x028f1000u);
	gp107_flush(device);

	local_irq_restore(flags);

	clk->cur_mclk_mhz = GP107_MCLK_P0_MHZ;
	nvkm_info(subdev,
		  "MCLK unlocked to 3504 MHz P0 (7008 MT/s, PLL=%d,%d WCK=%d,%d RDWR=%d,%d)\n",
		  rc1, rc2, rc3, rc4, rc5, rc6);
	return (rc1 || rc2 || rc3 || rc4 || rc5 || rc6) ? -EIO : 0;
}

static int
gp107_mclk_apply(struct gp107_clk *clk, u32 target_mhz)
{
	if (!clk->allow_mclk)
		return 0;

	if (target_mhz == GP107_MCLK_P8_MHZ)
		return gp107_mclk_restore_405(clk);
	if (target_mhz == GP107_MCLK_P5_MHZ)
		return gp107_mclk_set_810(clk);
	if (target_mhz == GP107_MCLK_P0_MHZ)
		return gp107_mclk_set_3504(clk);
	return -EINVAL;
}

static void
gp107_clk_therm_watchdog(struct work_struct *work)
{
	struct gp107_clk *clk = container_of(work, struct gp107_clk, therm_work.work);
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	int temp;

	if (!clk->boosted && clk->cur_mclk_mhz == GP107_MCLK_P8_MHZ)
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
	u32 target_mclk_mhz = clk->target_mclk_khz / 1000u;
	int ret, temp, uv;

	gp107_clk_save_defaults(clk);

	if (clk->target_pstate == GP107_PSTATE_P8) {
		cancel_delayed_work(&clk->therm_work);
		gp107_clk_restore_nafll(clk);
		if (clk->cur_mclk_mhz != GP107_MCLK_P8_MHZ)
			(void)gp107_mclk_restore_405(clk);
		nvkm_info(subdev, "restored native P8 (SM=%d MHz, MCLK=%d MHz)\n",
			  gp107_clk_measure_gpc2_khz(device) / 2000,
			  gp107_clk_measure_mclk_khz(device) / 1000);
		return 0;
	}

	if (device->therm) {
		temp = nvkm_therm_temp_get(device->therm);
		if (temp >= GP107_BOOST_ENTRY_MAX_TEMP_C) {
			nvkm_warn(subdev, "refusing boost at %dC (limit %dC)\n",
				  temp, GP107_BOOST_ENTRY_MAX_TEMP_C);
			return -EOVERFLOW;
		}
	}

	/* Drop MCLK first when stepping down (voltage lowers after prog() returns) */
	if (clk->allow_mclk && target_mclk_mhz < clk->cur_mclk_mhz) {
		ret = gp107_mclk_apply(clk, target_mclk_mhz);
		if (ret)
			return ret;
	}

	nvkm_wr32(device, GP107_PTRIM_XBAR_NAFLL_SW_FREQ_REQ, GP107_NAFLL_USE_MIN);
	nvkm_wr32(device, GP107_PTRIM_SYS_NAFLL_SW_FREQ_REQ,  GP107_NAFLL_USE_MIN);
	nvkm_wr32(device, GP107_PTRIM_GPC_NAFLL_SW_FREQ_REQ,  GP107_NAFLL_USE_MIN);
	(void)nvkm_rd32(device, GP107_PTRIM_GPC_NAFLL_SW_FREQ_REQ);
	usleep_range(15000, 20000);
	clk->boosted = true;

	/* Raise MCLK after nvkm_volt has raised NVVDD and fabric is up */
	if (clk->allow_mclk && target_mclk_mhz > clk->cur_mclk_mhz) {
		ret = gp107_mclk_apply(clk, target_mclk_mhz);
		if (ret)
			return ret;
	}

	schedule_delayed_work(&clk->therm_work, msecs_to_jiffies(GP107_THERM_POLL_MS));

	uv = device->volt ? nvkm_volt_get(device->volt) : -ENODEV;
	nvkm_info(subdev, "pstate %02x active (SM=%d MHz, MCLK=%d MHz, NVVDD=%d mV)\n",
		  clk->target_pstate,
		  gp107_clk_measure_gpc2_khz(device) / 2000,
		  gp107_clk_measure_mclk_khz(device) / 1000,
		  uv > 0 ? uv / 1000 : 0);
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

	/* Strict teardown order: watchdog -> NAFLL -> MCLK (volt fini runs after clk) */
	cancel_delayed_work_sync(&clk->therm_work);
	gp107_clk_restore_nafll(clk);
	if (clk->cur_mclk_mhz != GP107_MCLK_P8_MHZ)
		(void)gp107_mclk_restore_405(clk);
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
	bool sor_volt = gp100_volt_sor_ready(device->volt);
	u32 p0_mclk_mhz;
	int ret, arglen;

	clk = kzalloc_obj(*clk);
	if (!clk)
		return -ENOMEM;
	INIT_DELAYED_WORK(&clk->therm_work, gp107_clk_therm_watchdog);
	clk->cur_mclk_mhz = GP107_MCLK_P8_MHZ;
	*pclk = &clk->base;

	ret = nvkm_clk_ctor(&gp107_clk, device, type, inst, true, &clk->base);
	if (ret)
		return ret;

	if (nvkm_boolopt(device->cfgopt, "NvMclk", false)) {
		if (gp107_clk_check_mclk_board(clk) == 0)
			clk->allow_mclk = true;
	}

	/*
	 * Pascal uses VBIOS perf table v5.0 which nvkm_pstate_new() does not
	 * parse; populate verified zero-PMU operating points when empty.
	 */
	if (clk->base.state_nr == 0) {
		ret = gp107_clk_add_pstate(&clk->base, GP107_PSTATE_P8, 0,
					   653, GP107_MCLK_P8_MHZ,
					   NVKM_PCIE_SPEED_2_5);
		if (ret)
			return ret;

		ret = gp107_clk_add_pstate(&clk->base, GP107_PSTATE_SAFE_NAFLL, 0,
					   1238, GP107_MCLK_P8_MHZ,
					   NVKM_PCIE_SPEED_8_0);
		if (ret)
			return ret;

		if (clk->allow_mclk) {
			ret = gp107_clk_add_pstate(&clk->base, GP107_PSTATE_MCLK_810, 0,
						   1238, GP107_MCLK_P5_MHZ,
						   NVKM_PCIE_SPEED_8_0);
			if (ret)
				return ret;
		}

		if (sor_volt) {
			p0_mclk_mhz = clk->allow_mclk ? GP107_MCLK_P0_MHZ :
							GP107_MCLK_P8_MHZ;
			ret = gp107_clk_add_pstate(&clk->base, GP107_PSTATE_P0, 1,
						   1784, p0_mclk_mhz,
						   NVKM_PCIE_SPEED_8_0);
			if (ret)
				return ret;

			if (clk->base.boost_mode >= NVKM_CLK_BOOST_FULL) {
				ret = gp107_clk_add_pstate(&clk->base, GP107_PSTATE_OC, 2,
							   1810, p0_mclk_mhz,
							   NVKM_PCIE_SPEED_8_0);
				if (ret)
					return ret;
			}
		}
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
