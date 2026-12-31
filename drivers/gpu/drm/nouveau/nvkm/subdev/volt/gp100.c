// SPDX-License-Identifier: MIT
/*
 * Pascal (GP100-family) PWM VRM voltage telemetry and opt-in SOR PWM control.
 *
 * Parses the Pascal VBIOS BIT 'P' Voltage Device Table v1.0 (offset +0x6c,
 * entry type 0x02 PWM) to obtain the factory NVVDD rail calibration (base_uv,
 * span_uv, min_uv, max_uv, pwm_freq_hz) and expose live NVVDD telemetry via
 * nvkm_volt_get() / hwmon in0_input.
 *
 * Because NV_THERM_VID0_PWM (0x020340/0x020344) is write-protected by PLM to
 * the PMU falcon on Pascal, voltage scaling requires explicit opt-in via
 * nouveau.config=NvVoltSor=1. When enabled and hardware safety checks pass
 * (GPIO[0] natively on VID0_PWM SEL 0x5d, VID0_PWM period divisible by 4, and
 * an unused PDISP SOR PWM generator with backlight disabled), gp100_volt
 * performs a bumpless handoff onto the SOR PWM at the exact native switching
 * frequency (27 MHz / (VID0_period / 4)) and ramps smoothly in <= 2 tick /
 * 5 ms steps. Native VID0_PWM ownership is always restored on P8 and fini().
 */
#include "priv.h"

#include <linux/delay.h>

#include <core/option.h>
#include <subdev/bios.h>
#include <subdev/bios/bit.h>
#include <subdev/therm.h>

#define GP100_PMGR_GPIO_OUTPUT_CNTL_TRIGGER	0x00d604
#define GP100_PMGR_GPIO_OUTPUT_CNTL(i)		(0x00d610 + (i) * 4)
#define GP100_PMGR_GPIO_SEL_VID0_PWM		0x5du
#define GP100_PMGR_GPIO_SEL_SOR_PWM(s)		(0x80u + (s))

#define GP100_THERM_VID0_PWM_0			0x020340
#define GP100_THERM_VID0_PWM_1			0x020344

#define GP100_PDISP_SOR_PRESENCE		0x612004
#define GP100_PDISP_SOR_PWM_DIV(s)		(0x61c080 + (s) * 0x800)
#define GP100_PDISP_SOR_PWM_CTL(s)		(0x61c084 + (s) * 0x800)
#define GP100_SOR_PWM_CTL_ENABLE		0xc0000000u

#define GP100_VDEV_BIT_P_OFFSET			0x6cu
#define GP100_VDEV_TYPE_PWM			0x02u

#define GP100_VOLT_SAFE_MIN_UV			750000u
#define GP100_VOLT_P0_UV			1050000u
#define GP100_VOLT_SAFE_MAX_UV			1075000u
#define GP100_VOLT_MAX_TEMP_C			75

#define gp100_volt(p) container_of((p), struct gp100_volt, base)

struct gp100_volt {
	struct nvkm_volt base;

	u32 base_uv;
	u32 span_uv;
	u32 pwm_freq_hz;

	bool sor_enabled;
	bool sor_active;
	int  sor_idx;
	u32  sor_period;
	u32  sor_handoff_duty;
	u32  cur_sor_duty;

	u32  orig_gpio0;
	u32  orig_sor_div;
	u32  orig_sor_ctl;
};

static int
gp100_volt_parse_vdev(struct nvkm_bios *bios, struct gp100_volt *volt)
{
	struct bit_entry bit_P;
	u32 tbl, entry, base_uv, span_uv, min_uv, max_uv, freq_hz;
	u8 ver, hdr, esz, cnt, i;

	if (!bios || bit_entry(bios, 'P', &bit_P))
		return -ENOENT;
	if (bit_P.version != 2 || bit_P.length < GP100_VDEV_BIT_P_OFFSET + 4)
		return -ENOENT;

	tbl = nvbios_rd32(bios, bit_P.offset + GP100_VDEV_BIT_P_OFFSET);
	if (!tbl)
		return -ENOENT;

	ver = nvbios_rd08(bios, tbl + 0);
	hdr = nvbios_rd08(bios, tbl + 1);
	esz = nvbios_rd08(bios, tbl + 2);
	cnt = nvbios_rd08(bios, tbl + 3);
	if (ver != 0x10 || esz < 0x18 || !cnt)
		return -EINVAL;

	for (i = 0; i < cnt; i++) {
		entry = tbl + hdr + (u32)i * esz;
		if (nvbios_rd08(bios, entry + 0x00) != GP100_VDEV_TYPE_PWM)
			continue;

		freq_hz = nvbios_rd32(bios, entry + 0x04) & 0x00ffffffu;
		min_uv  = nvbios_rd32(bios, entry + 0x08);
		max_uv  = nvbios_rd32(bios, entry + 0x0c);
		base_uv = nvbios_rd32(bios, entry + 0x10) & 0x00ffffffu;
		span_uv = nvbios_rd32(bios, entry + 0x14);

		if (base_uv < 100000u || base_uv > 800000u ||
		    span_uv < 300000u || span_uv > 1500000u)
			continue;

		volt->pwm_freq_hz = freq_hz;
		volt->base_uv     = base_uv;
		volt->span_uv     = span_uv;
		volt->base.min_uv = max(min_uv, GP100_VOLT_SAFE_MIN_UV);
		volt->base.max_uv = min(max_uv, GP100_VOLT_SAFE_MAX_UV);
		return 0;
	}

	return -ENODEV;
}

static int
gp100_volt_get(struct nvkm_volt *base)
{
	struct gp100_volt *volt = gp100_volt(base);
	struct nvkm_device *device = base->subdev.device;
	u32 period, duty;

	if (volt->sor_active && volt->sor_idx >= 0 && volt->sor_period) {
		period = volt->sor_period;
		duty   = volt->cur_sor_duty;
	} else {
		period = nvkm_rd32(device, GP100_THERM_VID0_PWM_0) & 0x0000ffffu;
		duty   = nvkm_rd32(device, GP100_THERM_VID0_PWM_1) & 0x0000ffffu;
	}

	if (!period || period > 4096u || duty > period)
		return -EINVAL;

	return (int)(volt->base_uv +
		     DIV_ROUND_CLOSEST_ULL((u64)duty * volt->span_uv, period));
}

static u32
gp100_volt_uv_to_sor_duty(struct gp100_volt *volt, u32 uv)
{
	u32 min_uv = max(volt->base.min_uv, GP100_VOLT_SAFE_MIN_UV);
	u32 max_uv = min(volt->base.max_uv, GP100_VOLT_SAFE_MAX_UV);
	u32 duty, min_duty, max_duty;

	uv = clamp_t(u32, uv, min_uv, max_uv);
	duty = DIV_ROUND_CLOSEST_ULL((u64)(uv - volt->base_uv) * volt->sor_period,
				     volt->span_uv);
	min_duty = DIV_ROUND_UP_ULL((u64)(min_uv - volt->base_uv) * volt->sor_period,
				    volt->span_uv);
	max_duty = div_u64((u64)(max_uv - volt->base_uv) * volt->sor_period,
			   volt->span_uv);

	return clamp_t(u32, duty, min_duty, max_duty);
}

static void
gp100_volt_ramp_sor_duty(struct gp100_volt *volt, u32 target_duty)
{
	struct nvkm_device *device = volt->base.subdev.device;
	u32 cur = volt->cur_sor_duty;

	while (cur != target_duty) {
		if (cur < target_duty)
			cur = min_t(u32, cur + 2u, target_duty);
		else
			cur = (cur > target_duty + 2u) ? (cur - 2u) : target_duty;

		nvkm_wr32(device, GP100_PDISP_SOR_PWM_CTL(volt->sor_idx),
			  GP100_SOR_PWM_CTL_ENABLE | cur);
		(void)nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(volt->sor_idx));
		usleep_range(5000, 6000);
	}

	volt->cur_sor_duty = target_duty;
}

static int
gp100_volt_set_sor(struct gp100_volt *volt, u32 target_uv)
{
	struct nvkm_subdev *subdev = &volt->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 target_duty;
	int temp;

	if (!volt->sor_enabled || volt->sor_idx < 0)
		return -EOPNOTSUPP;

	if (device->therm) {
		temp = nvkm_therm_temp_get(device->therm);
		if (temp >= GP100_VOLT_MAX_TEMP_C) {
			nvkm_warn(subdev, "refusing voltage raise at %dC (limit %dC)\n",
				  temp, GP100_VOLT_MAX_TEMP_C);
			return -EOVERFLOW;
		}
	}

	if (!volt->sor_active) {
		volt->orig_gpio0   = nvkm_rd32(device, GP100_PMGR_GPIO_OUTPUT_CNTL(0));
		volt->orig_sor_div = nvkm_rd32(device, GP100_PDISP_SOR_PWM_DIV(volt->sor_idx));
		volt->orig_sor_ctl = nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(volt->sor_idx));

		if ((volt->orig_gpio0 & 0xffu) != GP100_PMGR_GPIO_SEL_VID0_PWM)
			return -EOPNOTSUPP;

		nvkm_wr32(device, GP100_PDISP_SOR_PWM_DIV(volt->sor_idx),
			  volt->sor_period);
		nvkm_wr32(device, GP100_PDISP_SOR_PWM_CTL(volt->sor_idx),
			  GP100_SOR_PWM_CTL_ENABLE | volt->sor_handoff_duty);
		(void)nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(volt->sor_idx));
		usleep_range(5000, 6000);

		nvkm_wr32(device, GP100_PMGR_GPIO_OUTPUT_CNTL(0),
			  (volt->orig_gpio0 & ~0xffu) |
			  GP100_PMGR_GPIO_SEL_SOR_PWM(volt->sor_idx));
		nvkm_wr32(device, GP100_PMGR_GPIO_OUTPUT_CNTL_TRIGGER, 1u);
		(void)nvkm_rd32(device, GP100_PMGR_GPIO_OUTPUT_CNTL(0));
		usleep_range(5000, 6000);

		volt->sor_active   = true;
		volt->cur_sor_duty = volt->sor_handoff_duty;
	}

	target_duty = gp100_volt_uv_to_sor_duty(volt, target_uv);
	gp100_volt_ramp_sor_duty(volt, target_duty);
	usleep_range(8000, 10000);
	return 0;
}

static void
gp100_volt_release_sor(struct gp100_volt *volt)
{
	struct nvkm_device *device = volt->base.subdev.device;

	if (!volt->sor_active)
		return;

	gp100_volt_ramp_sor_duty(volt, volt->sor_handoff_duty);

	nvkm_wr32(device, GP100_PMGR_GPIO_OUTPUT_CNTL(0), volt->orig_gpio0);
	nvkm_wr32(device, GP100_PMGR_GPIO_OUTPUT_CNTL_TRIGGER, 1u);
	(void)nvkm_rd32(device, GP100_PMGR_GPIO_OUTPUT_CNTL(0));
	usleep_range(10000, 12000);

	nvkm_wr32(device, GP100_PDISP_SOR_PWM_DIV(volt->sor_idx), volt->orig_sor_div);
	nvkm_wr32(device, GP100_PDISP_SOR_PWM_CTL(volt->sor_idx), volt->orig_sor_ctl);
	(void)nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(volt->sor_idx));

	volt->sor_active   = false;
	volt->cur_sor_duty = 0;
}

static int
gp100_volt_set(struct nvkm_volt *base, u32 uv)
{
	struct gp100_volt *volt = gp100_volt(base);

	if (uv == 0) {
		gp100_volt_release_sor(volt);
		return 0;
	}

	return gp100_volt_set_sor(volt, uv);
}

static int
gp100_volt_set_id(struct nvkm_volt *base, u8 id, int condition)
{
	struct gp100_volt *volt = gp100_volt(base);
	u32 target_uv;
	int cur;

	if (id == 0) {
		if (condition <= 0 && volt->sor_active)
			gp100_volt_release_sor(volt);
		return 0;
	}

	if (id == 1)
		target_uv = GP100_VOLT_P0_UV;
	else if (id == 2)
		target_uv = GP100_VOLT_SAFE_MAX_UV;
	else
		return -EINVAL;

	cur = gp100_volt_get(base);
	if (!condition || cur < 0 ||
	    (condition > 0 && (u32)cur < target_uv) ||
	    (condition < 0 && (u32)cur > target_uv))
		return gp100_volt_set_sor(volt, target_uv);

	return 0;
}

static void
gp100_volt_fini(struct nvkm_volt *base)
{
	struct gp100_volt *volt = gp100_volt(base);

	gp100_volt_release_sor(volt);
}

static int
gp100_volt_probe_sor(struct gp100_volt *volt)
{
	struct nvkm_subdev *subdev = &volt->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 gpio0, vid_period, vid_duty, sor_mask;
	int sor;

	gpio0 = nvkm_rd32(device, GP100_PMGR_GPIO_OUTPUT_CNTL(0));
	if ((gpio0 & 0xffu) != GP100_PMGR_GPIO_SEL_VID0_PWM) {
		nvkm_warn(subdev, "NvVoltSor: GPIO[0] is not VID0_PWM (0x%08x)\n", gpio0);
		return -EOPNOTSUPP;
	}

	vid_period = nvkm_rd32(device, GP100_THERM_VID0_PWM_0) & 0x0000ffffu;
	vid_duty   = nvkm_rd32(device, GP100_THERM_VID0_PWM_1) & 0x0000ffffu;
	if (!vid_period || (vid_period % 4u) != 0 ||
	    vid_period / 4u < 16u || vid_period / 4u > 255u ||
	    vid_duty > vid_period) {
		nvkm_warn(subdev, "NvVoltSor: incompatible VID0_PWM period=%u duty=%u\n",
			  vid_period, vid_duty);
		return -EOPNOTSUPP;
	}

	sor_mask = nvkm_rd32(device, GP100_PDISP_SOR_PRESENCE);
	if ((sor_mask & 0xffff0000u) == 0xbadf0000u)
		return -ENODEV;

	for (sor = 0; sor < 4; sor++) {
		u32 ctl;

		if (!(sor_mask & BIT(8 + sor)))
			continue;
		ctl = nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(sor));
		if ((ctl & 0xffff0000u) == 0xbadf0000u || (ctl & BIT(31)))
			continue;

		volt->sor_idx          = sor;
		volt->sor_period       = vid_period / 4u;
		volt->sor_handoff_duty = DIV_ROUND_CLOSEST(vid_duty, 4u);
		if (volt->sor_handoff_duty < 1)
			volt->sor_handoff_duty = 1;
		volt->sor_enabled      = true;

		nvkm_info(subdev,
			  "NvVoltSor: SOR%d PWM ready (period=%u, handoff=%u, VBIOS %u+%u mV @ %u kHz)\n",
			  sor, volt->sor_period, volt->sor_handoff_duty,
			  volt->base_uv / 1000u, volt->span_uv / 1000u,
			  volt->pwm_freq_hz / 1000u);
		return 0;
	}

	nvkm_warn(subdev, "NvVoltSor: no unused SOR PWM available (0x%08x)\n", sor_mask);
	return -EBUSY;
}

static const struct nvkm_volt_func
gp100_volt_ro_func = {
	.volt_get = gp100_volt_get,
};

static const struct nvkm_volt_func
gp100_volt_sor_func = {
	.fini     = gp100_volt_fini,
	.volt_get = gp100_volt_get,
	.volt_set = gp100_volt_set,
	.set_id   = gp100_volt_set_id,
};

bool
gp100_volt_sor_ready(struct nvkm_volt *base)
{
	if (!base || base->func != &gp100_volt_sor_func)
		return false;
	return gp100_volt(base)->sor_enabled;
}

int
gp100_volt_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
	       struct nvkm_volt **pvolt)
{
	struct gp100_volt *volt;
	int ret;

	volt = kzalloc_obj(*volt);
	if (!volt)
		return -ENOMEM;
	volt->sor_idx = -1;

	ret = gp100_volt_parse_vdev(device->bios, volt);
	if (ret) {
		kfree(volt);
		return -ENODEV;
	}

	nvkm_volt_ctor(&gp100_volt_ro_func, device, type, inst, &volt->base);
	*pvolt = &volt->base;

	if (nvkm_boolopt(device->cfgopt, "NvVoltSor", false)) {
		if (gp100_volt_probe_sor(volt) == 0)
			volt->base.func = &gp100_volt_sor_func;
	}

	nvkm_info(&volt->base.subdev,
		  "VBIOS PWM VRM (%u+%u mV @ %u kHz), live NVVDD=%d mV%s\n",
		  volt->base_uv / 1000u, volt->span_uv / 1000u,
		  volt->pwm_freq_hz / 1000u,
		  gp100_volt_get(&volt->base) / 1000,
		  volt->sor_enabled ? " [SOR PWM opt-in]" : " [read-only]");
	return 0;
}
