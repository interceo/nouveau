/*
 * Copyright 2015 Red Hat Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors: Ben Skeggs <bskeggs@redhat.com>
 */
#include "priv.h"

#include <linux/delay.h>

static void
gp100_pci_msi_rearm(struct nvkm_pci *pci)
{
	nvkm_pci_wr32(pci, 0x0704, 0x00000000);
}

static int
gp100_pcie_version_supported(struct nvkm_pci *pci)
{
	u32 cap = nvkm_rd32(pci->subdev.device, 0x08c1c0);

	if ((cap & 0xffff0000) == 0xbadf0000)
		return 1;
	return (cap & 0x4) ? 2 : 1;
}

static int
gp100_pcie_version(struct nvkm_pci *pci)
{
	return gp100_pcie_version_supported(pci);
}

static void
gp100_pcie_set_version(struct nvkm_pci *pci, u8 ver)
{
	/* Pascal XP link speed control does not require PTOP version toggle. */
}

static enum nvkm_pcie_speed
gp100_pcie_max_speed(struct nvkm_pci *pci)
{
	u32 max_speed = nvkm_rd32(pci->subdev.device, 0x08c1c0) & 0x300000;

	switch (max_speed) {
	case 0x000000:
		return NVKM_PCIE_SPEED_8_0;
	case 0x100000:
		return NVKM_PCIE_SPEED_5_0;
	case 0x200000:
	default:
		return NVKM_PCIE_SPEED_2_5;
	}
}

static void
gp100_pcie_set_cap_speed(struct nvkm_pci *pci, enum nvkm_pcie_speed speed)
{
	struct nvkm_device *device = pci->subdev.device;
	u32 cap_val;

	switch (speed) {
	case NVKM_PCIE_SPEED_8_0:
		cap_val = 0x30000;
		break;
	case NVKM_PCIE_SPEED_5_0:
		cap_val = 0x20000;
		break;
	case NVKM_PCIE_SPEED_2_5:
	default:
		cap_val = 0x10000;
		break;
	}

	nvkm_mask(device, 0x08c1c0, 0x30000, cap_val);
}

static int
gp100_pcie_init(struct nvkm_pci *pci)
{
	enum nvkm_pcie_speed max_speed = gp100_pcie_max_speed(pci);

	if (gp100_pcie_version(pci) < 2)
		return 0;

	gp100_pcie_set_cap_speed(pci, max_speed);
	return 0;
}

static int
gp100_pcie_set_link(struct nvkm_pci *pci, enum nvkm_pcie_speed speed, u8 width)
{
	struct nvkm_device *device = pci->subdev.device;
	u32 mask_value;
	int i;

	switch (speed) {
	case NVKM_PCIE_SPEED_8_0:
		mask_value = 0x00000;
		break;
	case NVKM_PCIE_SPEED_5_0:
		mask_value = 0x40000;
		break;
	case NVKM_PCIE_SPEED_2_5:
	default:
		mask_value = 0x80000;
		break;
	}

	nvkm_mask(device, 0x08c040, 0xc0000, mask_value);
	nvkm_mask(device, 0x08c040, 0x1, 0x1);

	for (i = 0; i < 50; i++) {
		if (g84_pcie_cur_speed(pci) == speed)
			return 0;
		usleep_range(1000, 2000);
	}

	return 0;
}

static const struct nvkm_pci_func
gp100_pascal_pci_func = {
	.cfg = { .addr = 0x088000, .size = 0x1000 },
	.msi_rearm = gp100_pci_msi_rearm,
	.pcie.init = gp100_pcie_init,
	.pcie.set_link = gp100_pcie_set_link,
	.pcie.max_speed = gp100_pcie_max_speed,
	.pcie.cur_speed = g84_pcie_cur_speed,
	.pcie.set_version = gp100_pcie_set_version,
	.pcie.version = gp100_pcie_version,
	.pcie.version_supported = gp100_pcie_version_supported,
};

static const struct nvkm_pci_func
gp100_pci_func = {
	.cfg = { .addr = 0x088000, .size = 0x1000 },
	.msi_rearm = gp100_pci_msi_rearm,
};

int
gp100_pci_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
	      struct nvkm_pci **ppci)
{
	if (device->card_type == GP100)
		return nvkm_pci_new_(&gp100_pascal_pci_func, device, type, inst, ppci);
	return nvkm_pci_new_(&gp100_pci_func, device, type, inst, ppci);
}
