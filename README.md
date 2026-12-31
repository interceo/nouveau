# Nouveau Fork — Zero-PMU Pascal (GP107) Reclocking

Upstream-structured fork of Linux `drivers/gpu/drm/nouveau` (based on Linux `v7.5-rc1`, `f69035c81`) implementing **zero-PMU reclocking, VBIOS-calibrated `hwmon` voltage telemetry, `gpu_busy_percent` utilization, PCIe Gen3, NAFLL core scaling, and full GDDR5 7008 MT/s MCLK switching** on NVIDIA Pascal (`GP107` / GTX 1050) without signed NVIDIA PMU RTOS firmware.

All kernel changes are organized as five clean, `checkpatch.pl`-clean (0 errors, 0 code warnings) upstream commits under `drivers/gpu/drm/nouveau/` with pre-generated RFC patches in [`patches/`](patches/).

## Live VM Desktop Proof (`nvtop 4.1.0` + `sensors` + `pstate` + `glmark2-drm` on GTX 1050)

### Before — P8 Baseline (`08`: `654 MHz` GPU / `403 MHz` MEM / `775 mV` / `PCIe GEN 1@16x` → `glmark2 Score: 207`)
![P8 Baseline on GTX 1050](docs/screenshots/shot_p8_baseline.png)

### After — Full P0 Unlocked (`00`: `1784 MHz` GPU / `3496 MHz` MEM / `1.05 V` / `PCIe GEN 3@16x` → `glmark2 Score: 1974`, **9.54×**)
![Full P0 Unlocked on GTX 1050](docs/screenshots/shot_p0_unlocked.png)

### Max Boost — `0f` (`1810 MHz` GPU / `3496 MHz` MEM / `1.07 V` HW VF LUT / `PCIe GEN 3@16x` → `glmark2 Score: 1976`, **9.55×**)
![Max Boost on GTX 1050](docs/screenshots/shot_0f_boost.png)

## Patch Architecture (5 Clean Upstream Commits)

1. **Patch 1 — Pascal PCIe Gen3 Link Speed Switching** (`nvkm/subdev/pci/gp100.c`)
   - Enables CPU-driven PCIe Gen1 (2.5 GT/s) ↔ Gen3 (8.0 GT/s) retraining via `0x08c1c0` / `0x08c040` on `GP100`-family cards while preserving `LnkCap` and leaving Volta/Turing/Ampere+ untouched.
2. **Patch 2 — Pascal VBIOS PWM Voltage Subdev (`gp100_volt`) & `hwmon` Telemetry** (`nvkm/subdev/volt/gp100.c`, wired on `GP102..GP108`)
   - Parses the Pascal VBIOS `BIT 'P'` Voltage Device Table v1.0 (`offset +0x6c`, PWM entry type `0x02`) dynamically — zero hardcoded voltage constants.
   - Exposes live `GPU core` voltage via `nvkm_volt_get()` → `nouveau_hwmon` (`sensors` / `in0_input`, `in0_min`, `in0_max`) by default in read-only mode.
   - Behind explicit `NvVoltSor=1` opt-in: verifies `GPIO[0]` is natively `VID0_PWM (0x5d)`, selects an unused `PDISP` `SOR` PWM generator (backlight off), matches native switching frequency (`period = VID0_period / 4` at 27 MHz → `675 kHz`), performs a bumpless handoff and smooth `<= 2 tick / 5 ms` ramp, enforces `< 75°C` entry guard, and restores native `VID0_PWM` in `fini()`.
3. **Patch 3 — GP107 Zero-PMU NAFLL Core Control & Thermal Watchdog** (`nvkm/subdev/clk/gp107.c`)
   - Measures live `GPC2CLK` (`0x132a74/78` vs `PTIMER`) and `DRAMCLK` (`0x132128/2c`) exposed via `/sys/kernel/debug/dri/<N>/pstate`.
   - Default safe state `05`: programs `GPC` (`0x132a58`), `XBAR` (`0x136458`), and `SYS` (`0x136e58`) NAFLLs to hardware VF LUT `USE_MIN` (`0x10200905`) + PCIe Gen3, letting the on-die ADC/VF LUT boost core clocks safely within stock P8 NVVDD with hardware droop protection active.
   - Includes a 2s periodic thermal safety watchdog that automatically steps back to P8 (`0x08`) if die temperature reaches `83°C`.
4. **Patch 4 — GP107 Opt-In P0/Max-Boost States & GDDR5 MCLK Reclocking** (`nvkm/subdev/clk/gp107.c`, `gp107_mclk_patram.h`)
   - Delegates all voltage transitions to `gp100_volt` through standard `nvkm_cstate_prog()` ordering (raise NVVDD before clocks; drop clocks and MCLK before lowering NVVDD).
   - Uses hardware VF LUT `USE_MIN` across **all** boosted states (`05`, `04`, `00` @ `1050 mV`, `0f` @ `1075 mV` when `NvBoost=2`), keeping on-die droop protection active for 3D stability.
   - Behind explicit `NvMclk=1` opt-in on verified GP107 2048 MiB GDDR5 strap 6 boards: unlocks `810 MHz` (`04`, stock NVVDD) and full `3504 MHz / 7008 MT/s` (`00` / `0f`) using the 1,504-entry hardware training PATRAM, saved/restored board memory GPIOs (`0x00d628/30/38`), `REFMPLL` + `DRAMPLL`, `VREF_RX`, and two-pass `WCK2CK` + `RD/WR/VREF` training inside an IRQ-disabled self-refresh window.
5. **Patch 5 — Pascal `gpu_busy_percent` Sysfs Telemetry** (`nouveau_hwmon.c`)
   - Exposes wake-free `/sys/bus/pci/devices/<bdf>/gpu_busy_percent` by sampling hardware `NV_PGRAPH_STATUS (0x400700)` over a 5 ms window (returning `0` without waking runtime-suspended GPUs), lighting up live GPU utilization curves in `nvtop` alongside `pstate` clocks, VRAM usage, PCIe link speed, and `hwmon` temperature/voltage.

## Live-Silicon Benchmarks (GTX 1050 GP107-A1, Mesa 22.3.6 `nvc0` / `NV137`)

### Real 3D OpenGL — `glmark2-drm` (`1280×720`, off-screen on `/dev/dri/card0` = `NV137`)

| P-state | Mode | Live SM (`nvtop`) | Live MCLK (`nvtop`) | PCIe Link | `sensors` NVVDD | `shading` | `jellyfish` | `refract` | `terrain` | **`glmark2 Score`** |
|---|---|---:|---:|---|---:|---:|---:|---:|---:|---:|
| `08` | Boot P8 (stock `nouveau`) | 654 MHz | 403 MHz | `GEN 1@16x` | 775 mV | 466 FPS | 282 FPS | 43 FPS | 41 FPS | **207** |
| `05` | Safe NAFLL (default) | 1238 MHz | 403 MHz | **`GEN 3@16x`** | 775 mV | 445 FPS | 288 FPS | 44 FPS | 41 FPS | **203** |
| `04` | `NvMclk=1` (stock NVVDD) | 1238 MHz | **807 MHz** | **`GEN 3@16x`** | 775 mV | 910 FPS | 585 FPS | 88 FPS | 82 FPS | **415** (`2.00×`) |
| `00` | **`NvVoltSor=1,NvMclk=1` (Full P0)** | **1784 MHz** | **3496 MHz** | **`GEN 3@16x`** | **1.05 V** (`SOR0`) | **4474 FPS** | **2714 FPS** | **429 FPS** | **285 FPS** | **1974** (**`9.54×`**) |
| `0f` | **`+NvBoost=2` (Max VF LUT)** | **1810 MHz** | **3496 MHz** | **`GEN 3@16x`** | **1.07 V** (`SOR0`) | **4420 FPS** | **2770 FPS** | **425 FPS** | **296 FPS** | **1976** (**`9.55×`**) |

### Headless Shader ALU & VRAM Texture Bandwidth (GBM + EGL + GLES 3.0, bit-exact pixel checksum)

| P-state | Mode | Live SM | Live MCLK | Mesa ALU (`1024²`) | Mesa VRAM Tex (`2048²`) |
|---|---|---:|---:|---:|---:|
| Stock `nouveau` | Boot P8 (`pstate` `-ENODEV`) | ~653 MHz | 403 MHz | 52.0 FPS | 8.04 GB/s |
| `05` | Safe NAFLL `USE_MIN` (default) | 1238 MHz | 403 MHz | **99.5 FPS** (`1.91×`) | 8.02 GB/s |
| `04` | `NvMclk=1` (stock NVVDD) | 1238 MHz | 807 MHz | **99.5 FPS** (`1.91×`) | **16.60 GB/s** (`2.06×`) |
| `00` | **`NvVoltSor=1,NvMclk=1` (Full P0)** | **1784 MHz** | **3497 MHz** | **143.5 FPS** (`2.76×`) | **76.49 GB/s** (**`9.51×`**) |

## Usage

### Safe Default Mode (Zero Voltage / Zero MCLK Modification)
```sh
modprobe nouveau
sensors nouveau-pci-*                      # live VBIOS-calibrated NVVDD + temp1
cat /sys/kernel/debug/dri/0/pstate
echo 05 > /sys/kernel/debug/dri/0/pstate   # ~1238 MHz SM + PCIe Gen3 @ stock P8 NVVDD
```

### Full P0 & Max Boost Opt-In (GP107 2048 MiB GDDR5 Strap 6)
```sh
modprobe nouveau runpm=0 config=NvVoltSor=1,NvMclk=1,NvBoost=2
echo 00 > /sys/kernel/debug/dri/0/pstate   # Full P0: ~1784 MHz SM, 3504 MHz MCLK, 1.05 V
echo 0f > /sys/kernel/debug/dri/0/pstate   # Max Boost: ~1810 MHz SM, 3504 MHz MCLK, 1.07 V
echo 08 > /sys/kernel/debug/dri/0/pstate   # Clean restore to P8 (405 MHz + native VID0_PWM)
```

Or enable automatically at module load time:
```sh
modprobe nouveau runpm=0 config=NvVoltSor=1,NvMclk=1,NvClkMode=0x00
```

## Upstream RFC Patches

Apply directly onto mainline `torvalds/linux`:
```sh
git am patches/000[1-5]-*.patch
```

## Safety & Current Scope

- **Hardware tested:** Gigabyte GeForce GTX 1050 2GB (`GP107-A1`, `10de:1c81`, GDDR5 strap 6).
- **Dynamic calibration & guards:** `gp100_volt` reads PWM base/span/frequency directly from VBIOS `BIT 'P' + 0x6c` and refuses `NvVoltSor=1` on I2C VRMs, non-`0x5d` `GPIO[0]`, or when no unused `SOR` PWM is available. `NvMclk=1` refuses non-strap-6 / non-2048 MiB boards.
- **Thermal & teardown protection:** Boost entry is blocked at `>= 75°C`, a 2s watchdog auto-steps down to P8 at `>= 83°C`, and `fini()` unconditionally restores P8 clocks, `405 MHz` MCLK, saved board memory GPIOs, and native `VID0_PWM` ownership.
- **Open RFC items:** Active high-refresh KMS scanout synchronization (vblank / `FB_PAUSE`) during MCLK transitions and generic Pascal VBIOS v5.0 RAMMAP parsing for additional GP10x boards/straps.
