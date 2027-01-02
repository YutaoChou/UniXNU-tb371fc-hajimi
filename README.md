# UniXNU on the Lenovo Xiaoxin Pad Pro 12.7 (TB371FC)

[中文说明](README.zh-CN.md)

UniXNU Format 2 device repository for the **Lenovo Xiaoxin Pad Pro 12.7 (2023)
(`TB371FC`, codename `spinel`, Snapdragon 870 / SM8250-AC, 8 GB + 128 GB,
2944×1840 BOE IPS panel)** running **iPadOS 17.7.11 (`21H461`)** as the only
operating system on the tablet.

This fork carries the board work done since 2026-12 on top of two upstreams:
the first TB371FC bring-up ([moluanshanhe/UniXNU-tb371fc-hajimi](https://github.com/moluanshanhe/UniXNU-tb371fc-hajimi))
and the Xiaoxin Pad Pro 2021 port it was derived from
([Denis0x00/UniXNU-j716f](https://github.com/Denis0x00/UniXNU-j716f), same SoC).
The kernel, UEFI and GPU userland come from the upstream projects:

- Core build system & drivers: [UniXNU/UniXNU](https://github.com/UniXNU/UniXNU), pinned at `13774047`
  (GopFramebuffer submodule `96c18349`)
- Board UEFI firmware: [Denis0x00/uefi-j716f](https://github.com/Denis0x00/uefi-j716f), pinned at `414ff3f`,
  plus [`patches/uefi-tb371fc/tb371fc-2944x1840.patch`](patches/uefi-tb371fc/tb371fc-2944x1840.patch)
  for this panel's display mode

Everything below was measured on real hardware unless marked otherwise. Last
updated: 2027-01-02.

## Status

| Subsystem | State | Notes |
| --- | --- | --- |
| Boot chain ABL → UEFI menu → DarwinBoot → XNU | works | Menu: short press power = confirm, hold ≥ 0.7 s = cancel; default entry boots after 10 s |
| Desktop (SpringBoard), full panel | works | 2944×1840 px, `offline-legacy-unit-scale=2` → 1472×920 pt |
| GPU rendering, Adreno 650 (Turnip + metal2vulkan, direct scanout) | works | 91–94 swaps/s while scrolling; the panel scans at 120 Hz, the compositor does not reach it |
| Touch (Novatek NT36532, SPI) | works | 240 Hz coalescing (`touch-rate`); input latency is still noticeable |
| Brightness (2× KTZ8866) | works | `tb371-backlight=1`, Control Center slider verified |
| Wi-Fi (QCA6390, ath12k) | works | supplicant must be built against the same kernel-module revision as the kernel |
| Speakers (4× TFA9894 over aDSP) | works | ShengAudio HAL, `tb371-audio=2 tb371-audio-hal=1` |
| Battery gauge (MM8013) | works | `j716f-battery=3` |
| USB debug console (CDC-ACM) | works | `scripts/j716f-usb-debug.py` |
| Bluetooth (QCA6390) | experimental | runtime exists, not accepted for daily use |
| AppSync | experimental | separate menu entry |
| Lock-screen / home-screen layout | broken | date overlaps the clock on the lock screen; large widgets overlap on the home screen (no iPad has a 1472×920 pt class) |
| Boot logo | cosmetic bug | white Apple logo is stretched ~1.6× horizontally |
| Rotation | not supported | fixed landscape semantics; no sensor source, no 90°/270° Metal transform |
| Sleep / wake | unreliable | waking may produce no frames |
| Persistent Data | not enabled | Data is volatile RAM (1 GiB, no swap); switching the system language to Chinese freezes |
| Camera, sensors, keyboard cover, stylus | missing | no drivers |
| 90 / 120 Hz refresh | not reached | the panel scans at 120 Hz; the remaining cost is in the present pipeline (compositor wait 18–31 ms per frame), not in rendering |

### Boot arguments that are known to break this device

| Argument | Effect |
| --- | --- |
| `gpu-import-rw-coherent=1` | compositor stops presenting (black screen after a swipe) |
| `lite=1`, `lite=2` | compositor stops presenting |
| `cpufreq=4` | touch feels less responsive |
| `fb-width=…` with any width other than 2944 | garbled picture (height-only letterbox is fine) |
| `fb-render-width` / `fb-render-height` | `start_hardware failed` |

## How the tablet is laid out

- **Slots**: `boot_b` holds the iPadOS boot image; `dtbo_a`/`dtbo_b` stay stock
  (ABL applies the active slot's dtbo to whatever is in `boot`, and the kernel's
  storage handoff checks the stock dtbo content).
- **System**: the iPadOS OS/SystemOS volumes live in the `userdata` partition
  (`SHNGROOT`), written once; there is no Android left on the device.
- **Data**: volatile RAM by default (`data-reset=1 data-fua=1`). Everything not
  in the system image is gone after a reboot. `j716f-data-persist=2` (UFS-backed,
  upstream feature) is the intended fix and is not validated on TB371FC yet.
- **A/B retry budget**: a slot allows 7 boot attempts. iPadOS never marks a boot
  as successful, so after 7 reboots the device stops in fastboot;
  `fastboot set_active b` resets the counter. `fastboot boot` is not supported.

## Default boot arguments

Every menu entry in the packed image starts from this line (source of truth:
`scripts/ci/pack-tb371fc-gpu-image.py`, `KERNEL_ARGS`):

```text
serial=3 j716f-earlylog=1 j716f-r41-continue=1 j716f-skip-setup=1 j716f-usb=1
j716f-gpu=11 j716f-gpu-metal=1 gpu-addon=1 smp=1 armcpu-spi-ipi=1 armcpu-self-ipi=1
armcpu-edge=1 cpufreq=3 data-reset=1 data-fua=1 -apfs_shared_datavolume -no_slto_panic
offline-mobile-graphics-load=1 offline-legacy-register=1 offline-legacy-gop=1
offline-legacy-unit-scale=2 offline-legacy-pm=1 offline-legacy-validate=1
offline-legacy-transfer=1 offline-legacy-cpu-present=1 offline-legacy-phase=4
offline-key-events=1 aks=1 offline-hid-input=1 offline-hid-home=1 touch-hid=1
j716f-buttons=1 fb-gpu=1 tb371fc-touch=1 j716f-gpu-bw=1 j716f-battery=3 aks-sls=3
dpu-scanout=2 no-lc=1 tb371-adsp=2 tb371-audio-hal=1 tb371-audio=2 tb371-wifi-svc=1
tb371-wifi=6 vsync=120 vsync-fixed=1 gop-refresh-props=1 tb371-backlight=1
```

Board-specific switches:

| Switch | Meaning |
| --- | --- |
| `tb371fc-touch=1` | NT36532 SPI touch (`package/input/tb371fc_touch`) |
| `touch-rate=N` | touch report coalescing rate, default 240; `0` = report every change |
| `tb371-backlight=1` | KTZ8866 backlight as AppleARMBacklight (`package/display/Tb371fcBacklight.cpp`) |
| `tb371-adsp=2 tb371-audio-hal=1 tb371-audio=2` | aDSP bring-up + speaker HAL |
| `tb371-wifi-svc=1 tb371-wifi=6` | QCA6390 Wi-Fi service + firmware path |
| `dpu-scanout=2` | direct DPU scanout of the compositor surface (two VIG pipes, 1472 px each) |
| `vsync=120 vsync-fixed=1 gop-refresh-props=1` | publish a 120 Hz display to iOS so the compositor does not cap at 60 |
| `offline-legacy-unit-scale=2` | 2944×1840 px → 1472×920 pt |
| `fb-width=W fb-height=H` | experimental letterbox; only height changes work (see above) |
| `j716f-data-persist=2` | persistent Data on UFS (unvalidated here; drop `data-reset=1 data-fua=1`) |

## Building

Kernel builds need macOS with Xcode; this repository is built on GitHub Actions
(free macOS runners) and, as a fallback, Codemagic.

| Workflow | Produces |
| --- | --- |
| [`package.yml`](.github/workflows/package.yml) | `boot.img`, `payload.img`, `kernel.macho`, `data-21H461.dbr` (artifact `images-tb371fc-ios17`); runs on push to `main` or manually |
| [`j716f-gpu-addon.yml`](.github/workflows/j716f-gpu-addon.yml) | `gpuaddon.bin` (NativeAdrenoMetal + Turnip + metal2vulkan) and its trust bundle |
| [`j716f-wifi-service.yml`](.github/workflows/j716f-wifi-service.yml) | supplicant built against the pinned kernel-module revision |
| [`tb371-bt-runtime.yml`](.github/workflows/tb371-bt-runtime.yml), [`tb371-audio-hal.yml`](.github/workflows/j716f-audio-hal.yml), [`tb371-appsync-runtime.yml`](.github/workflows/tb371-appsync-runtime.yml) | userspace runtimes packed into the image |
| [`data-seed.yml`](.github/workflows/data-seed.yml) | Data seed (macOS runner, see [README-data-runner.md](README-data-runner.md)) |

The repository secret `UNIXNU_UNIQUE_CHIP_ID` (8–16 hex digits, a seed you choose
once) must be set; the Data seed and the key store are derived from it, so a
kernel and a `data-*.dbr` from different seeds do not match.

Free macOS runners drop a job that waits longer than about 15 minutes; the run
then ends with zero steps executed. Dispatch it again (or push to a fresh branch
and dispatch there). `codemagic.yaml` mirrors `package.yml` for the fallback.

To build locally instead, follow the upstream [UniXNU](https://github.com/UniXNU/UniXNU)
instructions: check out the core at the pin above, apply `patches/unixnu-core/*.patch`
in filename order, then run `scripts/package.sh` from this repository.

## Flashing

Only the boot image is flashed in day-to-day development. It is always written
to the *inactive* slot and activated afterwards, so a bad image costs one
`set_active` to recover:

```bash
fastboot set_active a          # makes boot_b inactive and resets its retry budget
fastboot flash -S 16M boot_b boot.img
fastboot set_active b
fastboot reboot
```

Preparing a tablet from stock (unlocking the bootloader, writing `userdata`,
checking the dtbo slots) is irreversible and is not covered here; see the
`userdata` and `bootimg` targets of the upstream `./unixnu` tool.

## Debug console

With `j716f-usb=1` the kernel exposes a CDC-ACM serial console over USB
(VID `0x1209`). From the host:

```bash
python3 scripts/j716f-usb-debug.py monitor                  # live kernel log
python3 scripts/j716f-usb-debug.py exec status cpufreq smp  # one or more commands per call
python3 scripts/j716f-usb-debug.py exec dpu display touch   # DPU registers, INTF timing, touch state
python3 scripts/j716f-usb-debug.py probe                    # full health check
python3 scripts/j716f-usb-debug.py snapshot out.png         # GSC1 capture of the scanout
python3 scripts/j716f-usb-debug.py tap 1472 920             # inject a touch (2944×1840 pixel coordinates)
python3 scripts/j716f-usb-debug.py reboot bootloader        # hands-free fastboot
```

On macOS the port shows up as `/dev/cu.usbmodemJ716FDBG*`; it disappears when the
tablet sleeps.

## Repository layout

```text
board.toml                 Format 2 board manifest (kernel components, firmware, payload, bootimg, userdata)
feeds.toml, unixnu.lock    SM8250 SoC feed and pinned upstream Apple OSS sources
porting.toml               Structured porting record per area
configs/                   j716f_defconfig (desktop) and stage6/7 baselines
dts/j716f.dts              Board device tree (TB371FC panel and GPIO overrides on socs/sm8250)
patches/xnu/               Board XNU patches (early log, storage, skip-setup, runtime mounts)
patches/unixnu-core/       Core patches (AAPL phandle, bootimg v2, GopFramebuffer scanout, VfrCompile fix)
patches/uefi-tb371fc/      2944×1840 display mode for uefi-j716f
package/display/           GopFramebuffer board probe, DPU scanout + SMMU, KTZ8866 backlight
package/input/             NT36532 SPI touch (probe, HID report builder, host tests)
package/gpu/               Adreno 650 probe and ring
package/power/             SM8250 EPSS CPU frequency scaling (cpufreq=3)
package/storage/           SHNGROOT UFS window (r41) + RAM Data
package/usb/               USB debug console (CDC-ACM, commands, touch injection)
package/wifi, bluetooth/   QCA6390 Wi-Fi glue and Bluetooth probe
scripts/                   build helpers, GopFramebuffer patchers, packers, host debug CLI
scripts/ci/                Data seed tools and the boot image packer
.github/workflows/         the build pipelines listed above
codemagic.yaml             Codemagic mirror of package.yml
```

Host tests (no hardware needed):

```bash
cc -std=c11 -fsanitize=address,undefined -I package/input/tb371fc_touch \
   package/input/tb371fc_touch/tests/Tb371fcTouchReportTest.c -o /tmp/touchtest && /tmp/touchtest
python3 -I work/analysis/scripts/check-board-cxx.py     # in the development workspace
```

## License

Original source files carry SPDX license headers; the repository license is in
[LICENSE](LICENSE) (BSD-2-Clause-Patent). Proprietary vendor firmware, IPSW
contents and device identities are not part of this repository.
