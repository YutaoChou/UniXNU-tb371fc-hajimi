# 联想小新 Pad Pro 12.7（TB371FC）运行 UniXNU / iPadOS 17

[English](README.md)

这是 **联想小新 Pad Pro 12.7（2023 款，型号 `TB371FC`，代号 `spinel`，骁龙 870 / SM8250-AC，8 GB + 128 GB，
2944×1840 BOE IPS 屏）** 的 UniXNU Format 2 设备仓，整机只跑 **iPadOS 17.7.11（`21H461`）**。

本仓库在两个上游之上做了 2026-12 以来的全部板级工作：最早的 TB371FC 移植
[moluanshanhe/UniXNU-tb371fc-hajimi](https://github.com/moluanshanhe/UniXNU-tb371fc-hajimi)，
以及它所基于的小新 Pad Pro 2021 移植
[Denis0x00/UniXNU-j716f](https://github.com/Denis0x00/UniXNU-j716f)（同一颗 SoC）。
内核、UEFI 和 GPU 用户态来自上游项目：

- 核心构建系统与驱动：[UniXNU/UniXNU](https://github.com/UniXNU/UniXNU)，钉在 `13774047`（GopFramebuffer 子模块 `96c18349`）
- 板级 UEFI 固件：[Denis0x00/uefi-j716f](https://github.com/Denis0x00/uefi-j716f)，钉在 `414ff3f`，
  外加本屏专属的 [`patches/uefi-tb371fc/tb371fc-2944x1840.patch`](patches/uefi-tb371fc/tb371fc-2944x1840.patch)

下文所有结论除特别标注外均为真机实测。最后更新：2027-01-02。

## 现状

| 子系统 | 状态 | 说明 |
| --- | --- | --- |
| 启动链 ABL → UEFI 菜单 → DarwinBoot → XNU | 正常 | 菜单：短按电源=确认，长按 ≥0.7 秒=取消；默认项 10 秒后自动启动 |
| 桌面（SpringBoard），满屏 | 正常 | 2944×1840 px，`offline-legacy-unit-scale=2` → 1472×920 pt |
| GPU 渲染，Adreno 650（Turnip + metal2vulkan，直扫出图） | 正常 | 滑动 91–94 swaps/s；面板以 120 Hz 扫描，合成器达不到 |
| 触控（Novatek NT36532，SPI） | 正常 | 240 Hz 合并上报（`touch-rate`）；跟手性仍不够 |
| 亮度（两颗 KTZ8866） | 正常 | `tb371-backlight=1`，控制中心滑块已验证 |
| Wi-Fi（QCA6390，ath12k） | 正常 | supplicant 必须与内核模块同一版本一起编 |
| 扬声器（4× TFA9894，走 aDSP） | 正常 | ShengAudio HAL，`tb371-audio=2 tb371-audio-hal=1` |
| 电量计（MM8013） | 正常 | `j716f-battery=3` |
| USB 调试口（CDC-ACM） | 正常 | `scripts/j716f-usb-debug.py` |
| 蓝牙（QCA6390） | 实验 | 有运行时，日常未验收 |
| AppSync | 实验 | 独立菜单项 |
| 锁屏 / 桌面排版 | 有问题 | 锁屏日期压在大时钟上；桌面大部件互相重叠（没有哪款 iPad 是 1472×920 pt 这一档） |
| 开机 logo | 外观问题 | 白色苹果 logo 横向被拉伸约 1.6 倍 |
| 旋转 | 不支持 | 固定横屏语义；没有传感器方向源，也没有 90°/270° 的 Metal 变换 |
| 睡眠 / 唤醒 | 不稳定 | 唤醒后可能不出帧 |
| 持久 Data | 未启用 | Data 是易失内存（1 GiB，无 swap）；系统语言切中文会死机 |
| 相机、传感器、键盘盖、手写笔 | 缺驱动 | — |
| 90 / 120 Hz 刷新 | 未达到 | 面板 120 Hz 扫描；剩余开销在出图管线（每帧合成器等待 18–31 ms），不在渲染量 |

### 已知会把这台机器搞坏的启动参数

| 参数 | 后果 |
| --- | --- |
| `gpu-import-rw-coherent=1` | 合成器停帧（一滑就黑屏） |
| `lite=1`、`lite=2` | 合成器停帧 |
| `cpufreq=4` | 触摸更不跟手 |
| `fb-width=…` 宽度不是 2944 | 花屏（只改高度的 letterbox 不花） |
| `fb-render-width` / `fb-render-height` | `start_hardware failed` |

## 平板的存储布局

- **槽位**：`boot_b` 放 iPadOS 启动镜像；`dtbo_a`/`dtbo_b` 必须保持原厂
  （ABL 会把当前槽的 dtbo 套到 `boot` 里的设备树上，内核的存储交接也要核对原厂 dtbo 内容）。
- **系统**：iPadOS 的 OS / SystemOS 卷放在 `userdata` 分区（`SHNGROOT`），只写一次；设备上已没有 Android。
- **Data**：默认是易失内存（`data-reset=1 data-fua=1`），重启后系统镜像以外的数据全部丢失。
  `j716f-data-persist=2`（UFS 持久 Data，上游功能）是计划中的修法，尚未在 TB371FC 上验证。
- **A/B 启动预算**：每个槽 7 次启动机会。iPadOS 不会回写"启动成功"，重启 7 次后设备停在 fastboot；
  `fastboot set_active b` 会把计数重置为 7。本机不支持 `fastboot boot` 临时启动。

## 默认启动参数

镜像里每个菜单项都以下面这一行为基础（唯一事实来源：`scripts/ci/pack-tb371fc-gpu-image.py` 的 `KERNEL_ARGS`）：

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

本机专属开关：

| 开关 | 含义 |
| --- | --- |
| `tb371fc-touch=1` | NT36532 SPI 触控（`package/input/tb371fc_touch`） |
| `touch-rate=N` | 触控合并上报频率，默认 240；`0` = 每次变化都发 |
| `tb371-backlight=1` | KTZ8866 背光伪装成 AppleARMBacklight（`package/display/Tb371fcBacklight.cpp`） |
| `tb371-adsp=2 tb371-audio-hal=1 tb371-audio=2` | aDSP 启动 + 扬声器 HAL |
| `tb371-wifi-svc=1 tb371-wifi=6` | QCA6390 Wi-Fi 服务与固件路径 |
| `dpu-scanout=2` | 合成器表面直接送 DPU 扫描（两根 VIG 管各 1472 像素） |
| `vsync=120 vsync-fixed=1 gop-refresh-props=1` | 向 iOS 发布 120 Hz 显示属性，合成器不再卡在 60 |
| `offline-legacy-unit-scale=2` | 2944×1840 px → 1472×920 pt |
| `fb-width=W fb-height=H` | 实验性黑边（letterbox）；只有改高度可用 |
| `j716f-data-persist=2` | UFS 持久 Data（本机未验证；需去掉 `data-reset=1 data-fua=1`） |

## 构建

内核必须在带 Xcode 的 macOS 上编译；本仓库在 GitHub Actions（免费 macOS runner）上构建，Codemagic 作备用。

| 工作流 | 产物 |
| --- | --- |
| [`package.yml`](.github/workflows/package.yml) | `boot.img`、`payload.img`、`kernel.macho`、`data-21H461.dbr`（产物名 `images-tb371fc-ios17`）；推送到 `main` 或手动触发 |
| [`j716f-gpu-addon.yml`](.github/workflows/j716f-gpu-addon.yml) | `gpuaddon.bin`（NativeAdrenoMetal + Turnip + metal2vulkan）及其信任包 |
| [`j716f-wifi-service.yml`](.github/workflows/j716f-wifi-service.yml) | 与内核模块同一版本的 supplicant |
| [`tb371-bt-runtime.yml`](.github/workflows/tb371-bt-runtime.yml)、[`tb371-audio-hal.yml`](.github/workflows/j716f-audio-hal.yml)、[`tb371-appsync-runtime.yml`](.github/workflows/tb371-appsync-runtime.yml) | 打进镜像的用户态运行时 |
| [`data-seed.yml`](.github/workflows/data-seed.yml) | Data 种子（macOS runner，见 [README-data-runner.md](README-data-runner.md)） |

必须配置仓库 Secret `UNIXNU_UNIQUE_CHIP_ID`（8–16 位十六进制，自己选定一次即可）；Data 种子和钥匙串都由它派生，
所以不同种子编出的内核和 `data-*.dbr` 不能混用。

免费 macOS runner 排队超过约 15 分钟会被丢弃，运行记录以"零步执行"结束；重新派发即可
（或推到新分支再派发）。`codemagic.yaml` 是 `package.yml` 在 Codemagic 上的镜像。

要在本地编译，按上游 [UniXNU](https://github.com/UniXNU/UniXNU) 的说明：把核心检出到上面钉住的提交，
按文件名顺序套用 `patches/unixnu-core/*.patch`，然后在本仓库运行 `scripts/package.sh`。

## 刷机

日常开发只刷启动镜像：永远写到**非活动槽**再切换，坏镜像只需一次 `set_active` 即可退回：

```bash
fastboot set_active a          # 让 boot_b 变为非活动槽，并重置它的启动预算
fastboot flash -S 16M boot_b boot.img
fastboot set_active b
fastboot reboot
```

从原厂准备一台平板（解锁 bootloader、写入 `userdata`、核对 dtbo 槽）是不可逆操作，本文不涉及；
见上游 `./unixnu` 工具的 `userdata` 与 `bootimg` 目标。

## 调试口

`j716f-usb=1` 时内核通过 USB 暴露一个 CDC-ACM 串口（VID `0x1209`）。主机侧：

```bash
python3 scripts/j716f-usb-debug.py monitor                  # 实时内核日志
python3 scripts/j716f-usb-debug.py exec status cpufreq smp  # 一次可执行多条命令
python3 scripts/j716f-usb-debug.py exec dpu display touch   # DPU 寄存器、INTF 时序、触控状态
python3 scripts/j716f-usb-debug.py probe                    # 完整体检
python3 scripts/j716f-usb-debug.py snapshot out.png         # GSC1 截取扫描输出
python3 scripts/j716f-usb-debug.py tap 1472 920             # 注入触摸（2944×1840 像素坐标）
python3 scripts/j716f-usb-debug.py reboot bootloader        # 免按键进 fastboot
```

macOS 上端口是 `/dev/cu.usbmodemJ716FDBG*`；平板休眠后端口会消失。

## 目录结构

```text
board.toml                 Format 2 板级清单（内核组件、固件、载荷、bootimg、userdata）
feeds.toml, unixnu.lock    SM8250 SoC feed 与钉住的上游 Apple OSS 源码
porting.toml               分领域的结构化移植记录
configs/                   j716f_defconfig（桌面）与 stage6/7 基线
dts/j716f.dts              板级设备树（在 socs/sm8250 上覆盖 TB371FC 的屏与 GPIO）
patches/xnu/               板级 XNU 补丁（早期日志、存储、跳过设置、运行时挂载）
patches/unixnu-core/       核心补丁（AAPL phandle、bootimg v2、GopFramebuffer 直扫、VfrCompile 修复）
patches/uefi-tb371fc/      给 uefi-j716f 的 2944×1840 显示模式
package/display/           GopFramebuffer 板级探针、DPU 直扫 + SMMU、KTZ8866 背光
package/input/             NT36532 SPI 触控（探针、HID 报告构造、主机测试）
package/gpu/               Adreno 650 探针与 ring
package/power/             SM8250 EPSS 调频（cpufreq=3）
package/storage/           SHNGROOT UFS 窗口（r41）+ 内存 Data
package/usb/               USB 调试口（CDC-ACM、命令、触摸注入）
package/wifi, bluetooth/   QCA6390 Wi-Fi 胶水层与蓝牙探针
scripts/                   构建辅助、GopFramebuffer 补丁脚本、打包器、主机调试 CLI
scripts/ci/                Data 种子工具与启动镜像打包器
.github/workflows/         上文列出的构建流水线
codemagic.yaml             package.yml 的 Codemagic 镜像
```

主机侧测试（无需硬件）：

```bash
cc -std=c11 -fsanitize=address,undefined -I package/input/tb371fc_touch \
   package/input/tb371fc_touch/tests/Tb371fcTouchReportTest.c -o /tmp/touchtest && /tmp/touchtest
python3 -I work/analysis/scripts/check-board-cxx.py
```

## 许可证

原始源文件带 SPDX 许可头；仓库许可证见 [LICENSE](LICENSE)（BSD-2-Clause-Patent）。
厂商专有固件、IPSW 内容和设备身份信息不属于本仓库。
