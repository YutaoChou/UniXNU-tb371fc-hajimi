// SPDX-License-Identifier: BSD-2-Clause-Patent
// Live XNU USB High-Speed CDC-ACM diagnostic terminal for Lenovo TB-J716F (SM8250).
// Self-contained bare-metal DWC3 USB 2.0 device driver on USB0 (0x0A600000):
//   - Enumerates on Windows 10/11 via built-in usbser.sys (VID 0x1209 / PID 0x0001)
//   - Replays and live-streams the multi-core 256 KiB kernel log ring (PE_j716f_klog_read)
//   - Provides interactive diagnostics: status, cpufreq, smp, display, touch, usb, log, screen.snapshot, reboot
//   - Strictly opt-in via boot-arg j716f-usb=1; never draws on the SpringBoard framebuffer.

#include "J716fUsbDebugCdc.h"
#include "J716fUsbDebugWire.h"
#include "J716fQcomRpmh.h"
#include "J716fSmmuBypass.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" {
extern uint32_t PE_j716f_klog_read(uint64_t from_seq, char *dst, uint32_t max_len,
                                   uint64_t *out_next_seq) __attribute__((weak_import));
extern void j716f_cpufreq_snapshot(char *out, size_t cap) __attribute__((weak_import));
extern void j716f_battery_snapshot(char *out, size_t cap) __attribute__((weak_import));
extern void j716f_gpu_snapshot(char *out, size_t cap) __attribute__((weak_import));
extern int j716f_proc_list(char *out, int cap, const char *match) __attribute__((weak_import));
extern int j716f_file_read(const char *path, long long offset, char *out, int cap, long long *size) __attribute__((weak_import));
extern int j716f_dir_list(const char *path, char *out, int cap) __attribute__((weak_import));
extern void j716f_dpu_snapshot(char *out, size_t cap) __attribute__((weak_import));
extern void j716f_backlight_snapshot(char *out, size_t cap) __attribute__((weak_import));
extern uint64_t sheng_cpu_idle_mach(int cpu) __attribute__((weak_import));

extern volatile uint32_t armcpu_smp_running __attribute__((weak_import));
extern volatile uint32_t armcpu_cpu_init_completed __attribute__((weak_import));
extern volatile uint32_t armcpu_smp_step[8] __attribute__((weak_import));
extern volatile uint32_t armcpu_smp_fail[8] __attribute__((weak_import));

extern volatile uint32_t j716f_cpufreq_stage __attribute__((weak_import));
extern volatile uint32_t j716f_cpufreq_mhz[4] __attribute__((weak_import));

extern volatile uint32_t j716f_legacy_stage __attribute__((weak_import));
extern volatile uint64_t j716f_legacy_video_base __attribute__((weak_import));
extern volatile uint64_t j716f_legacy_video_bytes __attribute__((weak_import));
extern volatile uint32_t j716f_legacy_frame_count __attribute__((weak_import));
extern volatile uint32_t j716f_legacy_swap_accepted __attribute__((weak_import));
extern volatile uint32_t j716f_legacy_swap_rejected __attribute__((weak_import));
extern volatile uint32_t j716f_legacy_transfer_calls __attribute__((weak_import));
extern volatile uint32_t j716f_legacy_client_calls __attribute__((weak_import));
extern volatile uint32_t j716f_legacy_gpu_handoff_ready __attribute__((weak_import));
extern volatile uint32_t j716f_legacy_gpu_fallbacks __attribute__((weak_import));
extern volatile uint64_t native_gop_gpu_offers __attribute__((weak_import));
extern volatile uint64_t native_gop_gpu_completions __attribute__((weak_import));
// core 13774047 GopFramebuffer direct-scanout counters (NativeLegacyDisplay.cpp; meanings in docs/porting/display.md):
// [0] flips, [1] surfaces mapped, [2] map failures, [3] latches over 50 ms, [4] longest latch us, [5] latch total us,
// [6] surfaces let go, [7] swaps that fell back to the copy, [8] flips back to boot memory, [9] swaps held for the GPU,
// [10] total GPU wait us, [11] longest wait us, [12] waits reaching 250 ms, [13] waits of 8 ms or more.
extern volatile uint32_t native_legacy_direct[14] __attribute__((weak_import));
extern volatile uint32_t native_data_persist_state __attribute__((weak_import));
extern volatile uint32_t native_data_persist_gpt __attribute__((weak_import));
extern volatile uint64_t native_data_persist_first_lba __attribute__((weak_import));
extern volatile uint64_t native_data_persist_present __attribute__((weak_import));

extern volatile uint32_t j716f_hid_events[8] __attribute__((weak_import));
extern volatile unsigned native_touch_stage __attribute__((weak_import));
extern volatile unsigned native_touch_stroke_count __attribute__((weak_import));
extern char native_touch_rows[4][120] __attribute__((weak_import));
extern volatile uint32_t j716f_buttons_changes __attribute__((weak_import));
extern volatile uint32_t j716f_buttons_mask __attribute__((weak_import));
extern volatile int j716f_buttons_error __attribute__((weak_import));
extern volatile uint32_t native_touch_seq __attribute__((weak_import));
extern volatile uint32_t native_touch_count __attribute__((weak_import));
extern volatile int native_touch_xs[12] __attribute__((weak_import));
// Direct scanout (dpu-scanout=2) scans the compositor's surface, not the boot memory the screen.snapshot capture
// reads; this core entry draws the surface on screen into the boot memory first (weak: kept only when referenced).
extern void native_legacy_direct_snapshot(void) __attribute__((weak_import));
extern void tb371fc_touch_letterbox_apply(int *hx, int *hy) __attribute__((weak_import));
extern volatile int native_touch_ys[12] __attribute__((weak_import));
extern volatile int native_touch_ids[12] __attribute__((weak_import));
extern void native_touch_published(void) __attribute__((weak_import));
extern volatile uint32_t native_touch_injecting __attribute__((weak_import));
extern void j716f_buttons_inject_mask(uint32_t mask) __attribute__((weak_import));
extern void tb371fc_touch_snapshot(char *buf, size_t cap) __attribute__((weak_import));
extern unsigned tb371fc_touch_set_rate(unsigned hz) __attribute__((weak_import));
extern unsigned tb371fc_touch_get_rate(void) __attribute__((weak_import));
extern bool tb371fc_touch_set_cal(uint32_t xmin, uint32_t xmax, uint32_t ymin, uint32_t ymax,
                                  int swap_xy, int flip_x, int flip_y) __attribute__((weak_import));
extern void tb371fc_wifi_snapshot(char *buf, size_t cap) __attribute__((weak_import));
extern bool tb371fc_wifi_request_mode(uint32_t mode) __attribute__((weak_import));
extern void j716f_wifi_snapshot(char *buf, size_t cap) __attribute__((weak_import));
extern void j716f_wifi_log(char *buf, size_t cap) __attribute__((weak_import));
extern volatile uint32_t tb371_wifi_stats[28] __attribute__((weak_import));
extern void tb371fc_smartpa_snapshot(char *buf, size_t cap) __attribute__((weak_import));
extern void tb371fc_smartpa_dump(char *buf, size_t cap) __attribute__((weak_import));
extern bool tb371fc_smartpa_rw(uint8_t addr, uint8_t reg, bool write, uint16_t val, uint16_t *out) __attribute__((weak_import));
extern void tb371fc_adsp_snapshot(char *buf, size_t cap) __attribute__((weak_import));
extern bool tb371fc_adsp_trigger_start(void) __attribute__((weak_import));
extern void tb371fc_audio_snapshot(char *buf, size_t cap) __attribute__((weak_import));
extern void tb371fc_audio_trigger_tone(unsigned ms) __attribute__((weak_import));
extern void tb371fc_bt_snapshot(char *buf, size_t cap) __attribute__((weak_import));
extern void tb371fc_ktz8866_snapshot(char *buf, size_t cap) __attribute__((weak_import));
extern int tb371fc_ktz8866_regs(char *buf, size_t cap) __attribute__((weak_import));
extern int tb371fc_ktz8866_set(unsigned level) __attribute__((weak_import));
extern int tb371fc_ktz8866_init_seq(unsigned full) __attribute__((weak_import));
extern int tb371fc_ktz8866_init_restore(void) __attribute__((weak_import));
extern volatile uint32_t j716f_vsync_hz __attribute__((weak_import));
extern IOReturn native_legacy_set_vsync_hz(unsigned hz) __attribute__((weak_import));

volatile uint32_t j716f_usb_stage = 0;
volatile uint32_t j716f_usb_events = 0;
volatile uint32_t j716f_usb_configured = 0;
}

namespace {

static const char *const kUsbStrings[4] = {
    nullptr,
    "Lenovo",
    "TB-J716F Debug CDC",
    "J716FDBG01",
};

static uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

#include "J716fUsbDebugHw.h"
#include "J716fUsbDebugCommands.h"

static int epCmd(UsbHw &hw, unsigned dep, uint32_t cmd, uint32_t p0, uint32_t p1, uint32_t p2,
                 uint32_t *rawOut = nullptr) {
    const uint32_t cfg = hw.rd(DWC3_GUSB2PHYCFG(0));
    const bool drop = (cfg & DWC3_GUSB2PHYCFG_SUSPHY) != 0u;
    if (drop) hw.wr(DWC3_GUSB2PHYCFG(0), cfg & ~DWC3_GUSB2PHYCFG_SUSPHY);
    hw.wr(DWC3_DEPCMDPAR0(dep), p0);
    hw.wr(DWC3_DEPCMDPAR1(dep), p1);
    hw.wr(DWC3_DEPCMDPAR2(dep), p2);
    hw.wr(DWC3_DEPCMD(dep), cmd | DWC3_DEPCMD_CMDACT);
    int st = -1;
    for (unsigned i = 0; i < 20000; ++i) {
        const uint32_t v = hw.rd(DWC3_DEPCMD(dep));
        if (!(v & DWC3_DEPCMD_CMDACT)) {
            if (rawOut) *rawOut = v;
            st = static_cast<int>(DWC3_DEPCMD_STATUS(v));
            break;
        }
        IODelay(1);
    }
    if (drop) hw.wr(DWC3_GUSB2PHYCFG(0), cfg);
    hw.lastCmdSt = st;
    return st;
}

static void endDepTransfer(UsbHw &hw, unsigned dep, uint32_t &rscIdx, bool &busyFlag) {
    if (rscIdx != 0u) {
        (void)epCmd(hw, dep,
                    DWC3_DEPCMD_ENDTRANSFER | DWC3_DEPCMD_HIPRI_FORCERM |
                    DWC3_DEPCMD_CMDIOC | DWC3_DEPCMD_PARAM(rscIdx),
                    0, 0, 0);
        IODelay(100);
        rscIdx = 0u;
    }
    busyFlag = false;
}

static volatile uint32_t *ep0TrbPtr(UsbHw &hw, unsigned slot = 0) {
    return reinterpret_cast<volatile uint32_t *>(hw.dmaVirt + DMA_EP0_TRB_OFF + slot * 16u);
}

static void ep0SetTrb(UsbHw &hw, unsigned slot, uint64_t pa, uint32_t sz, uint32_t type, bool last) {
    volatile uint32_t *t = ep0TrbPtr(hw, slot);
    t[0] = static_cast<uint32_t>(pa);
    t[1] = static_cast<uint32_t>(pa >> 32);
    t[2] = sz;
    t[3] = type | DWC3_TRB_CTRL_ISP_IMI | (last ? (DWC3_TRB_CTRL_IOC | DWC3_TRB_CTRL_LST) : DWC3_TRB_CTRL_CHN);
}

static void ep0CommitHead(UsbHw &hw) {
    __asm__ volatile("dsb sy" ::: "memory");
    volatile uint32_t *t = ep0TrbPtr(hw, 0);
    t[3] = t[3] | DWC3_TRB_CTRL_HWO;
    usbCacheRange(hw.dmaVirt + DMA_EP0_TRB_OFF, 64u, 1);
}

static void ep0Start(UsbHw &hw, unsigned dep) {
    const uint64_t pa = hw.dmaPhys + DMA_EP0_TRB_OFF;
    (void)epCmd(hw, dep, DWC3_DEPCMD_STARTTRANSFER, static_cast<uint32_t>(pa >> 32), static_cast<uint32_t>(pa), 0);
}

static void ep0ArmSetup(UsbHw &hw) {
    hw.ep0Stage = 0;
    hw.ep0Armed = 0;
    hw.ep0Trbs  = 1;
    usbCacheRange(hw.dmaVirt + DMA_EP0_BUF_OFF, 64u, 1);
    ep0SetTrb(hw, 0, hw.dmaPhys + DMA_EP0_BUF_OFF, 8u, DWC3_TRBCTL_CONTROL_SETUP, true);
    ep0CommitHead(hw);
    ep0Start(hw, 0);
}

static void ep0Restart(UsbHw &hw) {
    (void)epCmd(hw, 0, DWC3_DEPCMD_SETSTALL, 0, 0, 0);
    (void)epCmd(hw, 0, DWC3_DEPCMD_CLEARSTALL, 0, 0, 0);
    ep0ArmSetup(hw);
}

static void ep0StartData(UsbHw &hw, unsigned dep, uint32_t len) {
    hw.ep0Stage = 1;
    hw.ep0Armed = len;
    const uint64_t bufPa = hw.dmaPhys + DMA_EP0_BUF_OFF;
    if (dep == 1u) {
        usbCacheRange(hw.dmaVirt + DMA_EP0_BUF_OFF, len ? len : 64u, 0);
        if (hw.ep0Zlp) {
            hw.ep0Zlp  = false;
            hw.ep0Trbs = 2;
            ep0SetTrb(hw, 1, bufPa, 0u, DWC3_TRBCTL_CONTROL_DATA, true);
            ep0TrbPtr(hw, 1)[3] |= DWC3_TRB_CTRL_HWO;
            __asm__ volatile("dsb sy" ::: "memory");
            ep0SetTrb(hw, 0, bufPa, len, DWC3_TRBCTL_CONTROL_DATA, false);
        } else {
            hw.ep0Trbs = 1;
            ep0SetTrb(hw, 0, bufPa, len, DWC3_TRBCTL_CONTROL_DATA, true);
        }
    } else {
        usbCacheRange(hw.dmaVirt + DMA_EP0_BUF_OFF, 64u, 1);
        hw.ep0Trbs = 1;
        ep0SetTrb(hw, 0, bufPa, 64u, DWC3_TRBCTL_CONTROL_DATA, true);
    }
    ep0CommitHead(hw);
    ep0Start(hw, dep);
}

static void ep0StartStatus(UsbHw &hw, unsigned dep) {
    hw.ep0Stage = 3;
    hw.ep0Trbs  = 1;
    ep0SetTrb(hw, 0, hw.dmaPhys + DMA_EP0_BUF_OFF, 0u,
              hw.ep0Three ? DWC3_TRBCTL_CONTROL_STATUS3 : DWC3_TRBCTL_CONTROL_STATUS2, true);
    ep0CommitHead(hw);
    ep0Start(hw, dep);
}

static void armBulkOut(UsbHw &hw) {
    if (!hw.configured || hw.ep2Armed) return;
    usbCacheRange(hw.dmaVirt + DMA_EP2_BUF_OFF, hw.bulkMps, 1);
    volatile uint32_t *t = reinterpret_cast<volatile uint32_t *>(hw.dmaVirt + DMA_EP2_TRB_OFF);
    const uint64_t bufPa = hw.dmaPhys + DMA_EP2_BUF_OFF;
    const uint64_t trbPa = hw.dmaPhys + DMA_EP2_TRB_OFF;
    t[0] = static_cast<uint32_t>(bufPa);
    t[1] = static_cast<uint32_t>(bufPa >> 32);
    t[2] = hw.bulkMps;
    t[3] = DWC3_TRBCTL_NORMAL | DWC3_TRB_CTRL_CSP | DWC3_TRB_CTRL_ISP_IMI |
           DWC3_TRB_CTRL_IOC | DWC3_TRB_CTRL_LST;
    __asm__ volatile("dsb sy" ::: "memory");
    t[3] |= DWC3_TRB_CTRL_HWO;
    usbCacheRange(hw.dmaVirt + DMA_EP2_TRB_OFF, 64u, 1);
    uint32_t raw = 0;
    if (epCmd(hw, 2, DWC3_DEPCMD_STARTTRANSFER, static_cast<uint32_t>(trbPa >> 32),
              static_cast<uint32_t>(trbPa), 0, &raw) == 0) {
        hw.ep2RscIdx = DWC3_DEPCMD_RSC_IDX(raw);
        hw.ep2Armed  = true;
    }
}

static bool startBulkIn(UsbHw &hw, const uint8_t *data, uint32_t len) {
    if (!hw.configured || hw.ep3Busy || len == 0 || len > DMA_EP3_MAX_CHUNK) return false;
    memcpy(hw.dmaVirt + DMA_EP3_BUF_OFF, data, len);
    usbCacheRange(hw.dmaVirt + DMA_EP3_BUF_OFF, len, 0);
    volatile uint32_t *t0 = reinterpret_cast<volatile uint32_t *>(hw.dmaVirt + DMA_EP3_TRB_OFF);
    const uint64_t bufPa = hw.dmaPhys + DMA_EP3_BUF_OFF;
    const uint64_t trbPa = hw.dmaPhys + DMA_EP3_TRB_OFF;
    const bool needZlp = (len % hw.bulkMps) == 0u;
    if (needZlp) {
        volatile uint32_t *t1 = t0 + 4;
        t1[0] = static_cast<uint32_t>(bufPa);
        t1[1] = static_cast<uint32_t>(bufPa >> 32);
        t1[2] = 0u;
        t1[3] = DWC3_TRBCTL_NORMAL | DWC3_TRB_CTRL_ISP_IMI | DWC3_TRB_CTRL_IOC |
                DWC3_TRB_CTRL_LST | DWC3_TRB_CTRL_HWO;
        __asm__ volatile("dsb sy" ::: "memory");
        t0[0] = static_cast<uint32_t>(bufPa);
        t0[1] = static_cast<uint32_t>(bufPa >> 32);
        t0[2] = len;
        t0[3] = DWC3_TRBCTL_NORMAL | DWC3_TRB_CTRL_ISP_IMI | DWC3_TRB_CTRL_CHN;
    } else {
        t0[0] = static_cast<uint32_t>(bufPa);
        t0[1] = static_cast<uint32_t>(bufPa >> 32);
        t0[2] = len;
        t0[3] = DWC3_TRBCTL_NORMAL | DWC3_TRB_CTRL_ISP_IMI | DWC3_TRB_CTRL_IOC | DWC3_TRB_CTRL_LST;
    }
    __asm__ volatile("dsb sy" ::: "memory");
    t0[3] |= DWC3_TRB_CTRL_HWO;
    usbCacheRange(hw.dmaVirt + DMA_EP3_TRB_OFF, 64u, 1);
    uint32_t raw = 0;
    if (epCmd(hw, 3, DWC3_DEPCMD_STARTTRANSFER, static_cast<uint32_t>(trbPa >> 32),
              static_cast<uint32_t>(trbPa), 0, &raw) == 0) {
        hw.ep3RscIdx  = DWC3_DEPCMD_RSC_IDX(raw);
        hw.ep3Busy    = true;
        hw.ep3ArmTick = nowMs();
        return true;
    }
    return false;
}

static void programEp0(UsbHw &hw) {
    (void)epCmd(hw, 0, DWC3_DEPCMD_DEPSTARTCFG, 0, 0, 0);
    const uint32_t cfg = DWC3_DEPCFG_EP_TYPE(0) | DWC3_DEPCFG_MAX_PACKET_SIZE(64) | DWC3_DEPCFG_FIFO_NUMBER(0);
    const uint32_t ev  = DWC3_DEPCFG_XFER_COMPLETE_EN | DWC3_DEPCFG_XFER_NOT_READY_EN;
    (void)epCmd(hw, 0, DWC3_DEPCMD_SETEPCONFIG, cfg, ev | DWC3_DEPCFG_EP_NUMBER(0), 0);
    (void)epCmd(hw, 0, DWC3_DEPCMD_SETTRANSFRESOURCE, DWC3_DEPXFERCFG_NUM_XFER_RES(1), 0, 0);
    (void)epCmd(hw, 1, DWC3_DEPCMD_SETEPCONFIG, cfg, ev | DWC3_DEPCFG_EP_NUMBER(1), 0);
    (void)epCmd(hw, 1, DWC3_DEPCMD_SETTRANSFRESOURCE, DWC3_DEPXFERCFG_NUM_XFER_RES(1), 0, 0);
    hw.wr(DWC3_DALEPENA, DWC3_DALEPENA_EP(0) | DWC3_DALEPENA_EP(1));
    ep0ArmSetup(hw);
}

static void enableDataEndpoints(UsbHw &hw) {
    endDepTransfer(hw, 2, hw.ep2RscIdx, hw.ep2Armed);
    endDepTransfer(hw, 3, hw.ep3RscIdx, hw.ep3Busy);
    (void)epCmd(hw, 0, DWC3_DEPCMD_DEPSTARTCFG | DWC3_DEPCMD_PARAM(2), 0, 0, 0);
    const uint32_t ev = DWC3_DEPCFG_XFER_COMPLETE_EN | DWC3_DEPCFG_XFER_IN_PROGRESS_EN;
    (void)epCmd(hw, 2, DWC3_DEPCMD_SETEPCONFIG,
                DWC3_DEPCFG_EP_TYPE(2) | DWC3_DEPCFG_MAX_PACKET_SIZE(hw.bulkMps) | DWC3_DEPCFG_FIFO_NUMBER(0),
                ev | DWC3_DEPCFG_EP_NUMBER(2), 0);
    (void)epCmd(hw, 2, DWC3_DEPCMD_SETTRANSFRESOURCE, DWC3_DEPXFERCFG_NUM_XFER_RES(1), 0, 0);
    (void)epCmd(hw, 3, DWC3_DEPCMD_SETEPCONFIG,
                DWC3_DEPCFG_EP_TYPE(2) | DWC3_DEPCFG_MAX_PACKET_SIZE(hw.bulkMps) | DWC3_DEPCFG_FIFO_NUMBER(1),
                ev | DWC3_DEPCFG_EP_NUMBER(3), 0);
    (void)epCmd(hw, 3, DWC3_DEPCMD_SETTRANSFRESOURCE, DWC3_DEPXFERCFG_NUM_XFER_RES(1), 0, 0);
    (void)epCmd(hw, 5, DWC3_DEPCMD_SETEPCONFIG,
                DWC3_DEPCFG_EP_TYPE(3) | DWC3_DEPCFG_MAX_PACKET_SIZE(16) | DWC3_DEPCFG_FIFO_NUMBER(2),
                ev | (8u << 16) | DWC3_DEPCFG_EP_NUMBER(5), 0);
    (void)epCmd(hw, 5, DWC3_DEPCMD_SETTRANSFRESOURCE, DWC3_DEPXFERCFG_NUM_XFER_RES(1), 0, 0);
    hw.wr(DWC3_DALEPENA, hw.rd(DWC3_DALEPENA) |
          DWC3_DALEPENA_EP(2) | DWC3_DALEPENA_EP(3) | DWC3_DALEPENA_EP(5));
    armBulkOut(hw);
}

static unsigned buildStringDesc(unsigned idx, uint8_t *out) {
    if (idx == 0) {
        out[0] = 4; out[1] = 3; out[2] = 0x09; out[3] = 0x04;
        return 4;
    }
    if (idx >= 4) return 0;
    const char *s = kUsbStrings[idx];
    unsigned n = 0;
    while (s[n] && n < 60) ++n;
    out[0] = static_cast<uint8_t>(2 + 2 * n);
    out[1] = 3;
    for (unsigned i = 0; i < n; ++i) {
        out[2 + 2 * i] = static_cast<uint8_t>(s[i]);
        out[3 + 2 * i] = 0;
    }
    return 2 + 2 * n;
}

static void handleEp0Setup(UsbHw &hw) {
    const uint8_t *setup = hw.dmaVirt + DMA_EP0_BUF_OFF;
    const uint8_t rt   = setup[0];
    const uint8_t req  = setup[1];
    const uint16_t val = static_cast<uint16_t>(setup[2] | (setup[3] << 8));
    const uint16_t len = static_cast<uint16_t>(setup[6] | (setup[7] << 8));

    hw.ep0Three     = (len != 0);
    hw.ep0In        = hw.ep0Three && ((rt & 0x80u) != 0u);
    hw.ep0Zlp       = false;
    hw.ep0StatusDep = hw.ep0In ? 0u : 1u;

    uint8_t *out = hw.dmaVirt + DMA_EP0_BUF_OFF;
    unsigned resp = 0;
    bool stall = false;

    if ((rt & 0x60u) == 0u) {
        switch (req) {
        case 0x00:
            out[0] = 0; out[1] = 0; resp = 2; break;
        case 0x01:
        case 0x03:
        case 0x0B:
            break;
        case 0x05:
            hw.wr(DWC3_DCFG, (hw.rd(DWC3_DCFG) & ~DWC3_DCFG_DEVADDR_MASK) | DWC3_DCFG_DEVADDR(val & 0x7Fu));
            break;
        case 0x06: {
            const unsigned dtype = val >> 8;
            if (dtype == 1u) {
                memcpy(out, kUsbCdcDeviceDesc, sizeof(kUsbCdcDeviceDesc));
                resp = sizeof(kUsbCdcDeviceDesc);
            } else if (dtype == 2u) {
                resp = usb_cdc_build_config_desc(out, hw.bulkMps);
            } else if (dtype == 3u) {
                resp = buildStringDesc(val & 0xFFu, out);
                if (!resp) stall = true;
            } else if (dtype == 6u) {
                static const uint8_t kQual[10] = {10, 6, 0x00, 0x02, 0x02, 0x02, 0x00, 64, 1, 0};
                memcpy(out, kQual, 10);
                resp = 10;
            } else {
                stall = true;
            }
            break;
        }
        case 0x08:
            out[0] = hw.configured; resp = 1; break;
        case 0x09:
            hw.configured = static_cast<uint8_t>(val & 0xFFu);
            j716f_usb_configured = hw.configured;
            if (hw.configured) {
                ++hw.usbCfgCount;
                if (hw.usbCfgCount == 1u) {
                    IOLog("[J716F usb] host SET_CONFIGURATION=1 (mps=%u)\n", hw.bulkMps);
                }
                enableDataEndpoints(hw);
            }
            break;
        default:
            stall = true; break;
        }
    } else if ((rt & 0x60u) == 0x20u) {
        if (req == 0x21u) {
            memcpy(out, hw.lineCoding, 7);
            resp = 7;
        } else if (req == 0x20u) {
            resp = len > 64u ? 64u : len;
        } else if (req == 0x22u) {
            const bool prevDtr = (hw.lineState & 1u) != 0u;
            hw.lineState = val;
            if (val & 1u) {
                hw.hostReady = true;
                if (!prevDtr) hw.needReplay = true;
            } else {
                hw.hostReady = false;
            }
        } else if (req == 0x23u) {
        } else {
            stall = true;
        }
    } else {
        stall = true;
    }

    if (stall) {
        ep0Restart(hw);
        return;
    }
    if (!hw.ep0Three) {
        hw.ep0Stage = 2;
        return;
    }
    if (hw.ep0In) {
        if (resp > len) resp = len;
        hw.ep0Zlp = (resp != 0u) && (resp < len) && ((resp % 64u) == 0u);
        ep0StartData(hw, 1u, resp);
    } else {
        ep0StartData(hw, 0u, len > 64u ? 64u : len);
    }
}

enum RebootAction : uint8_t {
    kRebootNone       = 0,
    kRebootNormal     = 1,
    kRebootBootloader = 2,
    kRebootRecovery   = 3,
    kRebootPoweroff   = 4,
};

struct TerminalSession {
    UsbHw hw;
    UsbReplyRing reply;
    UsbScreenState screen;
    IOBufferMemoryDescriptor *replyMem = nullptr;
    IOBufferMemoryDescriptor *rgbMem   = nullptr;
    uint64_t klogCursor                = 0;
    uint64_t lastEnumTick              = 0;
    bool logStreamEnabled              = true;
    uint8_t pendingRebootAction        = kRebootNone;
    char cmdLine[256]                  = {};
    unsigned cmdLen                    = 0;
};

static uint64_t usbPsciCall(uint64_t fid, uint64_t a1) {
    register uint64_t x0 __asm__("x0") = fid;
    register uint64_t x1 __asm__("x1") = a1;
    register uint64_t x2 __asm__("x2") = 0;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                     : : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
                         "x12", "x13", "x14", "x15", "x16", "x17", "memory");
    return x0;
}

static int usbSpmiWaitDone(volatile uint32_t *engine) {
    for (uint32_t i = 0; i < 100000u; ++i) {
        const uint32_t st = engine[0x08u / 4u];
        if (st & 1u) return (st & 0xEu) ? 2 : 0;
    }
    return 1;
}

static int usbSpmiRead8(volatile uint32_t *obs, uint8_t reg, uint8_t *out) {
    if (!obs || !out) return 3;
    obs[0x00u / 4u] = (1u << 27) | (static_cast<uint32_t>(reg) << 4);
    const int rc = usbSpmiWaitDone(obs);
    if (!rc) *out = static_cast<uint8_t>(obs[0x18u / 4u]);
    return rc;
}

static int usbSpmiWrite8(volatile uint32_t *chnl, uint8_t reg, uint8_t val) {
    if (!chnl) return 3;
    chnl[0x10u / 4u] = val;
    chnl[0x00u / 4u] = static_cast<uint32_t>(reg) << 4;
    return usbSpmiWaitDone(chnl);
}

static void usbRebootModeOp(bool doWrite, uint8_t ponReason, uint32_t imemReason, char *out, size_t cap) {
    int ponRc = -1, imemRc = -1;
    int ponApid = -1, ponOwner = -1;
    uint8_t ponBefore = 0xFFu, ponAfter = 0xFFu;
    uint32_t imemBefore = 0xFFFFFFFFu, imemAfter = 0xFFFFFFFFu;

    IOMemoryMap *coreMap = nullptr;
    IOMemoryMap *cnfgMap = nullptr;
    volatile uint32_t *core = reinterpret_cast<volatile uint32_t *>(mapRangeUncached(J716F_SPMI_CORE_BASE, 0x2000u, coreMap));
    volatile uint32_t *cnfg = reinterpret_cast<volatile uint32_t *>(mapRangeUncached(J716F_SPMI_CNFG_BASE, 0x2000u, cnfgMap));
    if (core && cnfg) {
        const uint32_t ver = core[0];
        const uint32_t apids = core[1] & 0x7FFu;
        if (ver >= 0x50000000u && ver < 0x70000000u && apids > 0u && apids <= J716F_SPMI_MAX_APIDS) {
            for (uint32_t i = 0; i < apids; ++i) {
                const uint32_t m = core[(J716F_SPMI_APID_MAP_OFF + 4u * i) / 4u];
                if (!m || ((m >> 8) & 0xFFFu) != J716F_PM8150_PON_PPID) continue;
                const int own = static_cast<int>(cnfg[(J716F_SPMI_CNFG_OWNER_OFF + 4u * i) / 4u] & 7u);
                if (ponApid < 0 || own == 0) {
                    ponApid = static_cast<int>(i);
                    ponOwner = own;
                }
            }
        }
    }
    if (ponApid >= 0) {
        const uint64_t obsPhys = J716F_SPMI_OBSRVR_BASE + J716F_SPMI_OBS_APID_STRIDE * static_cast<uint64_t>(ponApid);
        IOMemoryMap *obsMap = nullptr;
        const uintptr_t obsPage = mapRangeUncached(obsPhys & ~0xFFFULL, 0x1000u, obsMap);
        volatile uint32_t *obs = obsPage ? reinterpret_cast<volatile uint32_t *>(obsPage + (obsPhys & 0xFFFu)) : nullptr;
        if (obs) {
            ponRc = usbSpmiRead8(obs, J716F_PON_SOFT_RB_SPARE, &ponBefore);
            ponAfter = ponBefore;
            if (doWrite && ponRc == 0) {
                if (ponOwner != 0) {
                    ponRc = -2;
                } else {
                    const uint8_t next = static_cast<uint8_t>(
                        (ponBefore & ~J716F_PON_REASON_MASK) |
                        ((ponReason << J716F_PON_REASON_SHIFT) & J716F_PON_REASON_MASK));
                    const uint64_t chPhys = J716F_SPMI_CHNLS_BASE + J716F_SPMI_CHNL_APID_STRIDE * static_cast<uint64_t>(ponApid);
                    IOMemoryMap *chMap = nullptr;
                    volatile uint32_t *ch = reinterpret_cast<volatile uint32_t *>(mapRangeUncached(chPhys, 0x1000u, chMap));
                    if (ch) {
                        ponRc = usbSpmiWrite8(ch, J716F_PON_SOFT_RB_SPARE, next);
                        if (ponRc == 0) {
                            ponRc = usbSpmiRead8(obs, J716F_PON_SOFT_RB_SPARE, &ponAfter);
                            if (ponRc == 0 && ponAfter != next) ponRc = -3;
                        }
                    } else {
                        ponRc = -4;
                    }
                    if (chMap) chMap->release();
                }
            }
        }
        if (obsMap) obsMap->release();
    }
    if (cnfgMap) cnfgMap->release();
    if (coreMap) coreMap->release();

    IOMemoryMap *imemMap = nullptr;
    const uintptr_t imemVa = mapRangeUncached(J716F_IMEM_BASE, J716F_IMEM_SIZE, imemMap);
    if (imemVa) {
        volatile uint32_t *rr = reinterpret_cast<volatile uint32_t *>(imemVa + J716F_IMEM_RESTART_REASON_OFF);
        imemBefore = *rr;
        imemAfter = imemBefore;
        imemRc = 0;
        if (doWrite) {
            *rr = imemReason;
            __asm__ volatile("dsb sy" ::: "memory");
            imemAfter = *rr;
            if (imemAfter != imemReason) imemRc = -3;
        }
    }
    if (imemMap) imemMap->release();

    if (doWrite) {
        snprintf(out, cap, "pon=%02x>%02x(rc=%d,apid=%d,own=%d) imem=%08x>%08x(rc=%d)",
                 ponBefore, ponAfter, ponRc, ponApid, ponOwner, imemBefore, imemAfter, imemRc);
    } else {
        const uint32_t psciVer = static_cast<uint32_t>(usbPsciCall(J716F_PSCI_VERSION, 0));
        const int64_t fReset = static_cast<int64_t>(usbPsciCall(J716F_PSCI_FEATURES, J716F_PSCI_SYSTEM_RESET));
        const int64_t fOff   = static_cast<int64_t>(usbPsciCall(J716F_PSCI_FEATURES, J716F_PSCI_SYSTEM_OFF));
        snprintf(out, cap,
                 "[usb] REBOOT.PROBE: psci=v%x reset=%lld off=%lld pon(apid=%d,own=%d,8f=%02x,rc=%d) imem(65c=%08x,rc=%d)\r\n",
                 psciVer, static_cast<long long>(fReset), static_cast<long long>(fOff),
                 ponApid, ponOwner, ponBefore, ponRc, imemBefore, imemRc);
    }
}

// Pre-mapped MMIO pointers for lockless, allocation-free panic-to-bootloader recovery.
static volatile uint32_t *gPanicPonObs = nullptr;
static volatile uint32_t *gPanicPonChnl = nullptr;
static volatile uint32_t *gPanicImemReason = nullptr;
static volatile uint32_t gPanicBootloaderEnabled = 0;

static void initPanicRebootMappings() {
    unsigned enable = 1u;
    PE_parse_boot_argn("j716f-panic-fb", &enable, sizeof(enable));
    if (!enable) return;

    IOMemoryMap *coreMap = nullptr;
    IOMemoryMap *cnfgMap = nullptr;
    volatile uint32_t *core = reinterpret_cast<volatile uint32_t *>(mapRangeUncached(J716F_SPMI_CORE_BASE, 0x2000u, coreMap));
    volatile uint32_t *cnfg = reinterpret_cast<volatile uint32_t *>(mapRangeUncached(J716F_SPMI_CNFG_BASE, 0x2000u, cnfgMap));
    int ponApid = -1;
    if (core && cnfg) {
        const uint32_t ver = core[0];
        const uint32_t apids = core[1] & 0x7FFu;
        if (ver >= 0x50000000u && ver < 0x70000000u && apids > 0u && apids <= J716F_SPMI_MAX_APIDS) {
            for (uint32_t i = 0; i < apids; ++i) {
                const uint32_t m = core[(J716F_SPMI_APID_MAP_OFF + 4u * i) / 4u];
                if (!m || ((m >> 8) & 0xFFFu) != J716F_PM8150_PON_PPID) continue;
                const int own = static_cast<int>(cnfg[(J716F_SPMI_CNFG_OWNER_OFF + 4u * i) / 4u] & 7u);
                if (own == 0) {
                    ponApid = static_cast<int>(i);
                    break;
                }
            }
        }
    }
    if (cnfgMap) cnfgMap->release();
    if (coreMap) coreMap->release();

    if (ponApid >= 0) {
        IOMemoryMap *obsMap = nullptr;
        IOMemoryMap *chMap = nullptr;
        const uint64_t obsPhys = J716F_SPMI_OBSRVR_BASE + J716F_SPMI_OBS_APID_STRIDE * static_cast<uint64_t>(ponApid);
        const uint64_t chPhys  = J716F_SPMI_CHNLS_BASE  + J716F_SPMI_CHNL_APID_STRIDE * static_cast<uint64_t>(ponApid);
        const uintptr_t obsVa = mapRangeUncached(obsPhys & ~0xFFFULL, 0x1000u, obsMap);
        const uintptr_t chVa  = mapRangeUncached(chPhys, 0x1000u, chMap);
        if (obsVa && chVa) {
            gPanicPonObs  = reinterpret_cast<volatile uint32_t *>(obsVa + (obsPhys & 0xFFFu));
            gPanicPonChnl = reinterpret_cast<volatile uint32_t *>(chVa);
        }
    }
    IOMemoryMap *imemMap = nullptr;
    const uintptr_t imemVa = mapRangeUncached(J716F_IMEM_BASE, J716F_IMEM_SIZE, imemMap);
    if (imemVa) {
        gPanicImemReason = reinterpret_cast<volatile uint32_t *>(imemVa + J716F_IMEM_RESTART_REASON_OFF);
    }
    if (gPanicImemReason) {
        __atomic_store_n(&gPanicBootloaderEnabled, 1u, __ATOMIC_RELEASE);
    }
}

struct UsbTouchGesture {
    uint32_t x1, y1, x2, y2, ms;
};
static volatile uint32_t gUsbTouchBusy = 0;
static UsbTouchGesture gUsbTouchReq = {};

static int scalePxX(uint32_t px) {
    if (px > 2944u) px = 2944u;
    return static_cast<int>((px * 30479u + 1472u) / 2944u);
}

static int scalePxY(uint32_t py) {
    if (py > 1840u) py = 1840u;
    return static_cast<int>((py * 20319u + 920u) / 1840u);
}

static volatile uint32_t gUsbPowerPulseBusy = 0;

static void usbPowerPulseThread(void *, wait_result_t) {
    if (&j716f_buttons_inject_mask) {
        j716f_buttons_inject_mask(1u << 1);
        IOSleep(80);
        j716f_buttons_inject_mask(0u);
    }
    __atomic_store_n(&gUsbPowerPulseBusy, 0u, __ATOMIC_RELEASE);
}

static bool startUsbPowerPulse() {
    if (!&j716f_buttons_inject_mask) return false;
    if (__atomic_exchange_n(&gUsbPowerPulseBusy, 1u, __ATOMIC_ACQ_REL)) return false;
    thread_t th = nullptr;
    if (kernel_thread_start(usbPowerPulseThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
        return true;
    }
    __atomic_store_n(&gUsbPowerPulseBusy, 0u, __ATOMIC_RELEASE);
    return false;
}

static void publishInjectedTouch(unsigned count, int id, int hx, int hy) {
    if (!&native_touch_seq || !&native_touch_count || !&native_touch_xs ||
        !&native_touch_ys || !&native_touch_ids || !&native_touch_published) {
        return;
    }
    uint32_t seq = native_touch_seq;
    if (seq & 1u) ++seq;
    native_touch_seq = seq + 1u;
    __asm__ volatile("dmb ish" ::: "memory");
    if (&tb371fc_touch_letterbox_apply) tb371fc_touch_letterbox_apply(&hx, &hy);
    native_touch_count = count;
    if (count > 0u) {
        native_touch_ids[0] = id;
        native_touch_xs[0]  = hx;
        native_touch_ys[0]  = hy;
    }
    __asm__ volatile("dmb ish" ::: "memory");
    native_touch_seq = seq + 2u;
    native_touch_published();
}

static void usbTouchGestureThread(void *, wait_result_t) {
    const UsbTouchGesture g = gUsbTouchReq;
    if (&native_touch_injecting) {
        __atomic_store_n(&native_touch_injecting, 1u, __ATOMIC_RELEASE);
    }
    const int hx1 = scalePxX(g.x1), hy1 = scalePxY(g.y1);
    const int hx2 = scalePxX(g.x2), hy2 = scalePxY(g.y2);
    const uint32_t steps = (g.ms >= 20u) ? (g.ms / 10u) : 2u;
    for (uint32_t i = 0; i <= steps; ++i) {
        const int hx = hx1 + static_cast<int>((static_cast<int64_t>(hx2 - hx1) * i) / steps);
        const int hy = hy1 + static_cast<int>((static_cast<int64_t>(hy2 - hy1) * i) / steps);
        publishInjectedTouch(1u, 9, hx, hy);
        IOSleep(10);
    }
    publishInjectedTouch(0u, 9, hx2, hy2);
    if (&native_touch_injecting) {
        __atomic_store_n(&native_touch_injecting, 0u, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&gUsbTouchBusy, 0u, __ATOMIC_RELEASE);
}

static bool startUsbTouchGesture(uint32_t x1, uint32_t y1, uint32_t x2, uint32_t y2, uint32_t ms) {
    if (__atomic_exchange_n(&gUsbTouchBusy, 1u, __ATOMIC_ACQ_REL)) return false;
    gUsbTouchReq = {x1, y1, x2, y2, ms};
    thread_t th = nullptr;
    if (kernel_thread_start(usbTouchGestureThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
        return true;
    }
    __atomic_store_n(&gUsbTouchBusy, 0u, __ATOMIC_RELEASE);
    return false;
}

static void replayKernelLog(TerminalSession &s) {
    if (!&PE_j716f_klog_read) {
        s.reply.writeStr("[usb] klog ring unavailable\r\n");
        return;
    }
    s.reply.writeStr("\r\n[usb] === TB-J716F kernel log begin ===\r\n");
    uint64_t seq = 0;
    char chunk[1024];
    for (unsigned iter = 0; iter < 300; ++iter) {
        if (s.reply.freeBytes() < sizeof(chunk) + 256u) break;
        uint64_t nextSeq = seq;
        const uint32_t got = PE_j716f_klog_read(seq, chunk, sizeof(chunk), &nextSeq);
        seq = nextSeq;
        if (got == 0u) break;
        (void)s.reply.write(chunk, got);
    }
    s.klogCursor = seq;
    s.reply.writeStr("\r\n[usb] === TB-J716F kernel log end ===\r\n");
}

static void handleCommand(TerminalSession &s, const char *raw) {
    while (*raw == ' ' || *raw == '\t') ++raw;
    if (!*raw) return;
    char buf[512];

    if (strEq(raw, "ping")) {
        s.reply.writeStr("[usb] PONG TB-J716F\r\n");
    } else if (strEq(raw, "features")) {
        s.reply.writeStr("FEATURES: ping help status info uptime ps cat ls cpufreq battery gpu dpu bl vsync wifi adsp audio smp display touch input usb bootargs log replay log.on log.off screen.snapshot screen.start screen.stop screen.configure reboot reboot.probe poweroff\r\n");
    } else if (strEq(raw, "help")) {
        s.reply.writeStr("Commands: ping status ps [text] cat <path> [offset] ls [dir] cpufreq battery gpu dpu bl [bl.regs | bl.level <0..1023> | bl.init [full|restore]] vsync [1..240] wifi adsp audio [tone ms] smp display touch usb bootargs log log.on log.off screen.snapshot screen.start screen.stop screen.configure reboot [normal|bootloader|recovery|off] reboot.probe poweroff\r\n");
    } else if (strEq(raw, "info") || strEq(raw, "uptime") || strEq(raw, "status")) {
        const uint32_t cpus = &armcpu_smp_running ? armcpu_smp_running : 0u;
        const uint32_t edge = &armcpu_cpu_init_completed ? armcpu_cpu_init_completed : 0u;
        const uint64_t ms = nowMs();
        snprintf(buf, sizeof(buf),
                 "[usb] board=TB-J716F soc=SM8250-AC uptime=%llu.%03llus smp=%u/edge=%u usb_ev=%u rst=%u mps=%u\r\n",
                 static_cast<unsigned long long>(ms / 1000ULL),
                 static_cast<unsigned long long>(ms % 1000ULL),
                 cpus, edge, s.hw.usbEvents, s.hw.usbResets, s.hw.bulkMps);
        s.reply.writeStr(buf);
        if (&j716f_cpufreq_snapshot) {
            j716f_cpufreq_snapshot(buf, sizeof(buf));
            s.reply.writeStr(buf);
        }
        if (&j716f_battery_snapshot) {
            j716f_battery_snapshot(buf, sizeof(buf));
            s.reply.writeStr(buf);
        }
        snprintf(buf, sizeof(buf),
                 "[usb] FB: stage=%u frames=%u swap=%u/%u xfer=%u clients=%u fb_gpu=%u gop_gpu=%llu/%llu fb=%u\r\n",
                 &j716f_legacy_stage ? j716f_legacy_stage : 0u,
                 &j716f_legacy_frame_count ? j716f_legacy_frame_count : 0u,
                 &j716f_legacy_swap_accepted ? j716f_legacy_swap_accepted : 0u,
                 &j716f_legacy_swap_rejected ? j716f_legacy_swap_rejected : 0u,
                 &j716f_legacy_transfer_calls ? j716f_legacy_transfer_calls : 0u,
                 &j716f_legacy_client_calls ? j716f_legacy_client_calls : 0u,
                 &j716f_legacy_gpu_handoff_ready ? j716f_legacy_gpu_handoff_ready : 0u,
                 static_cast<unsigned long long>(&native_gop_gpu_offers ? native_gop_gpu_offers : 0ULL),
                 static_cast<unsigned long long>(&native_gop_gpu_completions ? native_gop_gpu_completions : 0ULL),
                 &j716f_legacy_gpu_fallbacks ? j716f_legacy_gpu_fallbacks : 0u);
        s.reply.writeStr(buf);
        snprintf(buf, sizeof(buf),
                 "[usb] DATA: state=%u gpt=%u first_lba=%llu present=%llu\r\n",
                 &native_data_persist_state ? native_data_persist_state : 0u,
                 &native_data_persist_gpt ? native_data_persist_gpt : 0xffu,
                 static_cast<unsigned long long>(&native_data_persist_first_lba ? native_data_persist_first_lba : 0ULL),
                 static_cast<unsigned long long>(&native_data_persist_present ? native_data_persist_present : 0ULL));
        s.reply.writeStr(buf);
        snprintf(buf, sizeof(buf),
                 "[usb] INPUT: touch_stage=%u strokes=%u hid_touch=%u hid_btn=%u btn_mask=0x%x btn_chg=%u\r\n",
                 &native_touch_stage ? native_touch_stage : 0u,
                 &native_touch_stroke_count ? native_touch_stroke_count : 0u,
                 &j716f_hid_events ? j716f_hid_events[6] : 0u,
                 &j716f_hid_events ? j716f_hid_events[4] : 0u,
                 &j716f_buttons_mask ? j716f_buttons_mask : 0u,
                 &j716f_buttons_changes ? j716f_buttons_changes : 0u);
        s.reply.writeStr(buf);
    } else if (strEq(raw, "cpufreq") || strEq(raw, "cpu.freq")) {
        if (&j716f_cpufreq_snapshot) {
            j716f_cpufreq_snapshot(buf, sizeof(buf));
            s.reply.writeStr(buf);
        } else {
            snprintf(buf, sizeof(buf), "[usb] CPUFREQ: stage=%u d0=%u d1=%u d2=%u l3=%u MHz\r\n",
                     &j716f_cpufreq_stage ? j716f_cpufreq_stage : 0u,
                     &j716f_cpufreq_mhz ? j716f_cpufreq_mhz[0] : 0u,
                     &j716f_cpufreq_mhz ? j716f_cpufreq_mhz[1] : 0u,
                     &j716f_cpufreq_mhz ? j716f_cpufreq_mhz[2] : 0u,
                     &j716f_cpufreq_mhz ? j716f_cpufreq_mhz[3] : 0u);
            s.reply.writeStr(buf);
        }
    } else if (strEq(raw, "battery") || strEq(raw, "battery.status")) {
        if (&j716f_battery_snapshot) {
            j716f_battery_snapshot(buf, sizeof(buf));
            s.reply.writeStr(buf);
        } else {
            s.reply.writeStr("[usb] BATTERY: unavailable\r\n");
        }
    } else if (strEq(raw, "gpu") || strEq(raw, "gpu.status")) {
        if (&j716f_gpu_snapshot) {
            static char gbuf[24576];
            j716f_gpu_snapshot(gbuf, sizeof(gbuf));
            s.reply.writeStr(gbuf);
        } else {
            s.reply.writeStr("[usb] GPU: unavailable\r\n");
        }
    } else if (strEq(raw, "smp")) {
        snprintf(buf, sizeof(buf), "[usb] SMP: running=%u edge_init=%u\r\n",
                 &armcpu_smp_running ? armcpu_smp_running : 0u,
                 &armcpu_cpu_init_completed ? armcpu_cpu_init_completed : 0u);
        s.reply.writeStr(buf);
        if (&armcpu_smp_step && &armcpu_smp_fail) {
            snprintf(buf, sizeof(buf),
                     "[usb] SMP step=[%u %u %u %u %u %u %u %u] fail=[%u %u %u %u %u %u %u %u]\r\n",
                     armcpu_smp_step[0], armcpu_smp_step[1], armcpu_smp_step[2], armcpu_smp_step[3],
                     armcpu_smp_step[4], armcpu_smp_step[5], armcpu_smp_step[6], armcpu_smp_step[7],
                     armcpu_smp_fail[0], armcpu_smp_fail[1], armcpu_smp_fail[2], armcpu_smp_fail[3],
                     armcpu_smp_fail[4], armcpu_smp_fail[5], armcpu_smp_fail[6], armcpu_smp_fail[7]);
            s.reply.writeStr(buf);
        }
        if (&sheng_cpu_idle_mach) {
            snprintf(buf, sizeof(buf),
                     "[usb] IDLE(Mticks): [%llu %llu %llu %llu | %llu %llu %llu | %llu]\r\n",
                     static_cast<unsigned long long>(sheng_cpu_idle_mach(0) / 1000000ULL),
                     static_cast<unsigned long long>(sheng_cpu_idle_mach(1) / 1000000ULL),
                     static_cast<unsigned long long>(sheng_cpu_idle_mach(2) / 1000000ULL),
                     static_cast<unsigned long long>(sheng_cpu_idle_mach(3) / 1000000ULL),
                     static_cast<unsigned long long>(sheng_cpu_idle_mach(4) / 1000000ULL),
                     static_cast<unsigned long long>(sheng_cpu_idle_mach(5) / 1000000ULL),
                     static_cast<unsigned long long>(sheng_cpu_idle_mach(6) / 1000000ULL),
                     static_cast<unsigned long long>(sheng_cpu_idle_mach(7) / 1000000ULL));
            s.reply.writeStr(buf);
        }
    } else if (strEq(raw, "bootargs")) {
        s.reply.writeStr("[usb] bootargs=");
        s.reply.writeStr(PE_boot_args());
        s.reply.writeStr("\r\n");
    } else if (strEq(raw, "display")) {
        PE_Video v = {};
        (void)PE_current_console(&v);
        snprintf(buf, sizeof(buf),
                 "[usb] FB: stage=%u gop=%lux%lu base=0x%lx row=%lu frames=%u swap=%u/%u xfer=%u clients=%u fb_gpu=%u gop_gpu=%llu/%llu fb=%u\r\n",
                 &j716f_legacy_stage ? j716f_legacy_stage : 0u,
                 v.v_width, v.v_height, v.v_baseAddr, v.v_rowBytes,
                 &j716f_legacy_frame_count ? j716f_legacy_frame_count : 0u,
                 &j716f_legacy_swap_accepted ? j716f_legacy_swap_accepted : 0u,
                 &j716f_legacy_swap_rejected ? j716f_legacy_swap_rejected : 0u,
                 &j716f_legacy_transfer_calls ? j716f_legacy_transfer_calls : 0u,
                 &j716f_legacy_client_calls ? j716f_legacy_client_calls : 0u,
                 &j716f_legacy_gpu_handoff_ready ? j716f_legacy_gpu_handoff_ready : 0u,
                 static_cast<unsigned long long>(&native_gop_gpu_offers ? native_gop_gpu_offers : 0ULL),
                 static_cast<unsigned long long>(&native_gop_gpu_completions ? native_gop_gpu_completions : 0ULL),
                 &j716f_legacy_gpu_fallbacks ? j716f_legacy_gpu_fallbacks : 0u);
        s.reply.writeStr(buf);
        if (&native_legacy_direct) {
            snprintf(buf, sizeof(buf),
                     "[usb] DIRECT: flips=%u mapped=%u mapfail=%u late50=%u latch_max_us=%u latch_mean_us=%u letgo=%u "
                     "copyfb=%u bootfb=%u held=%u wait_mean_us=%u wait_max_us=%u wait250=%u wait8=%u\r\n",
                     native_legacy_direct[0], native_legacy_direct[1], native_legacy_direct[2],
                     native_legacy_direct[3], native_legacy_direct[4],
                     native_legacy_direct[0] ? native_legacy_direct[5] / native_legacy_direct[0] : 0u,
                     native_legacy_direct[6], native_legacy_direct[7], native_legacy_direct[8],
                     native_legacy_direct[9],
                     native_legacy_direct[9] ? native_legacy_direct[10] / native_legacy_direct[9] : 0u,
                     native_legacy_direct[11], native_legacy_direct[12], native_legacy_direct[13]);
            s.reply.writeStr(buf);
        }
        /* TB371FC: the timing the bootloader left in the two display interfaces (qcom,sde-intf-off 0x6b000 and
         * 0x6b800), read only. HSYNC_CTL holds hsync_period << 16; VSYNC_PERIOD_F0 holds the pixels per frame
         * (vsync_period * hsync_period): 1745 * 2050 = 3577250 is the panel's 120 Hz mode, twice that its 60 Hz.
         * FRAME_LINE_COUNT_EN bit 0, when the bootloader left it set, makes FRAME_COUNT advance once per frame, so
         * two readings a known time apart give the refresh rate the panel really runs at. */
        static IOMemoryMap *intfMaps[2] = {};
        static volatile uint32_t *intfVa[2] = {};
        for (unsigned n = 0; n < 2 && !intfVa[n]; ++n) {
            IODeviceMemory *memory = IODeviceMemory::withRange(0xAE6B000ull + 0x800ull * n, 0x2B8);
            if (!memory) break;
            intfMaps[n] = memory->map(kIOMapAnywhere | kIOMapInhibitCache);
            memory->release();
            intfVa[n] = intfMaps[n]
                ? reinterpret_cast<volatile uint32_t *>(static_cast<uintptr_t>(intfMaps[n]->getVirtualAddress()))
                : nullptr;
        }
        if (intfVa[0] && intfVa[1]) {
            snprintf(buf, sizeof(buf),
                     "[usb] INTF: intf0 hctl=0x%x vperiod=%u vstart=%u vend=%u fcen=0x%x fcnt=%u | "
                     "intf1 hctl=0x%x vperiod=%u vstart=%u vend=%u fcen=0x%x fcnt=%u\r\n",
                     intfVa[0][0x008 >> 2], intfVa[0][0x00C >> 2], intfVa[0][0x01C >> 2], intfVa[0][0x024 >> 2],
                     intfVa[0][0x0A8 >> 2], intfVa[0][0x0AC >> 2],
                     intfVa[1][0x008 >> 2], intfVa[1][0x00C >> 2], intfVa[1][0x01C >> 2], intfVa[1][0x024 >> 2],
                     intfVa[1][0x0A8 >> 2], intfVa[1][0x0AC >> 2]);
            s.reply.writeStr(buf);
        }
    } else if (strStarts(raw, "clock.set ")) {
        /* No network means no time sync: the clock is set from the host, in seconds since 1970. */
        bool ok1 = false;
        const char *p = raw + 10;
        const uint32_t secs = parseUint(p, &ok1);
        if (!ok1) {
            s.reply.writeStr("[usb] CLOCK: usage: clock.set <seconds since 1970>\r\n");
        } else {
            clock_set_calendar_microtime(static_cast<clock_sec_t>(secs), 0u);
            snprintf(buf, sizeof(buf), "[usb] CLOCK: calendar set to %u\r\n", secs);
            s.reply.writeStr(buf);
        }
    } else if (strStarts(raw, "touch.rate")) {
        // touch.rate N: movement report cap in Hz (0 = every change), A/B without a reflash.
        bool ok = false;
        const char *p = raw + 10;
        const uint32_t hz = parseUint(p, &ok);
        if (ok && hz <= 1000u && &tb371fc_touch_set_rate) tb371fc_touch_set_rate(hz);
        snprintf(buf, sizeof(buf), "[usb] TOUCH: rate=%u (movement reports per second, 0 = every change)\r\n",
                 &tb371fc_touch_get_rate ? tb371fc_touch_get_rate() : 0u);
        s.reply.writeStr(buf);
    } else if (strEq(raw, "touch") || strEq(raw, "input") || strEq(raw, "input.status")) {
        snprintf(buf, sizeof(buf),
                 "[usb] TOUCH: stage=%u strokes=%u btn_mask=0x%x btn_chg=%u btn_err=%d\r\n",
                 &native_touch_stage ? native_touch_stage : 0u,
                 &native_touch_stroke_count ? native_touch_stroke_count : 0u,
                 &j716f_buttons_mask ? j716f_buttons_mask : 0u,
                 &j716f_buttons_changes ? j716f_buttons_changes : 0u,
                 &j716f_buttons_error ? j716f_buttons_error : 0);
        s.reply.writeStr(buf);
        if (&j716f_hid_events) {
            snprintf(buf, sizeof(buf), "[usb] HID ev=[%u %u %u %u %u %u %u %u]\r\n",
                     j716f_hid_events[0], j716f_hid_events[1], j716f_hid_events[2], j716f_hid_events[3],
                     j716f_hid_events[4], j716f_hid_events[5], j716f_hid_events[6], j716f_hid_events[7]);
            s.reply.writeStr(buf);
        }
        if (&tb371fc_touch_snapshot) {
            tb371fc_touch_snapshot(buf, sizeof(buf));
            s.reply.writeStr(buf);
        }
        if (&native_touch_rows) {
            for (unsigned i = 0; i < 4; ++i) {
                if (!native_touch_rows[i][0]) continue;
                snprintf(buf, sizeof(buf), "[usb] TOUCH[%u]: %s\r\n", i, native_touch_rows[i]);
                s.reply.writeStr(buf);
            }
        }
    } else if (strEq(raw, "usb") || strEq(raw, "usb.status")) {
        snprintf(buf, sizeof(buf),
                 "[usb] USB: cfg=%u mps=%u dtr=%u phy=%u smmu_bank=%u smr=0x%08x s2cr=0x%08x dsts=0x%08x gctl=0x%08x dctl=0x%08x qcfg=0x%08x qhs=0x%08x ev=%u rst=%u\r\n",
                 s.hw.configured, s.hw.bulkMps, s.hw.lineState & 1u, s.hw.phyInitMode,
                 s.hw.smmuBank, s.hw.smmuOrigSmr, s.hw.smmuOrigS2cr,
                 s.hw.rd(DWC3_DSTS), s.hw.rd(DWC3_GCTL), s.hw.rd(DWC3_DCTL),
                 s.hw.rd(QSCRATCH_GENERAL_CFG), s.hw.rd(QSCRATCH_HS_PHY_CTRL),
                 s.hw.usbEvents, s.hw.usbResets);
        s.reply.writeStr(buf);
    } else if (strEq(raw, "log") || strEq(raw, "replay")) {
        replayKernelLog(s);
    } else if (strEq(raw, "log.on")) {
        s.logStreamEnabled = true;
        s.reply.writeStr("[usb] live kernel log streaming enabled\r\n");
    } else if (strEq(raw, "log.off")) {
        s.logStreamEnabled = false;
        s.reply.writeStr("[usb] live kernel log streaming disabled\r\n");
    } else if (strEq(raw, "screen.snapshot")) {
        (void)usbCaptureAndQueueGsc1(s.screen, s.reply, true);
    } else if (strEq(raw, "screen.start")) {
        s.screen.streaming = true;
        s.screen.nextFrameTick = 0;
        s.reply.writeStr("[usb] SCREEN: streaming enabled\r\n");
    } else if (strEq(raw, "screen.stop")) {
        s.screen.streaming = false;
        usbQueueGsc1Stop(s.screen, s.reply);
        s.reply.writeStr("[usb] SCREEN: streaming stopped\r\n");
    } else if (strStarts(raw, "screen.configure")) {
        const char *p = raw + 16;
        bool ok1 = false, ok2 = false;
        const uint32_t edge = parseUint(p, &ok1);
        const uint32_t fps  = parseUint(p, &ok2);
        if (ok1 && edge >= 160u && edge <= 2780u) s.screen.maxEdge = edge;
        if (ok2 && fps >= 1u && fps <= 30u) s.screen.maxFps = fps;
        snprintf(buf, sizeof(buf), "[usb] SCREEN: configured max_size=%u max_fps=%u\r\n",
                 s.screen.maxEdge, s.screen.maxFps);
        s.reply.writeStr(buf);
    } else if (strEq(raw, "reboot.probe")) {
        usbRebootModeOp(false, 0u, 0u, buf, sizeof(buf));
        s.reply.writeStr(buf);
    } else if (strEq(raw, "reboot") || strEq(raw, "reboot normal") ||
               strEq(raw, "reboot bootloader") || strEq(raw, "reboot fastboot") ||
               strEq(raw, "reboot recovery") ||
               strEq(raw, "reboot off") || strEq(raw, "poweroff") || strEq(raw, "shutdown")) {
        uint8_t action = kRebootNormal;
        uint8_t ponReason = J716F_PON_REASON_NORMAL;
        uint32_t imemReason = J716F_IMEM_REASON_NORMAL;
        const char *modeName = "normal";
        if (strEq(raw, "reboot bootloader") || strEq(raw, "reboot fastboot")) {
            action = kRebootBootloader;
            ponReason = J716F_PON_REASON_BOOTLOADER;
            imemReason = J716F_IMEM_REASON_BOOTLOADER;
            modeName = "bootloader";
        } else if (strEq(raw, "reboot recovery")) {
            action = kRebootRecovery;
            ponReason = J716F_PON_REASON_RECOVERY;
            imemReason = J716F_IMEM_REASON_RECOVERY;
            modeName = "recovery";
        } else if (strEq(raw, "reboot off") || strEq(raw, "poweroff") || strEq(raw, "shutdown")) {
            action = kRebootPoweroff;
            modeName = "poweroff";
        }
        s.screen.streaming = false;
        s.hw.needReplay    = false;
        s.reply.reset();
        char diag[256] = {};
        if (action == kRebootPoweroff) {
            snprintf(buf, sizeof(buf), "[usb] REBOOT: mode=poweroff executing PSCI_SYSTEM_OFF\r\n");
        } else {
            usbRebootModeOp(true, ponReason, imemReason, diag, sizeof(diag));
            snprintf(buf, sizeof(buf), "[usb] REBOOT: mode=%s %s executing PSCI_SYSTEM_RESET\r\n", modeName, diag);
        }
        s.pendingRebootAction = action;
        IOLog("[J716F usb] %s\n", buf);
        s.reply.writeStr(buf);
    } else if (strEq(raw, "ps") || strStarts(raw, "ps ")) {
        /* The live process table, one "pid name" per line (kernel side: j716f-proc-churn.patch); `ps text` keeps only the names
         * holding the text. Lines go out while the reply ring has room. */
        static char pbuf[16384];
        int used = 0;
        unsigned lines = 0;
        if (&j716f_proc_list) used = j716f_proc_list(pbuf, static_cast<int>(sizeof(pbuf)), raw[2] ? raw + 3 : "");
        for (int at = 0; at < used && s.reply.freeBytes() > 64u; ++lines) {
            int end = at;
            while (end < used && pbuf[end] != '\n') ++end;
            if (end < used) ++end;
            (void)s.reply.write(pbuf + at, static_cast<uint32_t>(end - at));
            at = end;
        }
        snprintf(buf, sizeof(buf), "[usb] PS: %u processes listed%s\r\n", lines, &j716f_proc_list ? "" : " (unavailable)");
        s.reply.writeStr(buf);
    } else if (strStarts(raw, "cat ")) {
        /* One page of a file (`cat <path> [offset]`, 128 KB): iPadOS has no shell, so a crash report is read page by page by
         * the host. The page follows its header verbatim; `len` says how many bytes to take, so any content survives. */
        static char fbuf[131072];
        char path[256] = {};
        const char *p = raw + 4;
        unsigned n = 0;
        bool ok = false;
        while (*p && *p != ' ' && n + 1u < sizeof(path)) path[n++] = *p++;
        if (!&j716f_file_read) {
            s.reply.writeStr("[usb] CAT: unavailable\r\n");
        } else if (!n) {
            s.reply.writeStr("[usb] usage: cat <path> [offset]\r\n");
        } else {
            const uint32_t offset = *p ? parseUint(p, &ok) : 0u;
            long long size = 0;
            path[n] = '\0';
            const int got = j716f_file_read(path, offset, fbuf, static_cast<int>(sizeof(fbuf)), &size);
            if (got < 0) {
                snprintf(buf, sizeof(buf), "[usb] CAT: %s err=%d\r\n", path, -got);
                s.reply.writeStr(buf);
            } else {
                const uint32_t len = static_cast<uint32_t>(got);
                snprintf(buf, sizeof(buf), "[usb] CAT: %s size=%lld offset=%u len=%u\r\n[usb] CAT-BEGIN\r\n",
                         path, size, offset, len);
                s.reply.writeStr(buf);
                if (s.reply.freeBytes() > len + 64u) (void)s.reply.write(fbuf, len);
                s.reply.writeStr("\r\n[usb] CAT-END\r\n");
            }
        }
    } else if (strEq(raw, "ls") || strStarts(raw, "ls ")) {
        /* A directory listing: "kind name" lines (d directory, l symlink, - file), cut short when the buffer is full. */
        static char lbuf[65536];
        const char *path = raw[2] ? raw + 3 : "/";
        if (!&j716f_dir_list) {
            s.reply.writeStr("[usb] LS: unavailable\r\n");
        } else {
            lbuf[0] = '\0';
            const int result = j716f_dir_list(path, lbuf, static_cast<int>(sizeof(lbuf)));
            if (result < 0) {
                snprintf(buf, sizeof(buf), "[usb] LS: %s err=%d\r\n", path, -result);
                s.reply.writeStr(buf);
            } else {
                s.reply.writeStr(lbuf);
                snprintf(buf, sizeof(buf), "[usb] LS: %s%s\r\n", path, result ? " (listing cut short)" : "");
                s.reply.writeStr(buf);
            }
        }
    } else if (strEq(raw, "dpu") || strEq(raw, "dpu.status")) {
        /* Direct scanout state (dpu-scanout=2): pipes, controller, display SMMU bank, and the flip/wait counters. */
        static char dbuf[8192];
        if (&j716f_dpu_snapshot) {
            dbuf[0] = '\0';
            j716f_dpu_snapshot(dbuf, sizeof(dbuf));
            s.reply.writeStr(dbuf);
        } else {
            s.reply.writeStr("[usb] DPU: unavailable\r\n");
        }
    } else if (strEq(raw, "bl") || strEq(raw, "backlight.status")) {
        /* Backlight service: stage, impersonation, last level/goal, and the setProperties trace. */
        static char blbuf[4096];
        if (&j716f_backlight_snapshot) {
            blbuf[0] = '\0';
            j716f_backlight_snapshot(blbuf, sizeof(blbuf));
            s.reply.writeStr(blbuf);
        } else {
            s.reply.writeStr("[usb] BACKLIGHT: unavailable\r\n");
        }
        /* KTZ8866 I2C backlight stage (opt-in: tb371-bl-level / tb371-bl / bl commands). */
        if (&tb371fc_ktz8866_snapshot) {
            static char kbuf[512];
            kbuf[0] = '\0';
            tb371fc_ktz8866_snapshot(kbuf, sizeof(kbuf));
            s.reply.writeStr(kbuf);
        }
    } else if (strEq(raw, "bl.regs")) {
        /* Raw KTZ8866 registers 0x01..0x15 of both chips; brings the buses up on demand. */
        if (!&tb371fc_ktz8866_regs) {
            s.reply.writeStr("[usb] BLREGS: unavailable\r\n");
        } else {
            static char rbuf[4096];
            rbuf[0] = '\0';
            const int rc = tb371fc_ktz8866_regs(rbuf, sizeof(rbuf));
            s.reply.writeStr(rbuf);
            snprintf(buf, sizeof(buf), "[usb] BLREGS: rc=%d (%s)\r\n", rc,
                     rc == 0 ? "both chips read" : (rc == -3 ? "a chip failed" : "not taken"));
            s.reply.writeStr(buf);
        }
    } else if (strStarts(raw, "bl.level")) {
        /* Set the KTZ8866 brightness pair; N is the iOS 0..1023 scale. */
        unsigned level = 0;
        bool ok1 = false;
        if (strStarts(raw, "bl.level ")) {
            const char *p = raw + 9;
            level = parseUint(p, &ok1);
        }
        if (!&tb371fc_ktz8866_set) {
            s.reply.writeStr("[usb] BLLEVEL: unavailable\r\n");
        } else if (!ok1) {
            s.reply.writeStr("[usb] usage: bl.level <0..1023>\r\n");
        } else if (level > 1023u) {
            s.reply.writeStr("[usb] BLLEVEL: level out of range (0..1023)\r\n");
        } else {
            const int rc = tb371fc_ktz8866_set(level);
            snprintf(buf, sizeof(buf), "[usb] BLLEVEL: level=%u rc=%d (%s)\r\n", level, rc,
                     rc == 0 ? "applied"
                             : (rc == -1 ? "bring-up failed"
                                         : (rc == -2 ? "a job is already running"
                                                     : (rc == -3 ? "init skipped (a job stayed busy)"
                                                                 : (rc == -4 ? "refused: no verified init on both chips (run bl.init)"
                                                                             : "level job failed")))));
            s.reply.writeStr(buf);
        }
    } else if (strEq(raw, "bl.init") || strStarts(raw, "bl.init ")) {
        /* Stage the TB371FC-aligned init: "bl.init" writes ONLY BL_CFG1 0x02=0xDA (one register, exactly one attributable
         * bit vs the boot loader's 0xCA), "bl.init full" adds BL_OPTION2 0x11=0x37. Each run snapshots 0x01..0x15 first
         * (the boot image is captured once per boot; later runs reuse it), writes, re-reads and compares, and the verdict
         * is joint: a mismatch on either chip - or a chip failing on the bus - rewrites the boot values on BOTH chips, so
         * the half-panels never sit in different dimming modes; init_restored is set only after the rewrite re-verifies.
         * "bl.init restore" rewrites the boot values with no snapshot and no compare - the undo for a sequence that reads
         * back fine but misbehaves (the other undo is a reboot). The boot-arg and bl.level paths run stage 1 once on their
         * own before their first brightness write. */
        const bool haveSub = strStarts(raw, "bl.init ");
        const char *sub = haveSub ? raw + 8 : "";
        const bool isFull = haveSub && strEq(sub, "full");
        const bool isRestore = haveSub && strEq(sub, "restore");
        if ((!&tb371fc_ktz8866_init_seq && !isRestore) || (isRestore && !&tb371fc_ktz8866_init_restore)) {
            s.reply.writeStr("[usb] BLINIT: unavailable\r\n");
        } else if (haveSub && !isFull && !isRestore) {
            s.reply.writeStr("[usb] usage: bl.init [full|restore]\r\n");
        } else if (isRestore) {
            const int rc = tb371fc_ktz8866_init_restore();
            snprintf(buf, sizeof(buf), "[usb] BLINIT: restore rc=%d (%s)\r\n", rc,
                     rc == 0 ? "boot values rewritten and re-verified on both chips"
                             : (rc == -1 ? "bring-up failed"
                                         : (rc == -2 ? "a job is already running"
                                                     : (rc == -3 ? "no boot snapshot (run bl.init first)"
                                                                 : "restore failed"))));
            s.reply.writeStr(buf);
        } else {
            const int rc = tb371fc_ktz8866_init_seq(isFull ? 1u : 0u);
            snprintf(buf, sizeof(buf), "[usb] BLINIT%s: rc=%d (%s)\r\n", isFull ? " FULL" : "", rc,
                     rc == 0 ? "both chips verified"
                             : (rc == -1 ? "bring-up failed"
                                         : (rc == -2 ? "skipped: a job stayed busy"
                                                     : (rc == -3 ? "mismatch: boot values rewritten on both chips"
                                                                 : (rc == -4 ? "bus error (partial state possible, see bl.regs)"
                                                                             : "no engine ready")))));
            s.reply.writeStr(buf);
        }
    } else if (strEq(raw, "vsync") || strStarts(raw, "vsync ")) {
        /* Runtime refresh pacing (60/120 Hz A/B without a reflash): bare "vsync" reports the vsync=<Hz> boot argument,
         * the display probe's runtime override (j716f_vsync_hz, its strong native_legacy_refresh_hz hands it to
         * startVsync and getRefreshAttributes until the next boot) and vsync-fixed; "vsync <1..240>" stores the
         * override and applies it through the core's native_legacy_set_vsync_hz (gated on the display's work loop: the
         * tick interval changes for the next deadline, an armed tick moves one full new interval out, and the family
         * republishes the refresh properties the render server paces by). rc is that setter's IOReturn. */
        const bool hasArg = strStarts(raw, "vsync ");
        unsigned hz = 0;
        bool ok1 = false;
        if (hasArg) {
            const char *p = raw + 6;
            hz = parseUint(p, &ok1);
        }
        unsigned bootHz = 0u, fixed = 0u;
        (void)PE_parse_boot_argn("vsync", &bootHz, sizeof(bootHz));
        (void)PE_parse_boot_argn("vsync-fixed", &fixed, sizeof(fixed));
        if (hasArg && (!ok1 || hz < 1u || hz > 240u)) {
            s.reply.writeStr("[usb] usage: vsync [1..240]\r\n");
        } else if (hasArg && (!&native_legacy_set_vsync_hz || !&j716f_vsync_hz)) {
            s.reply.writeStr("[usb] VSYNC: not supported (core setter or probe override absent)\r\n");
        } else if (hasArg) {
            j716f_vsync_hz = hz;
            const int rc = static_cast<int>(native_legacy_set_vsync_hz(hz));
            snprintf(buf, sizeof(buf), "[usb] VSYNC: boot=%u rt=%u fixed=%u rc=%d (%s)\r\n",
                     bootHz, j716f_vsync_hz, fixed, rc, rc == 0 ? "applied" : "rejected");
            s.reply.writeStr(buf);
        } else {
            const bool runtime = (&native_legacy_set_vsync_hz && &j716f_vsync_hz);
            snprintf(buf, sizeof(buf), "[usb] VSYNC: boot=%u rt=%u fixed=%u%s\r\n",
                     bootHz, runtime ? j716f_vsync_hz : 0u, fixed,
                     runtime ? "" : " (runtime pacing unavailable)");
            s.reply.writeStr(buf);
        }
    } else if (strEq(raw, "wifi") || strEq(raw, "wifi.status")) {
        if (&j716f_wifi_snapshot && &tb371_wifi_stats && tb371_wifi_stats[0] != 0u) {
            static char wbuf[24576];
            wbuf[0] = '\0';
            j716f_wifi_snapshot(wbuf, sizeof(wbuf));
            s.reply.writeStr(wbuf);
        } else if (&tb371fc_wifi_snapshot) {
            char wbuf[1024];
            tb371fc_wifi_snapshot(wbuf, sizeof(wbuf));
            s.reply.writeStr(wbuf);
        } else {
            s.reply.writeStr("[usb] WIFI: unavailable\r\n");
        }
    } else if (strEq(raw, "wifi.log")) {
        if (&j716f_wifi_log) {
            static char wlbuf[65536];
            wlbuf[0] = '\0';
            j716f_wifi_log(wlbuf, sizeof(wlbuf));
            s.reply.writeStr(wlbuf);
        } else {
            s.reply.writeStr("[usb] WIFILOG: unavailable\r\n");
        }
    } else if (strEq(raw, "wifi.probe") || strStarts(raw, "wifi.probe ")) {
        uint32_t mode = 5u;
        if (strStarts(raw, "wifi.probe ")) {
            const char *p = raw + 11;
            bool ok1 = false;
            const uint32_t parsed = parseUint(p, &ok1);
            if (ok1) mode = parsed;
        }
        if (!&tb371fc_wifi_request_mode) {
            s.reply.writeStr("[usb] WIFI: probe unavailable\r\n");
        } else if (mode < 1u || mode > 5u) {
            s.reply.writeStr("[usb] usage: wifi.probe [1..5]\r\n");
        } else {
            const bool ok = tb371fc_wifi_request_mode(mode);
            snprintf(buf, sizeof(buf), "[usb] WIFI: probe mode=%u %s\r\n",
                     mode, ok ? "started" : "busy");
            s.reply.writeStr(buf);
        }
    } else if (strEq(raw, "adsp") || strEq(raw, "adsp.status")) {
        if (&tb371fc_adsp_snapshot) {
            char abuf[512];
            abuf[0] = '\0';
            tb371fc_adsp_snapshot(abuf, sizeof(abuf));
            s.reply.writeStr("[usb] ");
            s.reply.writeStr(abuf);
            s.reply.writeStr("\r\n");
        } else {
            s.reply.writeStr("[usb] ADSP: unavailable\r\n");
        }
    } else if (strEq(raw, "adsp.start")) {
        if (&tb371fc_adsp_trigger_start) {
            const bool ok = tb371fc_adsp_trigger_start();
            s.reply.writeStr(ok ? "[usb] ADSP: start triggered\r\n" : "[usb] ADSP: already started or not surveyed\r\n");
        } else {
            s.reply.writeStr("[usb] ADSP: start unavailable\r\n");
        }
    } else if (strEq(raw, "audio") || strEq(raw, "audio.status")) {
        if (&tb371fc_smartpa_snapshot) {
            char pbuf[512];
            pbuf[0] = '\0';
            tb371fc_smartpa_snapshot(pbuf, sizeof(pbuf));
            s.reply.writeStr("[usb] ");
            s.reply.writeStr(pbuf);
            s.reply.writeStr("\r\n");
        } else {
            s.reply.writeStr("[usb] PA: unavailable\r\n");
        }
        if (&tb371fc_audio_snapshot) {
            char abuf[512];
            abuf[0] = '\0';
            tb371fc_audio_snapshot(abuf, sizeof(abuf));
            s.reply.writeStr("[usb] ");
            s.reply.writeStr(abuf);
            s.reply.writeStr("\r\n");
        } else {
            s.reply.writeStr("[usb] AUDIO: unavailable\r\n");
        }
    } else if (strEq(raw, "bt") || strEq(raw, "bt.status")) {
        if (&tb371fc_bt_snapshot) {
            char bbuf[1024];
            bbuf[0] = '\0';
            tb371fc_bt_snapshot(bbuf, sizeof(bbuf));
            s.reply.writeStr("[usb] ");
            s.reply.writeStr(bbuf);
            s.reply.writeStr("\r\n");
        } else {
            s.reply.writeStr("[usb] BT: unavailable\r\n");
        }
    } else if (strEq(raw, "pa.dump")) {
        if (&tb371fc_smartpa_dump) {
            char dbuf[2048];
            dbuf[0] = '\0';
            tb371fc_smartpa_dump(dbuf, sizeof(dbuf));
            s.reply.writeStr(dbuf);
        } else {
            s.reply.writeStr("[usb] PA: dump unavailable\r\n");
        }
    } else if (strStarts(raw, "pa.rw ")) {
        auto parseHex = [](const char *&p, bool *ok) -> uint32_t {
            while (*p == ' ' || *p == '\t') ++p;
            if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) p += 2;
            uint32_t v = 0;
            bool any = false;
            while (*p) {
                char c = *p;
                uint32_t d = 0;
                if (c >= '0' && c <= '9') d = static_cast<uint32_t>(c - '0');
                else if (c >= 'a' && c <= 'f') d = static_cast<uint32_t>(c - 'a' + 10);
                else if (c >= 'A' && c <= 'F') d = static_cast<uint32_t>(c - 'A' + 10);
                else break;
                v = (v << 4) | d;
                any = true;
                ++p;
            }
            if (ok) *ok = any;
            return v;
        };
        const char *p = raw + 6;
        bool ok1 = false, ok2 = false, ok3 = false;
        const uint32_t addr = parseHex(p, &ok1);
        const uint32_t reg  = parseHex(p, &ok2);
        const uint32_t val  = parseHex(p, &ok3);
        if (!ok1 || !ok2 || !&tb371fc_smartpa_rw) {
            s.reply.writeStr("[usb] usage: pa.rw <addr_hex> <reg_hex> [val_hex]\r\n");
        } else {
            uint16_t rb = 0;
            const bool ok = tb371fc_smartpa_rw(static_cast<uint8_t>(addr), static_cast<uint8_t>(reg),
                                               ok3, static_cast<uint16_t>(val), &rb);
            snprintf(buf, sizeof(buf), "[usb] PA: %s 0x%02x[0x%02x] -> 0x%04x (%s)\r\n",
                     ok3 ? "wr" : "rd", addr & 0xffu, reg & 0xffu, rb, ok ? "ok" : "err");
            s.reply.writeStr(buf);
        }
    } else if (strEq(raw, "audio tone") || strStarts(raw, "audio tone ")) {
        uint32_t ms = 1200u;
        if (strStarts(raw, "audio tone ")) {
            const char *p = raw + 11;
            bool ok1 = false;
            const uint32_t parsed = parseUint(p, &ok1);
            if (ok1) ms = parsed;
        }
        if (&tb371fc_audio_trigger_tone) {
            tb371fc_audio_trigger_tone(ms);
            snprintf(buf, sizeof(buf), "[usb] AUDIO: triggered 440Hz tone (%ums)\r\n", ms);
            s.reply.writeStr(buf);
        } else {
            s.reply.writeStr("[usb] AUDIO: tone unavailable\r\n");
        }
    } else if (strEq(raw, "touch.power") || strEq(raw, "button.power")) {
        const bool ok = startUsbPowerPulse();
        s.reply.writeStr(ok ? "[usb] BUTTON: power key pulse (80ms) started\r\n"
                            : "[usb] BUTTON: power pulse unavailable/busy\r\n");
    } else if (strEq(raw, "touch.cal")) {
        if (&tb371fc_touch_snapshot) {
            tb371fc_touch_snapshot(buf, sizeof(buf));
            s.reply.writeStr(buf);
        } else {
            s.reply.writeStr("[usb] TB371FC_TOUCH: unavailable\r\n");
        }
    } else if (strStarts(raw, "touch.cal ")) {
        const char *p = raw + 10;
        bool ok1 = false, ok2 = false, ok3 = false, ok4 = false;
        bool ok5 = false, ok6 = false, ok7 = false;
        const uint32_t xmin = parseUint(p, &ok1);
        const uint32_t xmax = parseUint(p, &ok2);
        const uint32_t ymin = parseUint(p, &ok3);
        const uint32_t ymax = parseUint(p, &ok4);
        const uint32_t sw = parseUint(p, &ok5);
        const uint32_t fx = parseUint(p, &ok6);
        const uint32_t fy = parseUint(p, &ok7);
        if (!ok1 || !ok2 || !ok3 || !ok4 || !&tb371fc_touch_set_cal) {
            s.reply.writeStr("[usb] usage: touch.cal <xmin> <xmax> <ymin> <ymax> [swap 0|1] [flipx 0|1] [flipy 0|1]\r\n");
        } else {
            const bool setOk = tb371fc_touch_set_cal(
                xmin, xmax, ymin, ymax,
                ok5 ? static_cast<int>(sw) : -1,
                ok6 ? static_cast<int>(fx) : -1,
                ok7 ? static_cast<int>(fy) : -1);
            if (!setOk) {
                s.reply.writeStr("[usb] TOUCH: invalid calibration bounds\r\n");
            } else if (&tb371fc_touch_snapshot) {
                tb371fc_touch_snapshot(buf, sizeof(buf));
                s.reply.writeStr(buf);
            } else {
                s.reply.writeStr("[usb] TOUCH: calibration updated\r\n");
            }
        }
    } else if (strEq(raw, "touch.unlock")) {
        const bool ok = startUsbTouchGesture(1472u, 1825u, 1472u, 700u, 320u);
        s.reply.writeStr(ok ? "[usb] TOUCH: unlock swipe (1472,1825)->(1472,700) started\r\n"
                            : "[usb] TOUCH: gesture busy\r\n");
    } else if (strStarts(raw, "touch.tap")) {
        const char *p = raw + 9;
        bool ok1 = false, ok2 = false, ok3 = false;
        const uint32_t x = parseUint(p, &ok1);
        const uint32_t y = parseUint(p, &ok2);
        uint32_t ms = parseUint(p, &ok3);
        if (!ok3 || ms < 20u || ms > 2000u) ms = 60u;
        if (!ok1 || !ok2) {
            s.reply.writeStr("[usb] usage: touch.tap <x 0..2944> <y 0..1840> [ms]\r\n");
        } else {
            const bool ok = startUsbTouchGesture(x, y, x, y, ms);
            snprintf(buf, sizeof(buf), "[usb] TOUCH: tap (%u,%u) %ums %s\r\n",
                     x, y, ms, ok ? "started" : "busy");
            s.reply.writeStr(buf);
        }
    } else if (strStarts(raw, "touch.swipe")) {
        const char *p = raw + 11;
        bool ok1 = false, ok2 = false, ok3 = false, ok4 = false, ok5 = false;
        const uint32_t x1 = parseUint(p, &ok1);
        const uint32_t y1 = parseUint(p, &ok2);
        const uint32_t x2 = parseUint(p, &ok3);
        const uint32_t y2 = parseUint(p, &ok4);
        uint32_t ms = parseUint(p, &ok5);
        if (!ok5 || ms < 20u || ms > 5000u) ms = 300u;
        if (!ok1 || !ok2 || !ok3 || !ok4) {
            s.reply.writeStr("[usb] usage: touch.swipe <x1> <y1> <x2> <y2> [ms]\r\n");
        } else {
            const bool ok = startUsbTouchGesture(x1, y1, x2, y2, ms);
            snprintf(buf, sizeof(buf), "[usb] TOUCH: swipe (%u,%u)->(%u,%u) %ums %s\r\n",
                     x1, y1, x2, y2, ms, ok ? "started" : "busy");
            s.reply.writeStr(buf);
        }
    } else {
        snprintf(buf, sizeof(buf), "[usb] unknown command: %s (try 'help')\r\n", raw);
        s.reply.writeStr(buf);
    }
}

static void handleDepEvent(TerminalSession &s, uint32_t ev) {
    UsbHw &hw = s.hw;
    const unsigned dep    = (ev >> 1) & 0x1Fu;
    const unsigned kind   = (ev >> 6) & 0x0Fu;
    const unsigned status = (ev >> 12) & 0x0Fu;

    if (dep <= 1u) {
        if (kind == DWC3_DEPEVT_XFERNOTREADY) {
            if (status == DEPEVT_STATUS_CONTROL_STATUS && (hw.ep0Stage == 2 || hw.ep0Stage == 1)) {
                ep0StartStatus(hw, dep <= 1u ? dep : hw.ep0StatusDep);
            }
            return;
        }
        if (kind != DWC3_DEPEVT_XFERCOMPLETE) return;
        if (hw.ep0Stage == 0) {
            usbCacheRange(hw.dmaVirt + DMA_EP0_TRB_OFF, 64u, 2);
            usbCacheRange(hw.dmaVirt + DMA_EP0_BUF_OFF, 64u, 2);
            handleEp0Setup(hw);
        } else if (hw.ep0Stage == 1) {
            usbCacheRange(hw.dmaVirt + DMA_EP0_TRB_OFF, 64u, 2);
            bool setupPending = false;
            for (unsigned i = 0; i < hw.ep0Trbs; ++i) {
                if (DWC3_TRB_SIZE_TRBSTS(ep0TrbPtr(hw, i)[2]) == DWC3_TRBSTS_SETUP_PENDING) {
                    setupPending = true;
                }
            }
            if (!hw.ep0In && hw.ep0Armed == 7u) {
                usbCacheRange(hw.dmaVirt + DMA_EP0_BUF_OFF, 64u, 2);
                memcpy(hw.lineCoding, hw.dmaVirt + DMA_EP0_BUF_OFF, 7);
            }
            if (setupPending) {
                ep0ArmSetup(hw);
                return;
            }
            hw.ep0Stage = 2;
        } else if (hw.ep0Stage == 3) {
            ep0ArmSetup(hw);
        }
        return;
    }

    if (dep == 2u && kind == DWC3_DEPEVT_XFERCOMPLETE) {
        hw.ep2Armed = false;
        hw.ep2RscIdx = 0u;
        usbCacheRange(hw.dmaVirt + DMA_EP2_TRB_OFF, 64u, 2);
        usbCacheRange(hw.dmaVirt + DMA_EP2_BUF_OFF, hw.bulkMps, 2);
        volatile uint32_t *t = reinterpret_cast<volatile uint32_t *>(hw.dmaVirt + DMA_EP2_TRB_OFF);
        const uint32_t rem = t[2] & DWC3_TRB_SIZE_MASK;
        const uint32_t got = (rem <= hw.bulkMps) ? (hw.bulkMps - rem) : 0u;
        const uint8_t *rx = hw.dmaVirt + DMA_EP2_BUF_OFF;
        hw.hostReady = true;
        for (uint32_t i = 0; i < got; ++i) {
            const char c = static_cast<char>(rx[i]);
            if (c == '\r' || c == '\n') {
                if (s.cmdLen > 0) {
                    s.cmdLine[s.cmdLen] = '\0';
                    handleCommand(s, s.cmdLine);
                    s.cmdLen = 0;
                }
            } else if (c >= 0x20 && c < 0x7F && s.cmdLen + 1u < sizeof(s.cmdLine)) {
                s.cmdLine[s.cmdLen++] = c;
            }
        }
        armBulkOut(hw);
        return;
    }

    if (dep == 3u && kind == DWC3_DEPEVT_XFERCOMPLETE) {
        hw.ep3Busy   = false;
        hw.ep3RscIdx = 0u;
        return;
    }
}

static void pollUsbEvents(TerminalSession &s) {
    UsbHw &hw = s.hw;
    volatile uint32_t *ring = reinterpret_cast<volatile uint32_t *>(hw.dmaVirt + DMA_EVT_OFF);
    for (unsigned guard = 0; guard < 64; ++guard) {
        const uint32_t count = hw.rd(DWC3_GEVNTCOUNT(0)) & 0xFFFCu;
        if (!count) break;
        if (count > 4096u) {
            hw.evtOff = (hw.evtOff + count) % 4096u;
            hw.wr(DWC3_GEVNTCOUNT(0), count);
            continue;
        }
        usbCacheRange(hw.dmaVirt + DMA_EVT_OFF, 4096u, 2);
        uint32_t left = count;
        while (left >= 4u) {
            const uint32_t ev = ring[hw.evtOff / 4u];
            ++hw.usbEvents;
            j716f_usb_events = hw.usbEvents;
            if (ev & 1u) {
                const unsigned type = (ev >> 8) & 0x0Fu;
                if (type == DWC3_DEV_EVENT_RESET) {
                    ++hw.usbResets;
                    s.lastEnumTick = nowMs();
                    if (hw.usbResets == 1u) {
                        IOLog("[J716F usb] first host USB_RESET received\n");
                    }
                    endDepTransfer(hw, 2, hw.ep2RscIdx, hw.ep2Armed);
                    endDepTransfer(hw, 3, hw.ep3RscIdx, hw.ep3Busy);
                    hw.configured = 0;
                    j716f_usb_configured = 0;
                    hw.hostReady  = false;
                    hw.wr(DWC3_DCFG, hw.rd(DWC3_DCFG) & ~DWC3_DCFG_DEVADDR_MASK);
                    ep0Restart(hw);
                } else if (type == DWC3_DEV_EVENT_CONNECT_DONE) {
                    const uint32_t spd = hw.rd(DWC3_DSTS) & DWC3_DSTS_CONNECTSPD_MASK;
                    hw.bulkMps = (spd == DWC3_DCFG_HIGHSPEED) ? 512u : 64u;
                    s.lastEnumTick = nowMs();
                } else if (type == DWC3_DEV_EVENT_DISCONNECT) {
                    endDepTransfer(hw, 2, hw.ep2RscIdx, hw.ep2Armed);
                    endDepTransfer(hw, 3, hw.ep3RscIdx, hw.ep3Busy);
                    hw.configured = 0;
                    j716f_usb_configured = 0;
                    hw.hostReady  = false;
                }
            } else {
                handleDepEvent(s, ev);
            }
            hw.evtOff = (hw.evtOff + 4u) % 4096u;
            left -= 4u;
        }
        hw.wr(DWC3_GEVNTCOUNT(0), count);
    }
}

__attribute__((noreturn)) static void executePowerAction(UsbHw &hw, uint8_t action) {
    hw.wr(DWC3_DCTL, hw.rd(DWC3_DCTL) & ~DWC3_DCTL_RUN_STOP);
    IOSleep(100);
    __asm__ volatile("msr daifset, #3" ::: "memory");
    const uint64_t fid = (action == kRebootPoweroff) ? J716F_PSCI_SYSTEM_OFF : J716F_PSCI_SYSTEM_RESET;
    (void)usbPsciCall(fid, 0);
    for (;;) __asm__ volatile("wfe");
}

static bool bringUpController(TerminalSession &s) {
    UsbHw &hw = s.hw;
    if (!hw.dmaDesc) {
        hw.dmaDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task,
            static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
            DMA_TOTAL_BYTES, 0xFFFFFFF000ULL);
        if (!hw.dmaDesc || hw.dmaDesc->prepare() != kIOReturnSuccess) {
            IOLog("[J716F usb] dmaDesc alloc/prepare failed\n");
            return false;
        }
        addr64_t segLen = 0;
        hw.dmaPhys = hw.dmaDesc->getPhysicalSegment(0, &segLen);
        hw.dmaVirt = static_cast<uint8_t *>(hw.dmaDesc->getBytesNoCopy());
        if (!hw.dmaVirt || !hw.dmaPhys || segLen < DMA_TOTAL_BYTES) {
            IOLog("[J716F usb] dmaVirt/dmaPhys invalid\n");
            return false;
        }
    }
    memset(hw.dmaVirt, 0, DMA_TOTAL_BYTES);
    usbCacheRange(hw.dmaVirt, DMA_TOTAL_BYTES, 1);

    if (!hw.smmu) {
        (void)usbConfigureSmmuBypass(hw);
    }
    if (!usbGccAndPhyInit(hw)) {
        IOLog("[J716F usb] gcc/phy init failed\n");
        return false;
    }

    if (!hw.core) {
        hw.core = reinterpret_cast<volatile uint32_t *>(
            mapRangeUncached(J716F_USB0_CORE_BASE, J716F_USB0_CORE_SIZE, hw.coreMap));
        if (!hw.core) {
            IOLog("[J716F usb] core map failed\n");
            return false;
        }
    }

    const uint32_t gsnpsid = hw.rd(DWC3_GSNPSID);
    const uint32_t sid = gsnpsid & DWC3_GSNPSID_MASK;
    if (sid != DWC3_GSNPSID_USB3 && sid != DWC3_GSNPSID_USB31 && sid != DWC3_GSNPSID_USB31_3331) {
        IOLog("[J716F usb] unexpected GSNPSID=0x%08x\n", gsnpsid);
        return false;
    }

    const bool pipeClkOff = (hw.grd(GCC_USB3_PRIM_PHY_PIPE_CLK) & GCC_BRANCH_CLK_OFF) != 0u;
    if (pipeClkOff || hw.phyInitMode == 1u) {
        hw.wr(QSCRATCH_GENERAL_CFG, hw.rd(QSCRATCH_GENERAL_CFG) | QSCRATCH_PIPE_UTMI_CLK_DIS);
        IODelay(100);
        hw.wr(QSCRATCH_GENERAL_CFG,
              (hw.rd(QSCRATCH_GENERAL_CFG) & ~0x200u) |
              QSCRATCH_PIPE_UTMI_CLK_SEL | QSCRATCH_PIPE3_PHYSTATUS_SW);
        IODelay(100);
        hw.wr(QSCRATCH_GENERAL_CFG, hw.rd(QSCRATCH_GENERAL_CFG) & ~QSCRATCH_PIPE_UTMI_CLK_DIS);
    }
    hw.wr(QSCRATCH_CGCTL, hw.rd(QSCRATCH_CGCTL) | 0x02u);

    hw.wr(QSCRATCH_HS_PHY_CTRL, hw.rd(QSCRATCH_HS_PHY_CTRL) | QSCRATCH_UTMI_OTG_VBUS_VALID);
    hw.wr(QSCRATCH_HS_PHY_CTRL, hw.rd(QSCRATCH_HS_PHY_CTRL) | QSCRATCH_SW_SESSVLD_SEL);
    hw.wr(QSCRATCH_SS_PHY_CTRL, hw.rd(QSCRATCH_SS_PHY_CTRL) | QSCRATCH_LANE0_PWR_PRESENT);

    hw.wr(DWC3_DCTL, (hw.rd(DWC3_DCTL) & ~DWC3_DCTL_RUN_STOP) | DWC3_DCTL_CSFTRST);
    for (unsigned i = 0; i < 100000; ++i) {
        if ((hw.rd(DWC3_DCTL) & DWC3_DCTL_CSFTRST) == 0u) break;
        IODelay(5);
    }

    hw.wr(DWC3_DCTL, (hw.rd(DWC3_DCTL) & ~(0x1F000000u | DWC3_DCTL_RUN_STOP)) | 0x10F00000u);
    hw.wr(DWC3_GSBUSCFG0, hw.rd(DWC3_GSBUSCFG0) | 0x0Eu);
    hw.wr(DWC3_GSBUSCFG1, (hw.rd(DWC3_GSBUSCFG1) & ~0xF00u) | 0xE00u);

    hw.wr(DWC3_GUSB2PHYCFG(0), hw.rd(DWC3_GUSB2PHYCFG(0)) & ~DWC3_GUSB2PHYCFG_ENBLSLPM);
    hw.wr(DWC3_GUSB2PHYCFG(0), hw.rd(DWC3_GUSB2PHYCFG(0)) & ~DWC3_GUSB2PHYCFG_SUSPHY);
    hw.wr(DWC3_GUSB3PIPECTL(0), hw.rd(DWC3_GUSB3PIPECTL(0)) & ~1u);

    {
        uint32_t fifoAddr = hw.rd(DWC3_GTXFIFOSIZ(0)) & 0xFFFFu;
        for (unsigned ep = 1; ep <= 15; ++ep) {
            const uint32_t depth = (ep < 7u) ? 0x0184u : 0x0082u;
            hw.wr(DWC3_GTXFIFOSIZ(ep), (fifoAddr << 16) | depth);
            fifoAddr += depth;
        }
    }

    hw.wr(DWC3_GCTL, hw.rd(DWC3_GCTL) & ~0x00010000u);
    hw.wr(DWC3_GCTL, (hw.rd(DWC3_GCTL) & ~0x00003000u) | DWC3_GCTL_PRTCAPDIR(DWC3_GCTL_PRTCAP_DEVICE));
    hw.wr(DWC3_GCTL, (hw.rd(DWC3_GCTL) & 0x0007FFFFu) | 0x00100000u);

    hw.wr(DWC3_DCFG,
          (hw.rd(DWC3_DCFG) & ~(DWC3_DCFG_SPEED_MASK | DWC3_DCFG_DEVADDR_MASK)) |
          (1u << 22) | DWC3_DCFG_HIGHSPEED);
    hw.wr(DWC3_DEVTEN, 0x07u);

    (void)epCmd(hw, 0, DWC3_DEPCMD_DEPSTARTCFG, 0, 0, 0);

    const uint64_t evtPa = hw.dmaPhys + DMA_EVT_OFF;
    hw.wr(DWC3_GEVNTADRLO(0), static_cast<uint32_t>(evtPa));
    hw.wr(DWC3_GEVNTADRHI(0), static_cast<uint32_t>(evtPa >> 32));
    hw.wr(DWC3_GEVNTSIZ(0), 4096u);
    hw.wr(DWC3_GEVNTCOUNT(0), 0u);
    hw.evtOff = 0u;

    programEp0(hw);

    IOSleep(30);
    hw.wr(DWC3_DCTL, hw.rd(DWC3_DCTL) | DWC3_DCTL_RUN_STOP);
    s.lastEnumTick = nowMs();
    IOLog("[J716F usb] DWC3 CDC-ACM running gsnpsid=0x%08x dsts=0x%08x smmu_bank=%u smr=0x%08x phy=%u\n",
          gsnpsid, hw.rd(DWC3_DSTS), hw.smmuBank, hw.smmuOrigSmr, hw.phyInitMode);
    return true;
}

static void usbDebugThread(void *arg, wait_result_t waitResult) {
    (void)arg;
    (void)waitResult;
    // Wait briefly so TouchProbe completes its SMMU/I2C setup without contention.
    IOSleep(350);
    j716f_usb_stage = 2;

    TerminalSession *s = static_cast<TerminalSession *>(IOMalloc(sizeof(TerminalSession)));
    if (!s) return;
    memset(s, 0, sizeof(TerminalSession));
    s->hw.initDefaults();
    s->logStreamEnabled = true;

    const uint32_t kReplyBytes = 3u * 1024u * 1024u;
    const uint32_t kRgbBytes   = 2u * 1024u * 1024u;
    s->replyMem = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut, kReplyBytes, 4096);
    s->rgbMem   = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut, kRgbBytes, 4096);
    if (!s->replyMem || !s->rgbMem ||
        s->replyMem->prepare() != kIOReturnSuccess ||
        s->rgbMem->prepare() != kIOReturnSuccess) {
        IOLog("[J716F usb] reply/rgb buffer alloc failed\n");
        return;
    }

    s->reply.buf = static_cast<uint8_t *>(s->replyMem->getBytesNoCopy());
    s->reply.cap = kReplyBytes;
    s->reply.reset();
    s->screen.init(static_cast<uint8_t *>(s->rgbMem->getBytesNoCopy()), kRgbBytes);

    if (!bringUpController(*s)) return;
    j716f_usb_stage = 3;

    uint8_t *txScratch = static_cast<uint8_t *>(IOMalloc(DMA_EP3_MAX_CHUNK));
    if (!txScratch) return;

    const uint64_t bootTick = nowMs();
    unsigned replugs = 0;

    for (;;) {
        pollUsbEvents(*s);

        const uint64_t now = nowMs();
        if (s->hw.ep3Busy && now > s->hw.ep3ArmTick + 2000ULL) {
            endDepTransfer(s->hw, 3, s->hw.ep3RscIdx, s->hw.ep3Busy);
        }

        // Fallback at t+4s: if no events arrived on UEFI-preserved PHY state,
        // run full Femto v2 HS PHY re-init + glitch-free QSCRATCH UTMI clock mux.
        if (replugs == 0 && s->hw.usbEvents == 0 && now > bootTick + 4000ULL) {
            ++replugs;
            s->hw.phyInitMode = 1u;
            s->hw.wr(DWC3_DCTL, s->hw.rd(DWC3_DCTL) & ~DWC3_DCTL_RUN_STOP);
            IOSleep(50);
            (void)bringUpController(*s);
            IOLog("[J716F usb] fallback Femto v2 HS PHY + UTMI mux replug issued\n");
        }

        if (s->hw.configured && s->hw.hostReady) {
            if (s->hw.needReplay) {
                s->hw.needReplay = false;
                replayKernelLog(*s);
            }
            if (s->screen.streaming && s->reply.used == 0 && now >= s->screen.nextFrameTick) {
                const uint32_t interval = 1000u / (s->screen.maxFps ? s->screen.maxFps : 1u);
                s->screen.nextFrameTick = now + interval;
                (void)usbCaptureAndQueueGsc1(s->screen, s->reply, false);
            }
            if (!s->hw.ep3Busy) {
                if (s->reply.used > 0) {
                    const uint32_t n = s->reply.pop(txScratch, DMA_EP3_MAX_CHUNK);
                    (void)startBulkIn(s->hw, txScratch, n);
                } else if (s->logStreamEnabled && &PE_j716f_klog_read) {
                    uint64_t nextSeq = s->klogCursor;
                    const uint32_t got = PE_j716f_klog_read(
                        s->klogCursor, reinterpret_cast<char *>(txScratch), 4096u, &nextSeq);
                    if (got > 0u) {
                        if (startBulkIn(s->hw, txScratch, got)) {
                            s->klogCursor = nextSeq;
                        }
                    } else {
                        s->klogCursor = nextSeq;
                    }
                }
            }
        }

        if (s->pendingRebootAction != kRebootNone &&
            (!s->hw.configured || !s->hw.hostReady || (s->reply.used == 0 && !s->hw.ep3Busy))) {
            IOSleep(50);
            executePowerAction(s->hw, s->pendingRebootAction);
        }

        // Fast-poll ONLY during active USB enumeration (~2s after pull-up or USB_RESET);
        // sleep cleanly when configured or unplugged so idle CPU cost is near zero.
        if (!s->hw.configured) {
            if (now <= s->lastEnumTick + 2000ULL) {
                IODelay(200);
            } else {
                IOSleep(10);
            }
        } else if (s->hw.ep3Busy || s->reply.used > 0 || s->screen.streaming) {
            IOSleep(1);
        } else {
            IOSleep(5);
        }
    }
}

} // namespace

extern "C" void j716f_panic_reboot_bootloader(void) {
    if (!__atomic_load_n(&gPanicBootloaderEnabled, __ATOMIC_ACQUIRE)) return;
    // Give screen/serial console ~2.5s to flush panic diagnostics before resetting to Fastboot.
    for (unsigned i = 0; i < 2500u; ++i) {
        IODelay(1000);
    }
    if (gPanicPonObs && gPanicPonChnl) {
        uint8_t prev = 0;
        if (usbSpmiRead8(gPanicPonObs, J716F_PON_SOFT_RB_SPARE, &prev) == 0) {
            const uint8_t next = static_cast<uint8_t>(
                (prev & ~J716F_PON_REASON_MASK) |
                ((J716F_PON_REASON_BOOTLOADER << J716F_PON_REASON_SHIFT) & J716F_PON_REASON_MASK));
            (void)usbSpmiWrite8(gPanicPonChnl, J716F_PON_SOFT_RB_SPARE, next);
        }
    }
    if (gPanicImemReason) {
        *gPanicImemReason = J716F_IMEM_REASON_BOOTLOADER;
    }
    __asm__ volatile("dsb sy" ::: "memory");
    (void)usbPsciCall(J716F_PSCI_SYSTEM_RESET, 0);
}

extern "C" void j716f_usb_debug_probe(void) {
    static int started = 0;
    unsigned enable = 0;
    if (!PE_parse_boot_argn("j716f-usb", &enable, sizeof(enable)) || !enable) {
        return;
    }
    if (__atomic_exchange_n(&started, 1, __ATOMIC_ACQ_REL)) return;
    j716f_usb_stage = 1;
    usbVoteRpmhRailsOnce();
    initPanicRebootMappings();
    thread_t th = nullptr;
    if (kernel_thread_start(usbDebugThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    }
}
