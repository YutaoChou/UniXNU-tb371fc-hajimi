// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB-J716F / TB371FC (SM8250-AC) battery & charger IOPMPowerSource provider for iPadOS 17.7.11.
//
// Boot-arg j716f-battery=<mode>:
//   0 (default) disabled
//   1           TB-J716F: pure read-only PM8150B gen4 FG + SMB5 SPMI observer
//   2           TB-J716F: observer + optional PM8150B FG SRAM temperature read
//   3           TB371FC:  read-only Mitsumi MM8013C06 (QUP0 SE3 I2C 0x98c000 @ 0x55)
//                         + read-only PM8150B SMB5 charger SPMI observer (recommended on TB371FC)

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPrivate.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stddef.h>
#include <stdint.h>

#include "GeniI2c.h"
#include "J716fBatteryBoard.h"

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
uint64_t ml_io_map(uint64_t phys_addr, uint64_t size);
void j716f_battery_static_init(void) __asm__("__GLOBAL__sub_I_J716fBattery.cpp");
uint32_t tb371_gcc_vote1_update(volatile uint32_t *gcc, uint32_t setBits, uint32_t clrBits)
    __attribute__((weak_import));
extern volatile uint32_t tb371_wifi_stats[28] __attribute__((weak_import));

char j716f_battery_row[160] = {};
volatile uint32_t j716f_battery_changes = 0;
volatile int j716f_battery_error = 0;
volatile uint32_t j716f_battery_published = 0;
volatile uint32_t j716f_battery_match = 0;
}

namespace {

constexpr uint64_t kSpmiCore          = 0x0C440000ULL;
constexpr uint64_t kSpmiChnls         = 0x0C600000ULL;
constexpr uint64_t kSpmiObsrvr        = 0x0E600000ULL;
constexpr uint64_t kSpmiCnfg          = 0x0C40A000ULL;
constexpr uint32_t kSpmiApidMap       = 0x900u;
constexpr uint32_t kSpmiCnfgOwner     = 0x700u;
constexpr uint32_t kSpmiMaxApids      = 512u;
constexpr uint64_t kSpmiObsApidStride = 0x80ULL;
constexpr uint64_t kSpmiChnlStride    = 0x10000ULL;
constexpr uint32_t kSpmiCmd           = 0x00u;
constexpr uint32_t kSpmiStatus        = 0x08u;
constexpr uint32_t kSpmiWdata0        = 0x10u;
constexpr uint32_t kSpmiRdata0        = 0x18u;
constexpr uint32_t kSpmiPolls         = 100000u;
constexpr uint32_t kPollMs            = 5000u;
constexpr uint32_t kRdyTries          = 100u;
constexpr uint32_t kImaTries          = 8u;
constexpr uint32_t kI2cPollUs         = 250u;
constexpr uint32_t kI2cPollTries      = 60u;

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

struct BatterySample {
    unsigned percent, stage, charge_enable, wd_cfg, soc_raw, temp_step;
    unsigned rem_mah, full_mah, design_mah, cycles, tte_min, ttf_min, fg_flags;
    int voltage_mv, current_ma, temp_centi_c, temp_error;
    bool present, external, charging, full, temp_valid, temp_sram, smb_valid;
};

BatterySample gSample = {};
unsigned gMode = 0;
unsigned gFailures = 0;

volatile uint32_t *gCore = nullptr;
volatile uint32_t *gCnfg = nullptr;
uint32_t gApids = 0;
volatile uint32_t *gFgSoc = nullptr;
volatile uint32_t *gFgInfo = nullptr;
volatile uint32_t *gFgMemIf = nullptr;
volatile uint32_t *gChgr = nullptr;
volatile uint32_t *gBatIf = nullptr;
volatile uint32_t *gUsbIn = nullptr;
volatile uint32_t *gMisc = nullptr;
volatile uint32_t *gFgMemIfCh = nullptr;
bool gSmbReady = false;

Window gGcc = {}, gSe3 = {}, gTlmm = {};
GeniI2c gI2c = {};
bool gI2cReady = false;
uint32_t gI2cReads = 0, gI2cErrors = 0, gI2cLastErr = 0, gI2cLastSt = 0;

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    if (w.va) return true;
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

inline uint32_t mmioRd(volatile uint32_t *base, uint32_t reg) { return base[reg / 4u]; }

inline void mmioWr(volatile uint32_t *base, uint32_t reg, uint32_t val) {
    base[reg / 4u] = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t i2cIoRead(void *ctx, uint32_t reg) { return mmioRd(static_cast<volatile uint32_t *>(ctx), reg); }
void i2cIoWrite(void *ctx, uint32_t reg, uint32_t val) { mmioWr(static_cast<volatile uint32_t *>(ctx), reg, val); }

volatile uint32_t *pageOf(uint64_t phys) {
    uint64_t page = ml_io_map(phys & ~0xFFFULL, 0x1000u);
    return page ? reinterpret_cast<volatile uint32_t *>(static_cast<uintptr_t>(page + (phys & 0xFFFu))) : nullptr;
}

int apidOf(uint32_t ppid, uint32_t *apid) {
    int found = -1;
    for (uint32_t i = 0; i < gApids; ++i) {
        const uint32_t map = gCore[(kSpmiApidMap + 4u * i) / 4u];
        if (!map || ((map >> 8) & 0xFFFu) != ppid) continue;
        if (found < 0 || (gCnfg[(kSpmiCnfgOwner + 4u * i) / 4u] & 7u) == 0u) {
            found = static_cast<int>(i);
        }
    }
    if (found < 0) return -1;
    *apid = static_cast<uint32_t>(found);
    return 0;
}

int waitDone(volatile uint32_t *engine) {
    for (uint32_t poll = 0; poll < kSpmiPolls; ++poll) {
        const uint32_t status = engine[kSpmiStatus / 4u];
        if (status & 1u) return (status & 0xEu) ? 2 : 0;
    }
    return 1;
}

int read8(volatile uint32_t *observer, uint8_t address, uint8_t *value) {
    if (!observer) return 3;
    observer[kSpmiCmd / 4u] = (1u << 27) | (static_cast<uint32_t>(address) << 4);
    const int rc = waitDone(observer);
    if (!rc) *value = static_cast<uint8_t>(observer[kSpmiRdata0 / 4u]);
    return rc;
}

int write8(volatile uint32_t *channel, uint8_t address, uint8_t value) {
    if (!channel) return 3;
    channel[kSpmiWdata0 / 4u] = value;
    channel[kSpmiCmd / 4u] = static_cast<uint32_t>(address) << 4;
    return waitDone(channel);
}

int write16(volatile uint32_t *channel, uint8_t address, uint16_t value) {
    if (!channel) return 3;
    channel[kSpmiWdata0 / 4u] = static_cast<uint32_t>(value);
    channel[kSpmiCmd / 4u] = (static_cast<uint32_t>(address) << 4) | 1u;
    return waitDone(channel);
}

int read16(volatile uint32_t *observer, uint8_t address, uint16_t *value) {
    uint8_t bytes[2] = {0, 0};
    int rc = read8(observer, address, &bytes[0]);
    if (!rc) rc = read8(observer, static_cast<uint8_t>(address + 1u), &bytes[1]);
    if (!rc) *value = battery_u16(bytes);
    return rc;
}

int iacsReady(volatile uint32_t *memif) {
    for (unsigned i = 0; i < kRdyTries; ++i) {
        uint8_t status = 0;
        if (read8(memif, BAT_FG_IMA_OPR_STS, &status)) return -1;
        if (status & BAT_FG_IACS_RDY) return 0;
        IOSleep(5);
    }
    return -2;
}

int fgSramRead16(uint16_t word, uint16_t *value, unsigned *step) {
    uint8_t cfg = 0;
    *step = 1;
    if (read8(gFgMemIf, BAT_FG_MEM_INTF_CFG, &cfg)) return -1;
    for (unsigned i = 0; i < kImaTries && (cfg & BAT_FG_MEM_GNT); ++i) {
        IOSleep(4);
        if (read8(gFgMemIf, BAT_FG_MEM_INTF_CFG, &cfg)) return -1;
    }
    if (cfg & BAT_FG_MEM_GNT) { *step = 2; return -2; }
    *step = 3;
    int rc = write8(gFgMemIfCh, BAT_FG_MEM_INTF_CFG, static_cast<uint8_t>(cfg | BAT_FG_MEM_GNT | BAT_FG_MEM_IACS_SLCT));
    uint8_t control = 0;
    if (!rc) rc = read8(gFgMemIf, BAT_FG_IMA_CTL, &control);
    if (!rc) rc = write8(gFgMemIfCh, BAT_FG_IMA_CTL, static_cast<uint8_t>(control & 0x3Fu));
    *step = 4;
    if (!rc) rc = iacsReady(gFgMemIf);
    *step = 5;
    if (!rc) rc = write16(gFgMemIfCh, BAT_FG_ADDR_LSB, word);
    *step = 6;
    if (!rc) rc = iacsReady(gFgMemIf);
    *step = 7;
    uint8_t bytes[2] = {0, 0};
    if (!rc) rc = read8(gFgMemIf, BAT_FG_SRAM_RD_DATA0, &bytes[0]);
    if (!rc) rc = read8(gFgMemIf, static_cast<uint8_t>(BAT_FG_SRAM_RD_DATA0 + 1u), &bytes[1]);
    uint8_t release = 0;
    if (!read8(gFgMemIf, BAT_FG_MEM_INTF_CFG, &release)) {
        (void)write8(gFgMemIfCh, BAT_FG_MEM_INTF_CFG,
                     static_cast<uint8_t>(release & ~(BAT_FG_MEM_GNT | BAT_FG_MEM_IACS_SLCT)));
    }
    if (!rc) *value = battery_u16(bytes);
    return rc;
}

int sampleTempPm8150b(BatterySample *s) {
    uint16_t first = 0, second = 0;
    int srma = -1;
    if (gMode == 2u && gFgMemIfCh) {
        srma = fgSramRead16(BAT_FG_TEMP_SRAM_WORD, &first, &s->temp_step);
        if (!srma) {
            unsigned step = 0;
            if (fgSramRead16(BAT_FG_TEMP_SRAM_WORD, &second, &step) || first != second) srma = -3;
        }
        if (!srma) {
            const int centi = battery_temp_millic(first) / 10;
            if (centi >= 500 && centi <= 5500) {
                s->temp_centi_c = centi;
                s->temp_valid = true;
                s->temp_sram = true;
                return 0;
            }
            srma = -7;
        }
    }
    if (read16(gFgInfo, BAT_FG_BATT_TEMP_LSB, &first)) return srma < -1 ? srma : -4;
    if (!first) return srma < -1 ? srma : -6;
    const int centi = battery_temp_millic(first) / 10;
    if (centi <= -4000 || centi >= 12500) return srma < -1 ? srma : -5;
    s->temp_centi_c = centi;
    s->temp_valid = true;
    s->temp_sram = false;
    return 0;
}

int samplePm8150b(BatterySample *s) {
    uint8_t soc[2] = {0, 0}, stage = 0, enable = 0, usbin = 0, batif = 0, wd = 0;
    uint16_t vbat = 0, vbat_cp = 0, ibat = 0, ibat_cp = 0;
    if (read8(gFgSoc, BAT_FG_MSOC, &soc[0]) || read8(gFgSoc, BAT_FG_MSOC_CP, &soc[1]) || soc[0] != soc[1]) return -1;
    if (read16(gFgInfo, BAT_FG_VBATT_LSB, &vbat) || read16(gFgInfo, BAT_FG_VBATT_LSB_CP, &vbat_cp) || vbat != vbat_cp) return -2;
    if (read16(gFgInfo, BAT_FG_IBATT_LSB, &ibat) || read16(gFgInfo, BAT_FG_IBATT_LSB_CP, &ibat_cp) || ibat != ibat_cp) return -3;
    if (read8(gChgr, BAT_SMB_CHG_STAGE, &stage) || read8(gChgr, BAT_SMB_CHG_ENABLE, &enable)) return -4;
    if (read8(gUsbIn, BAT_SMB_USBIN_RT_STS, &usbin) || read8(gBatIf, BAT_SMB_BATIF_RT_STS, &batif)) return -5;
    if (read8(gMisc, BAT_SMB_WDOG_CFG, &wd)) return -6;

    s->soc_raw = soc[0];
    s->voltage_mv = battery_voltage_uv(vbat) / 1000;
    s->percent = battery_percent_with_voltage_guard(soc[0], s->voltage_mv);
    s->current_ma = -battery_current_ua(ibat) / 1000;
    s->stage = stage & 7u;
    s->charge_enable = enable & 1u;
    s->wd_cfg = wd;
    s->external = (usbin & BAT_SMB_USBIN_PLUGIN) != 0u;
    s->present = (batif & BAT_SMB_BATT_MISSING) == 0u;
    s->charging = battery_charging(s->stage) && s->external;
    s->full = s->stage == BAT_SMB_STAGE_TERMINATE;
    s->design_mah = BAT_DESIGN_MAH;
    s->tte_min = BAT_TIME_UNKNOWN;
    s->ttf_min = BAT_TIME_UNKNOWN;
    s->smb_valid = true;
    s->temp_valid = false;
    s->temp_sram = false;
    s->temp_step = 0;
    s->temp_error = sampleTempPm8150b(s);
    return 0;
}

// ============================================================================
// Mode 3: TB371FC Mitsumi MM8013C06 (QUP0 SE3 I2C 0x98c000 @ 0x55) + SMB5 SPMI
// ============================================================================

bool mapSpmiBase() {
    if (!gCore) {
        gCore = reinterpret_cast<volatile uint32_t *>(static_cast<uintptr_t>(ml_io_map(kSpmiCore, 0x2000u)));
    }
    if (!gCore) return false;
    gApids = gCore[1] & 0x7FFu;
    if (gCore[0] < 0x50000000u || gCore[0] >= 0x70000000u || !gApids || gApids > kSpmiMaxApids) return false;
    if (!gCnfg) {
        gCnfg = reinterpret_cast<volatile uint32_t *>(static_cast<uintptr_t>(ml_io_map(kSpmiCnfg, 0x1000u)));
    }
    return gCnfg != nullptr;
}

bool mapSmb5Observers() {
    if (!mapSpmiBase()) return false;
    static const struct { uint32_t ppid; volatile uint32_t **observer; } kSmb[] = {
        {BAT_PPID_SMB_CHGR,  &gChgr},
        {BAT_PPID_SMB_BATIF, &gBatIf},
        {BAT_PPID_SMB_USBIN, &gUsbIn},
        {BAT_PPID_SMB_MISC,  &gMisc},
    };
    for (unsigned i = 0; i < sizeof(kSmb) / sizeof(kSmb[0]); ++i) {
        uint32_t apid = 0;
        if (apidOf(kSmb[i].ppid, &apid)) return false;
        *kSmb[i].observer = pageOf(kSpmiObsrvr + kSpmiObsApidStride * apid);
        if (!*kSmb[i].observer) return false;
    }
    return true;
}

bool se3ClocksOn() {
    if (!gGcc.va) return false;
    // Shared GCC vote register 0x52008: serialized against Bluetooth SE6 IBS & preserves PCIe0 (0..5).
    if (&tb371_gcc_vote1_update) {
        (void)tb371_gcc_vote1_update(gGcc.va, TB371_BAT_GCC_VOTE_ALL, 0u);
    } else {
        mmioWr(gGcc.va, TB371_BAT_GCC_VOTE, mmioRd(gGcc.va, TB371_BAT_GCC_VOTE) | TB371_BAT_GCC_VOTE_ALL);
    }
    static const uint32_t kHalt[] = {
        TB371_BAT_CBCR_M_AHB,
        TB371_BAT_CBCR_S_AHB,
        TB371_BAT_CBCR_CORE,
        TB371_BAT_CBCR_CORE_2X,
        TB371_BAT_CBCR_S3,
    };
    for (uint32_t halt : kHalt) {
        if (mmioRd(gGcc.va, halt) & (1u << 1)) continue;  // HW_CTL auto-gated branch
        unsigned us = 0;
        while ((mmioRd(gGcc.va, halt) & (1u << 31)) && us < 400u) {
            IODelay(2);
            ++us;
        }
        if (us >= 400u) {
            IOLog("[TB371FC bat] gcc halt 0x%05x stuck (0x%08x)\n", halt, mmioRd(gGcc.va, halt));
            return false;
        }
    }
    return true;
}

bool se3StartRcg() {
    if (!gGcc.va) return false;
    const uint32_t dfs = mmioRd(gGcc.va, TB371_BAT_RCG_S3_DFS_CTRL);
    const uint32_t perf0 = mmioRd(gGcc.va, TB371_BAT_RCG_S3_PERF0);
    const uint32_t preCmd = mmioRd(gGcc.va, TB371_BAT_RCG_S3_CMD);
    if (preCmd == 0xffffffffu) return false;
    bool ok = false;
    if (dfs & 1u) {
        // Bootloader/TZ enabled DFS on QUP0 SE3 (perf0=0x1 => 19.2 MHz CXO).
        // Never clear SE_CMD_DFS_EN while GENI_DFS_IF_CFG is active, or the SE stalls
        // forever waiting on a GCC DFS handshake ACK (mainline clk-rcg2.c leaves DFS on
        // and selects the perf level via SE_GENI_CLK_SEL = 0).
        ok = !(mmioRd(gGcc.va, TB371_BAT_CBCR_S3) & (1u << 31));
    } else {
        mmioWr(gGcc.va, TB371_BAT_RCG_S3_CMD, preCmd | TB371_BAT_RCG_ROOT_EN);
        mmioWr(gGcc.va, TB371_BAT_RCG_S3_CFG, TB371_BAT_RCG_CFG_CXO19M);
        mmioWr(gGcc.va, TB371_BAT_RCG_S3_CMD, preCmd | TB371_BAT_RCG_ROOT_EN | TB371_BAT_RCG_UPDATE);
        for (unsigned i = 0; i < 50u; ++i) {
            const uint32_t cmd = mmioRd(gGcc.va, TB371_BAT_RCG_S3_CMD);
            if (!(cmd & TB371_BAT_RCG_ROOT_OFF) && !(cmd & TB371_BAT_RCG_UPDATE)) {
                ok = true;
                break;
            }
            IOSleep(1);
        }
        mmioWr(gGcc.va, TB371_BAT_RCG_S3_CMD, mmioRd(gGcc.va, TB371_BAT_RCG_S3_CMD) & ~TB371_BAT_RCG_ROOT_EN);
    }
    IOLog("[TB371FC bat] se3 rcg dfs=0x%x perf0=0x%x cfg=0x%08x cmd=0x%08x ok=%d s3=0x%08x\n",
          dfs, perf0, mmioRd(gGcc.va, TB371_BAT_RCG_S3_CFG),
          mmioRd(gGcc.va, TB371_BAT_RCG_S3_CMD), ok ? 1 : 0, mmioRd(gGcc.va, TB371_BAT_CBCR_S3));
    return ok;
}

void se3StopActive() {
    if (!gSe3.va) return;
    if (mmioRd(gSe3.va, TB371_BAT_SE_GENI_STATUS) & 0x1001u) {
        mmioWr(gSe3.va, GENI_M_CMD_CTRL, GENI_CMD_CTRL_CANCEL);
        mmioWr(gSe3.va, TB371_BAT_SE_S_CMD_CTRL, GENI_CMD_CTRL_CANCEL);
        for (unsigned i = 0; i < 500u && (mmioRd(gSe3.va, TB371_BAT_SE_GENI_STATUS) & 0x1001u); ++i) {
            IODelay(4);
        }
        if (mmioRd(gSe3.va, TB371_BAT_SE_GENI_STATUS) & 0x1001u) {
            mmioWr(gSe3.va, GENI_M_CMD_CTRL, GENI_CMD_CTRL_ABORT);
            mmioWr(gSe3.va, TB371_BAT_SE_S_CMD_CTRL, GENI_CMD_CTRL_ABORT);
            for (unsigned i = 0; i < 500u && (mmioRd(gSe3.va, TB371_BAT_SE_GENI_STATUS) & 0x1001u); ++i) {
                IODelay(4);
            }
        }
    }
    if (mmioRd(gSe3.va, TB371_BAT_SE_DMA_IF_STATUS) & 3u) {
        mmioWr(gSe3.va, TB371_BAT_SE_DMA_TX_FSM_RST, 1u);
        mmioWr(gSe3.va, TB371_BAT_SE_DMA_RX_FSM_RST, 1u);
        for (unsigned i = 0; i < 500u && (mmioRd(gSe3.va, TB371_BAT_SE_DMA_IF_STATUS) & 3u); ++i) {
            IODelay(4);
        }
    }
    mmioWr(gSe3.va, GENI_TX_WATERMARK, 0u);
    mmioWr(gSe3.va, GENI_M_IRQ_CLEAR, 0xffffffffu);
    mmioWr(gSe3.va, TB371_BAT_SE_S_IRQ_CLEAR, 0xffffffffu);
    mmioWr(gSe3.va, TB371_BAT_SE_DMA_TX_IRQ_CLR, 0xffffffffu);
    mmioWr(gSe3.va, TB371_BAT_SE_DMA_RX_IRQ_CLR, 0xffffffffu);
}

void se3ResetAndIoInit() {
    // Clean takeover from XBL/UEFI (which may leave SE3 in GSI/DMA mode or mid-command).
    mmioWr(gSe3.va, GENI_SE_IRQ_EN, 0u);
    mmioWr(gSe3.va, TB371_BAT_SE_GSI_EVENT_EN, 0u);
    se3StopActive();
    // Mainline qcom-geni-se.c geni_se_io_init() + geni_se_io_set_mode().
    mmioWr(gSe3.va, TB371_BAT_SE_CGC_CTRL, mmioRd(gSe3.va, TB371_BAT_SE_CGC_CTRL) | 0x7fu);
    mmioWr(gSe3.va, TB371_BAT_SE_DMA_GEN_CFG, mmioRd(gSe3.va, TB371_BAT_SE_DMA_GEN_CFG) | 0x0fu);
    mmioWr(gSe3.va, TB371_BAT_SE_OUTPUT_CTRL, 0x7fu);
    mmioWr(gSe3.va, TB371_BAT_SE_FORCE_DEFAULT, 1u);
    mmioWr(gSe3.va, GENI_DMA_MODE, 0u);
    mmioWr(gSe3.va, TB371_BAT_SE_RX_WATERMARK, 1u);
    mmioWr(gSe3.va, TB371_BAT_SE_RX_RFR_WM, 14u);
    mmioWr(gSe3.va, GENI_M_IRQ_CLEAR, 0xffffffffu);
    mmioWr(gSe3.va, TB371_BAT_SE_S_IRQ_CLEAR, 0xffffffffu);
}

void se3ConfigurePins() {
    constexpr uint32_t kMask = 0x1ffu;  // pull[1:0] | func[5:2] | drive[8:6]
    const uint32_t sdaOff = TB371_BAT_GPIO_SDA * TB371_BAT_GPIO_STRIDE;
    const uint32_t sclOff = TB371_BAT_GPIO_SCL * TB371_BAT_GPIO_STRIDE;
    // Stock dtbo_2 qupv3_se3_i2c_active: NORTH GPIO 119/120, func 1 (qup3), 2 mA (0), bias-disable (0).
    mmioWr(gTlmm.va, sdaOff, (mmioRd(gTlmm.va, sdaOff) & ~kMask) | (TB371_BAT_FUNC_QUP3 << 2));
    mmioWr(gTlmm.va, sclOff, (mmioRd(gTlmm.va, sclOff) & ~kMask) | (TB371_BAT_FUNC_QUP3 << 2));
    IODelay(100);
}

void se3ProgramTiming() {
    mmioWr(gSe3.va, TB371_BAT_SE_CLK_SEL, 0u);
    mmioWr(gSe3.va, GENI_CLK_CFG, (mmioRd(gSe3.va, GENI_CLK_CFG) & ~0xf0u) | (TB371_BAT_SE_CLK_DIV << 4) | 1u);
    mmioWr(gSe3.va, GENI_SCL_COUNTERS,
           (TB371_BAT_SE_T_HIGH << 20) | (TB371_BAT_SE_T_LOW << 10) | TB371_BAT_SE_T_CYCLE);
}

int initTb371Hardware() {
    // Wait for Wi-Fi PCIe0 probe to settle shared GCC vote register 0x52008 first.
    unsigned wifi = 0u;
    PE_parse_boot_argn("tb371-wifi", &wifi, sizeof(wifi));
    if (wifi >= 2u && &tb371_wifi_stats) {
        for (unsigned waited = 0; waited < 250u; ++waited) {
            const int32_t stage = static_cast<int32_t>(tb371_wifi_stats[0]);
            if (stage < 0 || stage >= 20) break;
            IOSleep(100);
        }
    }

    if (!mapWindow(gGcc, TB371_BAT_GCC_BASE, TB371_BAT_GCC_SIZE) ||
        !mapWindow(gSe3, TB371_BAT_SE3_BASE, TB371_BAT_SE3_SIZE) ||
        !mapWindow(gTlmm, TB371_BAT_TLMM_NORTH_BASE, TB371_BAT_TLMM_NORTH_SIZE)) {
        return -10;
    }
    if (!se3ClocksOn()) return -12;
    if (!se3StartRcg()) return -11;

    const uint32_t sdaOff = TB371_BAT_GPIO_SDA * TB371_BAT_GPIO_STRIDE;
    const uint32_t sclOff = TB371_BAT_GPIO_SCL * TB371_BAT_GPIO_STRIDE;
    IOLog("[TB371FC bat] pre gs=0x%x ios=0x%x gsi=0x%x dma=0x%x dfsi=0x%x csel=0x%x cmd=0x%x mirq=0x%x clk=0x%x scl=0x%x p119=0x%x p120=0x%x\n",
          mmioRd(gSe3.va, TB371_BAT_SE_GENI_STATUS),
          mmioRd(gSe3.va, TB371_BAT_SE_IOS),
          mmioRd(gSe3.va, TB371_BAT_SE_GSI_EVENT_EN),
          mmioRd(gSe3.va, GENI_DMA_MODE),
          mmioRd(gSe3.va, TB371_BAT_SE_DFS_IF_CFG),
          mmioRd(gSe3.va, TB371_BAT_SE_CLK_SEL),
          mmioRd(gSe3.va, GENI_M_CMD0),
          mmioRd(gSe3.va, GENI_M_IRQ_STATUS),
          mmioRd(gSe3.va, GENI_CLK_CFG),
          mmioRd(gSe3.va, GENI_SCL_COUNTERS),
          mmioRd(gTlmm.va, sdaOff),
          mmioRd(gTlmm.va, sclOff));

    se3ResetAndIoInit();
    se3ConfigurePins();
    se3ProgramTiming();

    const GeniIo io = {i2cIoRead, i2cIoWrite, const_cast<uint32_t *>(gSe3.va)};
    uint32_t cfg = 0;
    if (geni_i2c_prepare(&gI2c, &io, MM8013_I2C_ADDR, &cfg) != 0) {
        IOLog("[TB371FC bat] geni_i2c_prepare SE3 failed cfg=0x%08x\n", cfg);
        return -13;
    }
    gI2cReady = true;
    gSmbReady = mapSmb5Observers();
    IOLog("[TB371FC bat] QUP0 SE3 ready cfg=0x%08x gs=0x%x ios=0x%x p119=0x%x p120=0x%x addr=0x%02x smb5=%u\n",
          cfg, mmioRd(gSe3.va, TB371_BAT_SE_GENI_STATUS), mmioRd(gSe3.va, TB371_BAT_SE_IOS),
          mmioRd(gTlmm.va, sdaOff), mmioRd(gTlmm.va, sclOff), MM8013_I2C_ADDR, gSmbReady ? 1u : 0u);
    return 0;
}

bool mm8013Read16(uint8_t reg, uint16_t *out) {
    if (!gI2cReady || !out) return false;
    if (mmioRd(gSe3.va, TB371_BAT_SE_GENI_STATUS) & 0x1001u) {
        se3StopActive();
    }
    if (geni_i2c_start_read_bytes(&gI2c, &reg, 1u, 2u) != 0) {
        gI2cLastErr = GeniErrBusy;
        ++gI2cErrors;
        return false;
    }
    for (uint32_t i = 0; i < kI2cPollTries; ++i) {
        const int st = geni_i2c_poll(&gI2c);
        if (st == GeniDone) {
            *out = mm8013_u16_le(gI2c.rx);
            ++gI2cReads;
            return true;
        }
        if (st == GeniFailed) {
            gI2cLastErr = gI2c.error;
            gI2cLastSt = gI2c.error_status;
            const uint32_t gs = mmioRd(gSe3.va, TB371_BAT_SE_GENI_STATUS);
            const uint32_t ios = mmioRd(gSe3.va, TB371_BAT_SE_IOS);
            const uint32_t gpl = mmioRd(gSe3.va, TB371_BAT_SE_M_GP_LENGTH);
            if (++gI2cErrors <= 4u) {
                IOLog("[TB371FC bat] i2c fail reg=0x%02x err=%u st=0x%x gs=0x%x ios=0x%x gpl=%u\n",
                      reg, gI2cLastErr, gI2cLastSt, gs, ios, gpl);
            }
            if (gs & 0x1001u) se3StopActive();
            return false;
        }
        IODelay(kI2cPollUs);
    }
    // Cancel/abort hung engine cleanly so subsequent polls can recover.
    (void)geni_i2c_timeout(&gI2c);
    for (uint32_t i = 0; i < 20u && geni_i2c_busy(&gI2c); ++i) {
        (void)geni_i2c_poll(&gI2c);
        IODelay(kI2cPollUs);
    }
    if (geni_i2c_busy(&gI2c)) {
        (void)geni_i2c_timeout(&gI2c);
        for (uint32_t i = 0; i < 20u && geni_i2c_busy(&gI2c); ++i) {
            (void)geni_i2c_poll(&gI2c);
            IODelay(kI2cPollUs);
        }
        if (geni_i2c_busy(&gI2c)) (void)geni_i2c_timeout(&gI2c);
    }
    se3StopActive();
    gI2cLastErr = GeniErrTimeout;
    gI2cLastSt = gI2c.error_status;
    if (++gI2cErrors <= 4u) {
        IOLog("[TB371FC bat] i2c timeout reg=0x%02x st=0x%x gs=0x%x ios=0x%x\n",
              reg, gI2cLastSt, mmioRd(gSe3.va, TB371_BAT_SE_GENI_STATUS), mmioRd(gSe3.va, TB371_BAT_SE_IOS));
    }
    return false;
}

int sampleMm8013Once(BatterySample *s) {
    uint16_t socRaw = 0, voltMv = 0, currRaw = 0, tempDk = 0, flags = 0;
    uint16_t remMah = 0, fullMah = 0, designMah = 0, cycles = 0;
    uint16_t tte = BAT_TIME_UNKNOWN, ttf = BAT_TIME_UNKNOWN;

    if (!mm8013Read16(MM8013_REG_SOC, &socRaw)) return -1;
    if (!mm8013Read16(MM8013_REG_VOLT, &voltMv)) return -2;
    if (!mm8013Read16(MM8013_REG_AVG_CURR, &currRaw)) return -3;
    if (!mm8013Read16(MM8013_REG_TEMP, &tempDk)) return -4;
    if (!mm8013Read16(MM8013_REG_FLAGS, &flags)) return -5;
    if (!mm8013_sample_sane(socRaw, voltMv)) return -6;

    (void)mm8013Read16(MM8013_REG_REM_CAP, &remMah);
    (void)mm8013Read16(MM8013_REG_FULL_CAP, &fullMah);
    (void)mm8013Read16(MM8013_REG_DESIGN_CAP, &designMah);
    (void)mm8013Read16(MM8013_REG_CYCLES, &cycles);
    (void)mm8013Read16(MM8013_REG_TTE, &tte);
    (void)mm8013Read16(MM8013_REG_TTF, &ttf);

    bool smbOk = false;
    uint8_t stage = 0, enable = 0, usbin = 0, batif = 0, wd = 0;
    if (gSmbReady) {
        if (!read8(gChgr, BAT_SMB_CHG_STAGE, &stage) &&
            !read8(gChgr, BAT_SMB_CHG_ENABLE, &enable) &&
            !read8(gUsbIn, BAT_SMB_USBIN_RT_STS, &usbin) &&
            !read8(gBatIf, BAT_SMB_BATIF_RT_STS, &batif)) {
            (void)read8(gMisc, BAT_SMB_WDOG_CFG, &wd);
            smbOk = true;
        }
    }

    s->soc_raw = socRaw;
    s->percent = mm8013_soc_percent(socRaw);
    s->voltage_mv = static_cast<int>(voltMv);
    s->current_ma = mm8013_current_ma(currRaw);
    s->fg_flags = flags;
    s->rem_mah = remMah;
    s->full_mah = fullMah;
    s->design_mah = designMah ? designMah : BAT_TB371_DESIGN_MAH;
    s->cycles = cycles;
    s->tte_min = tte;
    s->ttf_min = ttf;
    s->temp_valid = mm8013_temp_valid(tempDk) != 0;
    s->temp_centi_c = s->temp_valid ? mm8013_temp_centic(tempDk) : 0;
    s->temp_sram = false;
    s->temp_step = 0;
    s->temp_error = s->temp_valid ? 0 : -5;

    s->smb_valid = smbOk;
    s->stage = smbOk ? (stage & 7u) : 0u;
    s->charge_enable = smbOk ? (enable & 1u) : 0u;
    s->wd_cfg = wd;
    s->external = smbOk ? ((usbin & BAT_SMB_USBIN_PLUGIN) != 0u)
                        : (((flags & MM8013_FLAG_CHG) != 0u) || (s->current_ma > 50));
    s->present = smbOk ? ((batif & BAT_SMB_BATT_MISSING) == 0u) : (voltMv >= 2500u);
    s->charging = mm8013_is_charging(flags, smbOk ? 1 : 0, s->stage, s->external ? 1 : 0) != 0;
    s->full = mm8013_is_full(flags, s->percent, smbOk ? 1 : 0, s->stage, s->external ? 1 : 0) != 0;
    return 0;
}

int sampleMm8013(BatterySample *s) {
    int rc = sampleMm8013Once(s);
    if (rc) {
        IOSleep(20);
        rc = sampleMm8013Once(s);
    }
    return rc;
}

int sampleNow(BatterySample *s) {
    return (gMode == 3u) ? sampleMm8013(s) : samplePm8150b(s);
}

void formatTemp(int centi, char *text, unsigned capacity) {
    const int absC = centi < 0 ? -centi : centi;
    snprintf(text, capacity, "%s%d.%02dC", centi < 0 ? "-" : "", absC / 100, absC % 100);
}

void publishRow(const BatterySample &s) {
    char temperature[16] = "";
    if (s.temp_valid) formatTemp(s.temp_centi_c, temperature, sizeof(temperature));
    if (gMode == 3u) {
        snprintf(j716f_battery_row, sizeof(j716f_battery_row),
                 "%u%% %dmV %+dmA %s cap=%u/%u/%umAh cyc=%u flg=%04x stg%u ext%u bat%u i2c=%u/%u%s%s",
                 s.percent, s.voltage_mv, s.current_ma,
                 s.temp_valid ? temperature : "n/a",
                 s.rem_mah, s.full_mah, s.design_mah, s.cycles, s.fg_flags,
                 s.stage, s.external ? 1u : 0u, s.present ? 1u : 0u,
                 gI2cReads, gI2cErrors,
                 s.charging ? " chg" : "", s.full ? " full" : "");
    } else {
        const char *source = s.temp_valid ? (s.temp_sram ? "sram" : "reg") : "ro";
        snprintf(j716f_battery_row, sizeof(j716f_battery_row),
                 "%u%%(r%u) %dmV %dmA %s stg%u en%u ext%u bat%u wd53=%02x t:%s%s",
                 s.percent, s.soc_raw, s.voltage_mv, s.current_ma,
                 s.temp_valid ? temperature : "n/a", s.stage, s.charge_enable,
                 s.external ? 1u : 0u, s.present ? 1u : 0u, s.wd_cfg, source,
                 s.charging ? " chg" : "");
    }
}

} // namespace

class J716fBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(J716fBattery)
    const OSSymbol *fFullyCharged = nullptr;
    const OSSymbol *fDesignCapacity = nullptr;
    const OSSymbol *fRawCurrentCap = nullptr;
    const OSSymbol *fRawMaxCap = nullptr;
    const OSSymbol *fNomChargeCap = nullptr;
    const OSSymbol *fInstantAmperage = nullptr;
    const OSSymbol *fRawExternal = nullptr;
    const OSSymbol *fTemperature = nullptr;
    const OSSymbol *fTransportKey = nullptr;
    const OSSymbol *fTransportVal = nullptr;
    const OSSymbol *fTypeKey = nullptr;
    const OSSymbol *fTypeVal = nullptr;
    const OSSymbol *fAdapterDetailsKey = nullptr;
    bool fPublished = false;
    bool fHasExternal = false;
    bool fExternal = false;

    void setNumber(const OSSymbol *key, long long value) {
        if (!key) return;
        OSNumber *number = OSNumber::withNumber(static_cast<unsigned long long>(value), 32);
        if (!number) return;
        setPSProperty(key, number);
        number->release();
    }

    void setFlag(const OSSymbol *key, bool value) {
        if (!key) return;
        setPSProperty(key, value ? kOSBooleanTrue : kOSBooleanFalse);
    }

public:
    bool start(IOService *provider) override {
        if (!IOPMPowerSource::start(provider)) return false;
        fFullyCharged = OSSymbol::withCString("FullyCharged");
        fDesignCapacity = OSSymbol::withCString("DesignCapacity");
        fRawCurrentCap = OSSymbol::withCString("AppleRawCurrentCapacity");
        fRawMaxCap = OSSymbol::withCString("AppleRawMaxCapacity");
        fNomChargeCap = OSSymbol::withCString("NominalChargeCapacity");
        fInstantAmperage = OSSymbol::withCString("InstantAmperage");
        fRawExternal = OSSymbol::withCString("AppleRawExternalConnected");
        fTemperature = OSSymbol::withCString("Temperature");
        fTransportKey = OSSymbol::withCString("TransportType");
        fTransportVal = OSSymbol::withCString("Internal");
        fTypeKey = OSSymbol::withCString("Type");
        fTypeVal = OSSymbol::withCString("InternalBattery");
        fAdapterDetailsKey = OSSymbol::withCString(kIOPMPSAdapterDetailsKey);
        return fFullyCharged && fDesignCapacity && fRawCurrentCap && fRawMaxCap &&
               fNomChargeCap && fInstantAmperage && fRawExternal && fTemperature &&
               fTransportKey && fTransportVal && fTypeKey && fTypeVal && fAdapterDetailsKey;
    }

    void stop(IOService *provider) override {
        OSSafeReleaseNULL(fFullyCharged);
        OSSafeReleaseNULL(fDesignCapacity);
        OSSafeReleaseNULL(fRawCurrentCap);
        OSSafeReleaseNULL(fRawMaxCap);
        OSSafeReleaseNULL(fNomChargeCap);
        OSSafeReleaseNULL(fInstantAmperage);
        OSSafeReleaseNULL(fRawExternal);
        OSSafeReleaseNULL(fTemperature);
        OSSafeReleaseNULL(fTransportKey);
        OSSafeReleaseNULL(fTransportVal);
        OSSafeReleaseNULL(fTypeKey);
        OSSafeReleaseNULL(fTypeVal);
        OSSafeReleaseNULL(fAdapterDetailsKey);
        IOPMPowerSource::stop(provider);
    }

    void update(const BatterySample &s) {
        setBatteryInstalled(s.present);
        setExternalConnected(s.external);
        setExternalChargeCapable(s.external);
        setFlag(fRawExternal, s.external);
        setIsCharging(s.charging);
        setCurrentCapacity(s.present ? s.percent : 0u);
        setMaxCapacity(100u);
        setVoltage(s.voltage_mv > 0 ? static_cast<unsigned>(s.voltage_mv) : 0u);
        setAmperage(s.current_ma);
        setNumber(fInstantAmperage, s.current_ma);
        if (s.cycles > 0u) setCycleCount(s.cycles);
        setAtWarnLevel(s.present && !s.external && s.percent <= 20u);
        setAtCriticalLevel(s.present && !s.external && s.percent <= 5u);

        unsigned minutes = BAT_TIME_UNKNOWN;
        if (s.charging && s.ttf_min > 0u && s.ttf_min < 0x7FFFu) {
            minutes = s.ttf_min;
        } else if (!s.charging && s.tte_min > 0u && s.tte_min < 0x7FFFu) {
            minutes = s.tte_min;
        } else {
            const int mag = s.current_ma < 0 ? -s.current_ma : s.current_ma;
            const unsigned baseCap = s.full_mah ? s.full_mah : (s.design_mah ? s.design_mah : BAT_DESIGN_MAH);
            if (s.present && mag > 20) {
                const unsigned long long ma = static_cast<unsigned long long>(mag);
                const unsigned long long cap =
                    (s.charging ? (100u - s.percent) : s.percent) * static_cast<unsigned long long>(baseCap) / 100ULL;
                const unsigned long long est = cap * 60ULL / ma;
                if (est < 0x7FFFULL) minutes = static_cast<unsigned>(est);
            }
        }
        setTimeRemaining(static_cast<int>(minutes));

        setFlag(fFullyCharged, s.full);
        const unsigned designMah = s.design_mah ? s.design_mah : BAT_DESIGN_MAH;
        setNumber(fDesignCapacity, designMah);
        if (s.rem_mah > 0u) setNumber(fRawCurrentCap, s.rem_mah);
        if (s.full_mah > 0u) {
            setNumber(fRawMaxCap, s.full_mah);
            setNumber(fNomChargeCap, s.full_mah);
        }
        if (s.temp_valid) setNumber(fTemperature, s.temp_centi_c > 0 ? s.temp_centi_c : 0);
        setPSProperty(fTransportKey, const_cast<OSSymbol *>(fTransportVal));
        setPSProperty(fTypeKey, const_cast<OSSymbol *>(fTypeVal));

        OSDictionary *adapter = OSDictionary::withCapacity(4);
        if (adapter) {
            const uint32_t fam = s.external ? 0xe0004004u : 0xe0004007u;
            OSNumber *family = OSNumber::withNumber(fam, 32);
            if (family) {
                adapter->setObject(kIOPMPSAdapterDetailsFamilyKey, family);
                family->release();
            }
            if (s.external) {
                const unsigned ma = s.current_ma > 500 ? static_cast<unsigned>(s.current_ma) : 1500u;
                const unsigned watts = (ma * 5u + 500u) / 1000u;
                OSNumber *w = OSNumber::withNumber(watts ? watts : 5u, 32);
                OSNumber *mv = OSNumber::withNumber(5000u, 32);
                OSNumber *cur = OSNumber::withNumber(ma, 32);
                if (w) { adapter->setObject(kIOPMPSAdapterDetailsWattsKey, w); w->release(); }
                if (mv) { adapter->setObject("AdapterVoltage", mv); mv->release(); }
                if (cur) { adapter->setObject(kIOPMPSAdapterDetailsAmperageKey, cur); cur->release(); }
            }
            setPSProperty(fAdapterDetailsKey, adapter);
            adapter->release();
        }

        updateStatus();
        if (!fPublished) {
            fPublished = true;
            j716f_battery_published = 1u;
            char temperature[16] = "";
            if (s.temp_valid) formatTemp(s.temp_centi_c, temperature, sizeof(temperature));
            IOLog("[J716F bat] published mode=%u %u%% %dmV %+dmA %s cap=%u/%u/%umAh stg=%u%s%s\n",
                  gMode, s.percent, s.voltage_mv, s.current_ma,
                  s.temp_valid ? temperature : "n/a",
                  s.rem_mah, s.full_mah, designMah, s.stage,
                  s.charging ? " chg" : "", s.external ? " ext" : "");
        }
        if (!fHasExternal || fExternal != s.external) {
            IOPMrootDomain *domain = IOService::getPMRootDomain();
            if (domain) {
                domain->receivePowerNotification(kIOPMSetACAdaptorConnected | (s.external ? kIOPMSetValue : 0u));
            }
            fHasExternal = true;
            fExternal = s.external;
        }
    }
};

OSDefineMetaClassAndStructors(J716fBattery, IOPMPowerSource)

namespace {

J716fBattery *gBattery = nullptr;

int loadClass() {
    static int state = 0;
    if (state) return state > 0 ? 0 : state;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        state = -1;
        return state;
    }
    j716f_battery_static_init();
    state = OSMetaClass::postModLoad(handle) ? -2 : 1;
    return state > 0 ? 0 : state;
}

unsigned verifyMatch(J716fBattery *battery) {
    OSDictionary *matching = IOService::serviceMatching("IOPMPowerSource");
    IOService *found = matching ? IOService::copyMatchingService(matching) : nullptr;
    const unsigned result = found == battery ? 1u : (found ? 2u : 0u);
    if (found) found->release();
    OSSafeReleaseNULL(matching);
    return result;
}

bool attachBattery(const BatterySample &sample) {
    if (loadClass()) return false;
    J716fBattery *battery = new J716fBattery;
    if (!battery) return false;
    if (!battery->init()) {
        battery->release();
        return false;
    }
    IOService *domain = IOService::getPMRootDomain();
    if (!domain || !battery->attach(domain) || !battery->start(domain)) {
        battery->release();
        return false;
    }
    battery->setName("J716fBattery");
    battery->update(sample);
    battery->registerService(kIOServiceSynchronous);
    battery->retain();
    gBattery = battery;
    j716f_battery_match = verifyMatch(battery);
    IOLog("[J716F bat] IOPMPowerSource match=%u\n", j716f_battery_match);
    return true;
}

void batteryThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "tb371-battery");
    if (gMode == 3u) {
        const int rc = initTb371Hardware();
        if (rc) {
            j716f_battery_error = rc;
            snprintf(j716f_battery_row, sizeof(j716f_battery_row), "SE3/MM8013 init failed rc=%d", rc);
            j716f_battery_changes = j716f_battery_changes + 1u;
            return;
        }
    }

    bool publishFailLogged = false;
    bool first = true;
    for (;;) {
        BatterySample sample = {};
        const int rc = sampleNow(&sample);
        if (rc) {
            j716f_battery_error = rc;
            const unsigned failNum = gFailures++;
            if (gMode == 3u) {
                uint8_t stg = 0, usb = 0, bat = 0;
                const bool smb = gSmbReady && !read8(gChgr, BAT_SMB_CHG_STAGE, &stg) &&
                                 !read8(gUsbIn, BAT_SMB_USBIN_RT_STS, &usb) &&
                                 !read8(gBatIf, BAT_SMB_BATIF_RT_STS, &bat);
                snprintf(j716f_battery_row, sizeof(j716f_battery_row),
                         "no sample rc=%d i2c=%u/%u err=%u st=0x%x gs=0x%x ios=0x%x smb=%u/%u/%u",
                         rc, gI2cReads, gI2cErrors, gI2cLastErr, gI2cLastSt,
                         gSe3.va ? mmioRd(gSe3.va, TB371_BAT_SE_GENI_STATUS) : 0u,
                         gSe3.va ? mmioRd(gSe3.va, TB371_BAT_SE_IOS) : 0u,
                         smb ? (stg & 7u) : 9u,
                         smb ? ((usb & BAT_SMB_USBIN_PLUGIN) ? 1u : 0u) : 9u,
                         smb ? ((bat & BAT_SMB_BATT_MISSING) == 0u ? 1u : 0u) : 9u);
                if (!failNum) j716f_battery_changes = j716f_battery_changes + 1u;
            } else if (!failNum) {
                snprintf(j716f_battery_row, sizeof(j716f_battery_row), "no sample (PM8150B FG did not answer)");
                j716f_battery_changes = j716f_battery_changes + 1u;
            }
        } else {
            const bool changed = first || sample.percent != gSample.percent ||
                                 sample.charging != gSample.charging ||
                                 sample.external != gSample.external ||
                                 sample.stage != gSample.stage ||
                                 sample.voltage_mv != gSample.voltage_mv ||
                                 sample.current_ma != gSample.current_ma;
            first = false;
            gSample = sample;
            gFailures = 0;
            j716f_battery_error = 0;
            if (!gBattery) {
                if (!attachBattery(sample)) {
                    j716f_battery_error = -20;
                    if (!publishFailLogged) {
                        publishFailLogged = true;
                        IOLog("[J716F bat] publish failed, retrying every %us\n", kPollMs / 1000u);
                    }
                } else {
                    publishRow(sample);
                    j716f_battery_changes = j716f_battery_changes + 1u;
                }
            } else {
                gBattery->update(sample);
                if (!j716f_battery_match) {
                    const unsigned found = verifyMatch(gBattery);
                    if (found) j716f_battery_match = found;
                }
                publishRow(sample);
                if (changed) j716f_battery_changes = j716f_battery_changes + 1u;
            }
        }
        IOSleep(kPollMs);
    }
}

int mapHardwarePm8150b() {
    if (!mapSpmiBase()) return -1;

    static const struct { uint32_t ppid; volatile uint32_t **observer; } kMap[] = {
        {BAT_PPID_FG_SOC, &gFgSoc},
        {BAT_PPID_FG_INFO, &gFgInfo},
        {BAT_PPID_FG_MEMIF, &gFgMemIf},
        {BAT_PPID_SMB_CHGR, &gChgr},
        {BAT_PPID_SMB_BATIF, &gBatIf},
        {BAT_PPID_SMB_USBIN, &gUsbIn},
        {BAT_PPID_SMB_MISC, &gMisc},
    };
    for (unsigned i = 0; i < sizeof(kMap) / sizeof(kMap[0]); ++i) {
        uint32_t apid = 0;
        if (apidOf(kMap[i].ppid, &apid)) {
            snprintf(j716f_battery_row, sizeof(j716f_battery_row),
                     "SPMI missing PPID 0x%x (apids=%u)", kMap[i].ppid, gApids);
            j716f_battery_changes = j716f_battery_changes + 1u;
            return -4;
        }
        *kMap[i].observer = pageOf(kSpmiObsrvr + kSpmiObsApidStride * apid);
        if (!*kMap[i].observer) return -5;
    }
    if (gMode == 2u) {
        uint32_t apid = 0;
        if (apidOf(BAT_PPID_FG_MEMIF, &apid)) return -6;
        gFgMemIfCh = pageOf(kSpmiChnls + kSpmiChnlStride * apid);
        if (!gFgMemIfCh) return -7;
    }
    gSmbReady = true;
    return 0;
}

} // namespace

extern "C" void j716f_battery_snapshot(char *out, size_t cap) {
    if (!out || cap == 0) return;
    snprintf(out, cap, "[usb] BATTERY: mode=%u pub=%u match=%u err=%d %s\r\n",
             gMode, j716f_battery_published, j716f_battery_match, j716f_battery_error,
             j716f_battery_row[0] ? j716f_battery_row : "(pending)");
}

extern "C" void j716f_battery_probe(void) {
    static int started = 0;
    unsigned mode = 0;
    if (!PE_parse_boot_argn("j716f-battery", &mode, sizeof(mode)) || !mode || mode > 3u) {
        return;
    }
    if (__atomic_exchange_n(&started, 1, __ATOMIC_ACQ_REL)) return;
    gMode = mode;
    IOLog("[J716F bat] probe mode=%u\n", gMode);
    if (gMode <= 2u) {
        const int rc = mapHardwarePm8150b();
        if (rc) {
            j716f_battery_error = rc;
            IOLog("[J716F bat] SPMI map failed rc=%d\n", rc);
            return;
        }
    }
    thread_t thread = nullptr;
    if (kernel_thread_start(batteryThread, nullptr, &thread) == KERN_SUCCESS && thread) {
        thread_deallocate(thread);
    } else {
        j716f_battery_error = -12;
    }
}
