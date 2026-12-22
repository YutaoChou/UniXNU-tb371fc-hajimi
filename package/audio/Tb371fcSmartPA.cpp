// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB371FC quad NXP TFA9894 SmartPA driver on qupv3_se15_i2c (0x00884000).
// Configures SM8250 GCC wrapper-2 SE1 (preserving BIT(4) used by Touch SPI SE14!),
// muxes SOUTH GPIO 44/45 (qup15) and NORTH reset GPIOs 115/116/118/117, probes
// reg 0x03 on 0x34/0x37/0x36/0x35, runs revision-matched tfa9894_specific() + TDM
// 4-slot 32-bit 48 kHz setup, and unmutes in pure-I2C DSP-bypass mode once PRI_TDM starts.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <pexpert/pexpert.h>
#include "GeniI2c.h"
#include "Tb371fcSmartPABoard.h"

namespace {

constexpr uint32_t kPinPullBits     = 0x003u;
constexpr uint32_t kPinMuxBits      = 0x03cu;
constexpr uint32_t kPinDriveBits    = 0x1c0u;
constexpr uint32_t kPinOutputEnable = 1u << 9;
constexpr uint32_t kPinOutBit       = 1u << 1;

constexpr uint32_t kPollUs = 250u, kPollTries = 40u;

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

Window gGcc, gSe, gTlmm;
GeniI2c gBus;
bool gBusReady;
bool gRcgOk;
bool gProbed;
bool gPlayed;
uint32_t gFoundMask;
uint32_t gPlayedMask;
uint32_t gResetInverted;
uint16_t gRevs[TB371FC_PA_COUNT];
uint16_t gStatus0[TB371FC_PA_COUNT];
uint16_t gStatus1[TB371FC_PA_COUNT];
uint16_t gStatus4[TB371FC_PA_COUNT];
uint32_t gProbeRcs[TB371FC_PA_COUNT];
uint32_t gTransfers, gErrors;
uint32_t gErrClass, gErrStatus;

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

uint32_t rd(volatile uint32_t *base, uint32_t reg) { return base[reg / 4u]; }

void wr(volatile uint32_t *base, uint32_t reg, uint32_t value) {
    base[reg / 4u] = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t ioRead(void *ctx, uint32_t reg) { return rd(static_cast<volatile uint32_t *>(ctx), reg); }
void ioWrite(void *ctx, uint32_t reg, uint32_t value) { wr(static_cast<volatile uint32_t *>(ctx), reg, value); }

bool clocksOn() {
    if (!gGcc.va) return false;
    // Shared with Touch SPI SE14 (BIT(0..4)): OR only, never clear existing bits.
    wr(gGcc.va, TB371FC_PA_GCC_VOTE, rd(gGcc.va, TB371FC_PA_GCC_VOTE) | TB371FC_PA_GCC_VOTE_BITS);
    static const uint32_t kHalt[] = {
        TB371FC_PA_WRAP2_M_AHB_CBCR,
        TB371FC_PA_WRAP2_S_AHB_CBCR,
        TB371FC_PA_WRAP2_CORE_CBCR,
        TB371FC_PA_WRAP2_CORE2X_CBCR,
        TB371FC_PA_WRAP2_S1_CBCR,
    };
    for (uint32_t halt : kHalt) {
        if (rd(gGcc.va, halt) & (1u << 1)) continue;  // HW_CTL auto-gated branch (e.g. s_ahb)
        unsigned us = 0;
        while ((rd(gGcc.va, halt) & (1u << 31)) && us < 200u) {
            IODelay(1);
            ++us;
        }
        if (us >= 200u) {
            IOLog("[pa] halt 0x%05x stuck (val=0x%08x)\n", halt, rd(gGcc.va, halt));
            return false;
        }
    }
    return true;
}

bool startSe15Root() {
    if (!gGcc.va) return false;
    const uint32_t preCmd = rd(gGcc.va, TB371FC_PA_S1_RCG_CMD);
    const uint32_t preCfg = rd(gGcc.va, TB371FC_PA_S1_RCG_CFG);
    if (preCmd == 0xffffffffu) {
        IOLog("[pa] gcc not readable\n");
        return false;
    }
    wr(gGcc.va, TB371FC_PA_S1_RCG_CMD, preCmd | TB371FC_PA_RCG_ROOT_EN);
    wr(gGcc.va, TB371FC_PA_S1_RCG_CFG, TB371FC_PA_RCG_CFG_CXO19M);
    wr(gGcc.va, TB371FC_PA_S1_RCG_CMD, preCmd | TB371FC_PA_RCG_ROOT_EN | TB371FC_PA_RCG_UPDATE);
    for (unsigned i = 0; i < 50u; ++i) {
        const uint32_t cmd = rd(gGcc.va, TB371FC_PA_S1_RCG_CMD);
        if (!(cmd & TB371FC_PA_RCG_ROOT_OFF) && !(cmd & TB371FC_PA_RCG_UPDATE)) {
            gRcgOk = true;
            break;
        }
        IOSleep(1);
    }
    wr(gGcc.va, TB371FC_PA_S1_RCG_CMD, rd(gGcc.va, TB371FC_PA_S1_RCG_CMD) & ~TB371FC_PA_RCG_ROOT_EN);
    IOLog("[pa] se15 rcg pre cfg=0x%08x cmd=0x%08x -> cfg=0x%08x cmd=0x%08x ok=%d s1=0x%08x\n",
            preCfg, preCmd, rd(gGcc.va, TB371FC_PA_S1_RCG_CFG), rd(gGcc.va, TB371FC_PA_S1_RCG_CMD),
            gRcgOk, rd(gGcc.va, TB371FC_PA_WRAP2_S1_CBCR));
    return gRcgOk;
}

bool configurePins() {
    if (!gTlmm.va) return false;
    // Configure all 4 NORTH-tile reset GPIOs as output without forcing an active level yet.
    for (unsigned i = 0; i < TB371FC_PA_COUNT; ++i) {
        const uint32_t ctl = tb371fc_pa_tlmm_ctl(TB371FC_PA_TILE_NORTH, kTb371fcPaSlots[i].reset_gpio);
        wr(gTlmm.va, ctl, (rd(gTlmm.va, ctl) & ~(kPinPullBits | kPinMuxBits | kPinDriveBits)) | kPinOutputEnable);
    }
    // Mux SOUTH-tile GPIO 44 (SDA) and GPIO 45 (SCL) to func 1 (qup15), 2 mA, no pull.
    const uint32_t sdaCtl = tb371fc_pa_tlmm_ctl(TB371FC_PA_TILE_SOUTH, TB371FC_PA_GPIO_SDA);
    const uint32_t sclCtl = tb371fc_pa_tlmm_ctl(TB371FC_PA_TILE_SOUTH, TB371FC_PA_GPIO_SCL);
    wr(gTlmm.va, sdaCtl, (rd(gTlmm.va, sdaCtl) & ~(kPinPullBits | kPinMuxBits | kPinDriveBits)) | (TB371FC_PA_I2C_FUNC_QUP15 << 2));
    wr(gTlmm.va, sclCtl, (rd(gTlmm.va, sclCtl) & ~(kPinPullBits | kPinMuxBits | kPinDriveBits)) | (TB371FC_PA_I2C_FUNC_QUP15 << 2));
    IOLog("[pa] pins sda44=0x%08x scl45=0x%08x rst115=0x%08x/0x%08x\n",
            rd(gTlmm.va, sdaCtl), rd(gTlmm.va, sclCtl),
            rd(gTlmm.va, tb371fc_pa_tlmm_ctl(TB371FC_PA_TILE_NORTH, TB371FC_PA_RST_PRI_L)),
            rd(gTlmm.va, tb371fc_pa_tlmm_ctl(TB371FC_PA_TILE_NORTH, TB371FC_PA_RST_PRI_L) + 4u));
    return true;
}

void pulseResets(bool invert) {
    if (!gTlmm.va) return;
    // Standard TFA98xx reset-polarity=0 (active-high): assert HIGH 2 ms, release LOW, wait 20 ms.
    const uint32_t assertVal  = invert ? 0u : kPinOutBit;
    const uint32_t releaseVal = invert ? kPinOutBit : 0u;
    for (unsigned i = 0; i < TB371FC_PA_COUNT; ++i) {
        const uint32_t io = tb371fc_pa_tlmm_ctl(TB371FC_PA_TILE_NORTH, kTb371fcPaSlots[i].reset_gpio) + 4u;
        wr(gTlmm.va, io, assertVal);
    }
    IOSleep(2);
    for (unsigned i = 0; i < TB371FC_PA_COUNT; ++i) {
        const uint32_t io = tb371fc_pa_tlmm_ctl(TB371FC_PA_TILE_NORTH, kTb371fcPaSlots[i].reset_gpio) + 4u;
        wr(gTlmm.va, io, releaseVal);
    }
    IOSleep(30);
}

void programSe15Timing() {
    wr(gSe.va, GENI_IF_DISABLE, 1u);
    wr(gSe.va, TB371FC_PA_SE_CLK_SEL, 0u);
    wr(gSe.va, GENI_CLK_CFG, (rd(gSe.va, GENI_CLK_CFG) & ~0xf0u) | (TB371FC_PA_SE_CLK_DIV << 4) | 1u);
    wr(gSe.va, GENI_SCL_COUNTERS,
       (TB371FC_PA_SE_T_HIGH << 20) | (TB371FC_PA_SE_T_LOW << 10) | TB371FC_PA_SE_T_CYCLE);
    wr(gSe.va, GENI_IF_DISABLE, 0u);
}

int xfer(const uint8_t *write, uint32_t writeLen, uint32_t readLen) {
    if (!gBusReady) return -1;
    const int rc = readLen ? geni_i2c_start_read_bytes(&gBus, write, writeLen, readLen)
                           : geni_i2c_start_write_bytes(&gBus, write, writeLen);
    if (rc) {
        gErrClass = GeniErrBusy;
        ++gErrors;
        return -1;
    }
    for (uint32_t i = 0; i < kPollTries; ++i) {
        const int state = geni_i2c_poll(&gBus);
        if (state == GeniDone) {
            ++gTransfers;
            return 0;
        }
        if (state == GeniFailed) {
            gErrClass = gBus.error;
            gErrStatus = gBus.error_status;
            ++gErrors;
            return -2;
        }
        IODelay(kPollUs);
    }
    geni_i2c_timeout(&gBus);
    gErrClass = GeniErrTimeout;
    gErrStatus = gBus.error_status;
    ++gErrors;
    return -3;
}

bool selectAddr(uint8_t addr) {
    if (gBus.address == addr) return true;
    if (geni_i2c_busy(&gBus)) return false;
    gBus.address = addr;
    return true;
}

bool writeReg16(uint8_t addr, uint8_t reg, uint16_t val) {
    if (!selectAddr(addr)) return false;
    const uint8_t bytes[3] = {reg, static_cast<uint8_t>(val >> 8), static_cast<uint8_t>(val & 0xffu)};
    return xfer(bytes, 3u, 0u) == 0;
}

bool readReg16(uint8_t addr, uint8_t reg, uint16_t *out) {
    if (!selectAddr(addr)) return false;
    if (xfer(&reg, 1u, 2u) != 0) return false;
    const uint8_t hi = static_cast<uint8_t>(gBus.rx & 0xffu);
    const uint8_t lo = static_cast<uint8_t>((gBus.rx >> 8) & 0xffu);
    *out = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    return true;
}

bool updateReg16(uint8_t addr, uint8_t reg, uint16_t mask, uint16_t val) {
    if (mask == 0xffffu) return writeReg16(addr, reg, val);
    uint16_t cur = 0;
    if (!readReg16(addr, reg, &cur)) return false;
    return writeReg16(addr, reg, static_cast<uint16_t>((cur & ~mask) | (val & mask)));
}

void applyOps(uint8_t addr, const Tb371fcPaRegOp *ops, uint32_t count) {
    for (uint32_t i = 0; i < count; ++i) {
        (void)updateReg16(addr, ops[i].reg, ops[i].mask, ops[i].val);
    }
}

bool initOneTfa9894(unsigned idx, uint16_t rev) {
    const Tb371fcPaSlot &s = kTb371fcPaSlots[idx];
    // 1. Unlock hidden registers (exact tfa9894_specific() preamble).
    if (!writeReg16(s.addr, TFA9894_REG_KEY2, 0x5a6bu)) return false;
    uint16_t seed = 0;
    if (!readReg16(s.addr, TFA9894_REG_KEY1_SEED, &seed)) return false;
    if (!writeReg16(s.addr, TFA9894_REG_KEY1, static_cast<uint16_t>(seed ^ 0x005au))) return false;

    // 2. Apply revision-specific tfa9894_specific() register writes.
    const Tb371fcPaRegOp *spec = nullptr;
    const uint32_t specCount = tb371fc_pa_spec_ops(rev, &spec);
    if (spec && specCount) applyOps(s.addr, spec, specCount);

    // 3. Apply TB371FC common TDM + boost configuration.
    applyOps(s.addr, kTfa9894BoardCommon,
             static_cast<uint32_t>(sizeof(kTfa9894BoardCommon) / sizeof(kTfa9894BoardCommon[0])));

    // Optional boot-arg override for TDM sample width (default 32-bit MSB-aligned as in tfa98xx_QS.cnt;
    // tb371-pa-sbits=16 sets TDMSSIZE=15 for strict 16-bit sample width).
    unsigned sbits = 32u;
    if (PE_parse_boot_argn("tb371-pa-sbits", &sbits, sizeof(sbits)) && sbits == 16u) {
        (void)updateReg16(s.addr, TFA9894_REG_TDM_CFG2, 0x7c00u, static_cast<uint16_t>(15u << 10));
    }

    // 4. Per-speaker TDM slot mapping (0x23 TX slots, 0x24 RX TDMSPKS=slot 0..3).
    (void)updateReg16(s.addr, TFA9894_REG_TDM_CFG3, 0x00ffu, s.tdm_cfg3);
    (void)updateReg16(s.addr, TFA9894_REG_TDM_CFG4, 0xf0ffu, s.tdm_cfg4);

    // 5. Keep in standby/muted (PWDN=1, MUTE=1) until PRI_TDM clock is running.
    (void)updateReg16(s.addr, TFA9894_REG_AUDIO_MUTE, 0x0008u, 0x0008u);
    (void)updateReg16(s.addr, TFA9894_REG_SYS_CTRL0, 0x0001u, 0x0001u);
    return true;
}

uint32_t probeAll() {
    uint32_t found = 0;
    for (unsigned i = 0; i < TB371FC_PA_COUNT; ++i) {
        uint16_t rev = 0;
        const bool ok = readReg16(kTb371fcPaSlots[i].addr, TFA9894_REG_REV, &rev);
        gRevs[i] = rev;
        gProbeRcs[i] = ok ? 0u : (gErrClass == GeniErrBus ? 2u : (gErrClass == GeniErrTimeout ? 3u : 1u));
        if (ok && rev != 0u && rev != 0xffffu) found |= 1u << i;
    }
    return found;
}

}  // namespace

extern "C" void tb371fc_smartpa_probe(void) {
    if (gProbed) return;
    unsigned paEn = 0, audioEn = 0;
    PE_parse_boot_argn("tb371-pa", &paEn, sizeof(paEn));
    PE_parse_boot_argn("tb371-audio", &audioEn, sizeof(audioEn));
    if (!paEn && !audioEn) return;
    gProbed = true;

    IOLog("[pa] start tb371-pa=%u tb371-audio=%u se=0x%llx\n", paEn, audioEn, TB371FC_PA_SE_BASE);
    if (!mapWindow(gGcc, TB371FC_PA_GCC_BASE, TB371FC_PA_GCC_SIZE) ||
        !mapWindow(gSe, TB371FC_PA_SE_BASE, TB371FC_PA_SE_SIZE) ||
        !mapWindow(gTlmm, TB371FC_PA_TLMM_BASE, TB371FC_PA_TLMM_SIZE)) {
        IOLog("[pa] map failed gcc=%d se=%d tlmm=%d\n", gGcc.va != nullptr, gSe.va != nullptr, gTlmm.va != nullptr);
        return;
    }
    if (!clocksOn()) {
        IOLog("[pa] wrap2 clocks did not come up\n");
        return;
    }
    (void)startSe15Root();
    if (!configurePins()) return;
    programSe15Timing();

    const GeniIo io = {ioRead, ioWrite, const_cast<uint32_t *>(gSe.va)};
    uint32_t config = 0;
    if (geni_i2c_prepare(&gBus, &io, TB371FC_PA_ADDR_PRI_L, &config) != 0) {
        IOLog("[pa] geni not usable proto=%u clk=0x%08x scl=0x%08x ifdis=%u\n",
                config >> 24, config & 0xffffffu, rd(gSe.va, GENI_SCL_COUNTERS),
                rd(gSe.va, GENI_IF_DISABLE) & 1u);
        return;
    }
    gBusReady = true;
    IOLog("[pa] geni ready proto=%u clk=0x%08x\n", config >> 24, config & 0xffffffu);

    for (unsigned inv = 0; inv < 2u; ++inv) {
        pulseResets(inv != 0u);
        const uint32_t found = probeAll();
        IOLog("[pa] probe inv=%u found=0x%x rev=0x%04x,0x%04x,0x%04x,0x%04x rc=%u,%u,%u,%u err=%u st=0x%08x\n",
                inv, found, gRevs[0], gRevs[1], gRevs[2], gRevs[3],
                gProbeRcs[0], gProbeRcs[1], gProbeRcs[2], gProbeRcs[3], gErrClass, gErrStatus);
        if (found) {
            gFoundMask = found;
            gResetInverted = inv;
            unsigned inited = 0;
            for (unsigned i = 0; i < TB371FC_PA_COUNT; ++i) {
                if (!(found & (1u << i))) continue;
                if (initOneTfa9894(i, gRevs[i])) ++inited;
            }
            IOLog("[pa] tfa9894 init done slots=%u/4 transfers=%u errors=%u\n", inited, gTransfers, gErrors);
            return;
        }
    }
    IOLog("[pa] no amplifier answered transfers=%u errors=%u\n", gTransfers, gErrors);
}

extern "C" uint32_t tb371fc_smartpa_play(void) {
    if (gPlayed) return gPlayedMask;
    if (!gBusReady || !gFoundMask) return 0u;
    unsigned ready = 0;
    // Phase 1: TFA_STATE_INIT_CF (MANAOOSC=0, DCINSEL=0, AMPINSEL=0, MANSCONF=1, PWDN=0, SBSL=0).
    for (unsigned i = 0; i < TB371FC_PA_COUNT; ++i) {
        if (!(gFoundMask & (1u << i))) continue;
        const uint8_t addr = kTb371fcPaSlots[i].addr;
        applyOps(addr, kTfa9894BypassPowerOn,
                 static_cast<uint32_t>(sizeof(kTfa9894BypassPowerOn) / sizeof(kTfa9894BypassPowerOn[0])));
        gPlayedMask |= 1u << i;
        ++ready;
    }
    // Wait up to 50 ms for all active amplifiers to lock PLL and assert CLKS (reg 0x10 bit 6).
    unsigned clksMask = 0u, waitedMs = 0u;
    for (unsigned ms = 0; ms < 50u; ++ms) {
        clksMask = 0u;
        for (unsigned i = 0; i < TB371FC_PA_COUNT; ++i) {
            if (!(gFoundMask & (1u << i))) continue;
            uint16_t st0 = 0;
            if (readReg16(kTb371fcPaSlots[i].addr, TFA9894_REG_STATUS0, &st0)) {
                gStatus0[i] = st0;
                if (st0 & TFA9894_STATUS0_CLKS) clksMask |= 1u << i;
            }
        }
        waitedMs = ms;
        if ((clksMask & gFoundMask) == gFoundMask) break;
        IOSleep(1);
    }
    // Phase 2: TFA_STATE_OPERATING (SBSL=1) + unmute (CFSM=0).
    for (unsigned i = 0; i < TB371FC_PA_COUNT; ++i) {
        if (!(gFoundMask & (1u << i))) continue;
        const uint8_t addr = kTb371fcPaSlots[i].addr;
        applyOps(addr, kTfa9894BypassPlay,
                 static_cast<uint32_t>(sizeof(kTfa9894BypassPlay) / sizeof(kTfa9894BypassPlay[0])));
    }
    IOSleep(15);
    uint16_t r00 = 0, r01 = 0, r04 = 0, r51 = 0;
    for (unsigned i = 0; i < TB371FC_PA_COUNT; ++i) {
        if (!(gFoundMask & (1u << i))) continue;
        const uint8_t addr = kTb371fcPaSlots[i].addr;
        (void)readReg16(addr, TFA9894_REG_STATUS0, &gStatus0[i]);
        (void)readReg16(addr, TFA9894_REG_STATUS1, &gStatus1[i]);
        (void)readReg16(addr, TFA9894_REG_STATUS4, &gStatus4[i]);
        if (i == 0u) {
            (void)readReg16(addr, TFA9894_REG_SYS_CTRL0, &r00);
            (void)readReg16(addr, TFA9894_REG_SYS_CTRL1, &r01);
            (void)readReg16(addr, TFA9894_REG_CLK_CTRL, &r04);
            (void)readReg16(addr, TFA9894_REG_AUDIO_MUTE, &r51);
        }
    }
    gPlayed = true;
    IOLog("[pa] play slots=%u mask=0x%x clks=0x%x(%ums) r00=0x%04x r01=0x%04x r04=0x%04x r51=0x%04x "
          "st0=%04x,%04x,%04x,%04x st1=%04x,%04x,%04x,%04x st4=%04x,%04x,%04x,%04x\n",
          ready, gPlayedMask, clksMask, waitedMs, r00, r01, r04, r51,
          gStatus0[0], gStatus0[1], gStatus0[2], gStatus0[3],
          gStatus1[0], gStatus1[1], gStatus1[2], gStatus1[3],
          gStatus4[0], gStatus4[1], gStatus4[2], gStatus4[3]);
    return ready;
}

extern "C" void tb371fc_smartpa_snapshot(char *out, size_t cap) {
    if (!out || !cap) return;
    if (gBusReady && gFoundMask) {
        for (unsigned i = 0; i < TB371FC_PA_COUNT; ++i) {
            if (!(gFoundMask & (1u << i))) continue;
            (void)readReg16(kTb371fcPaSlots[i].addr, TFA9894_REG_STATUS0, &gStatus0[i]);
            (void)readReg16(kTb371fcPaSlots[i].addr, TFA9894_REG_STATUS1, &gStatus1[i]);
            (void)readReg16(kTb371fcPaSlots[i].addr, TFA9894_REG_STATUS4, &gStatus4[i]);
        }
    }
    snprintf(out, cap,
             "pa: probed=%u bus=%u rcg=%u inv=%u found=0x%x played=0x%x "
             "rev=%04x,%04x,%04x,%04x st0=%04x,%04x,%04x,%04x st1=%04x,%04x,%04x,%04x st4=%04x,%04x,%04x,%04x xfer=%u err=%u",
             unsigned(gProbed), unsigned(gBusReady), unsigned(gRcgOk), gResetInverted,
             gFoundMask, gPlayedMask,
             gRevs[0], gRevs[1], gRevs[2], gRevs[3],
             gStatus0[0], gStatus0[1], gStatus0[2], gStatus0[3],
             gStatus1[0], gStatus1[1], gStatus1[2], gStatus1[3],
             gStatus4[0], gStatus4[1], gStatus4[2], gStatus4[3],
             gTransfers, gErrors);
}

extern "C" void tb371fc_smartpa_dump(char *out, size_t cap) {
    if (!out || !cap) return;
    if (!gBusReady || !gFoundMask) {
        snprintf(out, cap, "pa.dump: bus=%u found=0x%x\r\n", unsigned(gBusReady), gFoundMask);
        return;
    }
    static const uint8_t kRegs[] = {0x00u, 0x01u, 0x02u, 0x04u, 0x10u, 0x11u, 0x14u, 0x20u, 0x21u, 0x22u, 0x23u, 0x24u, 0x50u, 0x51u, 0x57u};
    size_t pos = 0;
    for (unsigned i = 0; i < TB371FC_PA_COUNT; ++i) {
        if (!(gFoundMask & (1u << i))) continue;
        const uint8_t addr = kTb371fcPaSlots[i].addr;
        int n = snprintf(out + pos, cap - pos, "%s(0x%02x):", kTb371fcPaSlots[i].name, addr);
        if (n > 0 && static_cast<size_t>(n) < cap - pos) pos += static_cast<size_t>(n);
        for (uint8_t reg : kRegs) {
            uint16_t v = 0;
            const bool ok = readReg16(addr, reg, &v);
            n = snprintf(out + pos, cap - pos, ok ? " %02x=%04x" : " %02x=ERR", reg, v);
            if (n > 0 && static_cast<size_t>(n) < cap - pos) pos += static_cast<size_t>(n);
        }
        n = snprintf(out + pos, cap - pos, "\r\n");
        if (n > 0 && static_cast<size_t>(n) < cap - pos) pos += static_cast<size_t>(n);
    }
}

extern "C" bool tb371fc_smartpa_rw(uint8_t addr, uint8_t reg, bool write, uint16_t val, uint16_t *out) {
    if (!gBusReady) return false;
    if (write) {
        if (!writeReg16(addr, reg, val)) return false;
    }
    uint16_t rb = 0;
    const bool ok = readReg16(addr, reg, &rb);
    if (out) *out = rb;
    return ok;
}
