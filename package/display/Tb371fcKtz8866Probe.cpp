// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB371FC (SM8250) KTZ8866 dual backlight chip probe glue over two GENI I2C
// engines: chip A "ktz,ktz8866a" on qupv3_se5_i2c (0x00994000, gpio12/13 func
// qup5) and chip B "ktz,ktz8866b" on qupv3_se11_i2c (0x00a8c000, gpio60/61 func
// qup11), both at 7-bit 0x11. Wiring copies the hardware-verified Tb371fcSmartPA
// recipe: GCC branch votes OR-ed read-modify-write into the wrappers' shared
// 0x52008 register (0x52010 is wrapper 2's, shared with Touch SPI SE14 -- we
// never touch it), DFS-aware RCG start like J716fBattery se3StartRcg, TLMM mux
// of the four I2C pins, then the SE 100 kHz timing and geni_i2c_prepare.
//
// Stage one writes ONLY the brightness pair 0x04/0x05 and, when the read shows
// it clear, bit 6 of BL_EN (0x08); every other register is read-only, the shared
// enable GPIOs hwen=54/enp=77/enn=78 are left exactly as the boot loader drove
// them, and no chip-init writes happen. The whole driver is dormant unless a
// boot-arg or a debug-port command asks for it:
//   tb371-bl-level=N   N 0..1023: bring the buses up and set that brightness at once
//   tb371-bl=1         bring the buses up and read registers 0x01..0x15 only
// Without either boot-arg nothing is mapped, no clock is voted and no I2C byte
// moves; the debug port's bl.regs / bl.level commands (J716fUsbDebugCdc.cpp)
// reach the same one-shot bring-up on explicit request.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include "GeniI2c.h"
#include "Tb371fcKtz8866.h"
#include "Tb371fcKtz8866Board.h"

namespace {

constexpr uint32_t kPollUs = 250u;
// A set-level job is at most 4 transfers per chip; a register read is 21. Each
// transfer self-expires at TB371FC_KTZ_XFER_TIMEOUT_US, so a full job of nothing
// but timeouts stays well under this ceiling; the guard only stops a wedged pump.
constexpr uint64_t kJobCeilingUs = 2000000u;

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

Window gGcc, gSe[KtzChipCount], gTlmm;
Tb371fcKtz8866 gKtz;
unsigned gBrought;          // one-shot bring-up ran (0/1)
unsigned gReadyMask;        // engines geni_i2c_prepare accepted
int32_t gStage;             // 1 mapped, 2 clocks, 3 rcg, 4 pins, 5 prepared, 6 job done; <0 failure
int32_t gLastError;         // GeniOk or the last job's failure code
uint32_t gJobs, gJobErrors; // jobs started, jobs with at least one chip failure
uint32_t gLevels;           // set-level jobs applied without error
uint32_t gLogLevel;         // level of the last set-level job
char gBusTrace[2][96];      // per-engine bring-up note for the debug snapshot

uint32_t nowUs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return static_cast<uint32_t>(ns / 1000u);
}

uint32_t rd(volatile uint32_t *base, uint32_t reg) { return base[reg / 4u]; }

void wr(volatile uint32_t *base, uint32_t reg, uint32_t value) {
    base[reg / 4u] = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t ioRead(void *ctx, uint32_t reg) { return rd(static_cast<volatile uint32_t *>(ctx), reg); }
void ioWrite(void *ctx, uint32_t reg, uint32_t value) { wr(static_cast<volatile uint32_t *>(ctx), reg, value); }

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

// ORs our ten branch votes into the wrappers' shared enable-vote register and
// waits for each branch's halt bit to clear. Existing bits (PCIe0, battery SE3,
// Bluetooth SE6 and every other driver's) are never cleared.
bool clocksOn() {
    if (!gGcc.va) return false;
    wr(gGcc.va, TB371FC_KTZ_GCC_VOTE, rd(gGcc.va, TB371FC_KTZ_GCC_VOTE) | TB371FC_KTZ_GCC_VOTE_ALL);
    for (unsigned bus = 0; bus < KtzChipCount; ++bus) {
        for (unsigned i = 0; i < 5u; ++i) {
            const uint32_t halt = kTb371fcKtzCbcr[bus][i];
            if (rd(gGcc.va, halt) & TB371FC_KTZ_CBCR_HW_CTL) continue;  // hardware-gated s_ahb branch
            unsigned us = 0;
            while ((rd(gGcc.va, halt) & TB371FC_KTZ_CBCR_CLK_OFF) && us < 200u) {
                IODelay(1);
                ++us;
            }
            if (us >= 200u) {
                IOLog("[TB371FC ktz] halt 0x%05x stuck (0x%08x)\n", halt, rd(gGcc.va, halt));
                return false;
            }
        }
    }
    return true;
}

// One serial engine's root clock. DFS-aware like J716fBattery se3StartRcg: when
// the boot loader left the root on dynamic frequency scaling its CFG register is
// off limits (perf0 = CXO 19.2 MHz is what our SE timing constants assume), and
// only the branch's CLK_OFF bit says whether the clock really runs.
bool startRcg(unsigned bus) {
    const Tb371fcKtzBus &b = kTb371fcKtzBus[bus];
    const uint32_t dfs = rd(gGcc.va, b.rcg_cmd + TB371FC_KTZ_RCG_DFS_CTRL_OFF);
    const uint32_t preCmd = rd(gGcc.va, b.rcg_cmd);
    if (preCmd == 0xffffffffu) return false;
    bool ok = false;
    if (dfs & 1u) {
        // Never clear SE_CMD_DFS_EN while the SE's DFS interface is live: the root
        // would stall on the GCC DFS handshake ACK (see J716fBattery se3StartRcg).
        ok = !(rd(gGcc.va, b.cbcr) & TB371FC_KTZ_CBCR_CLK_OFF);
    } else {
        wr(gGcc.va, b.rcg_cmd, preCmd | TB371FC_KTZ_RCG_ROOT_EN);
        wr(gGcc.va, b.rcg_cmd + TB371FC_KTZ_RCG_CFG_OFF, TB371FC_KTZ_RCG_CFG_CXO19M);
        wr(gGcc.va, b.rcg_cmd, preCmd | TB371FC_KTZ_RCG_ROOT_EN | TB371FC_KTZ_RCG_UPDATE);
        for (unsigned i = 0; i < 50u; ++i) {
            const uint32_t cmd = rd(gGcc.va, b.rcg_cmd);
            if (!(cmd & TB371FC_KTZ_RCG_ROOT_OFF) && !(cmd & TB371FC_KTZ_RCG_UPDATE)) {
                ok = true;
                break;
            }
            IOSleep(1);
        }
        wr(gGcc.va, b.rcg_cmd, rd(gGcc.va, b.rcg_cmd) & ~TB371FC_KTZ_RCG_ROOT_EN);
    }
    IOLog("[TB371FC ktz] se%u rcg dfs=0x%x cmd=0x%08x ok=%d cbcr=0x%08x\n",
          bus == KtzChipA ? 5u : 11u, dfs, rd(gGcc.va, b.rcg_cmd), ok ? 1 : 0, rd(gGcc.va, b.cbcr));
    return ok;
}

// Muxes the engine's two I2C pins to their QUP function, 2 mA, no pull, every
// other field of the pin control register kept. Output-enable and the GPIO
// output registers are NOT touched: these pins belong to the QUP once muxed.
bool configurePins() {
    if (!gTlmm.va) return false;
    for (unsigned bus = 0; bus < KtzChipCount; ++bus) {
        for (unsigned pin = 0; pin < 2u; ++pin) {
            const uint32_t ctl = tb371fc_ktz_pin_ctl(bus, pin);
            wr(gTlmm.va, ctl, tb371fc_ktz_pin_mux(rd(gTlmm.va, ctl), bus));
        }
    }
    return true;
}

// SE 100 kHz timing at the 19.2 MHz source (i2c-qcom-geni.c {7, 10, 12, 26}).
void programTiming(unsigned bus) {
    volatile uint32_t *se = gSe[bus].va;
    wr(se, GENI_IF_DISABLE, 1u);
    wr(se, TB371FC_KTZ_SE_CLK_SEL, 0u);  // perf0 = 19.2 MHz when the root runs DFS
    wr(se, GENI_CLK_CFG, (rd(se, GENI_CLK_CFG) & ~0xf0u) | (TB371FC_KTZ_SE_CLK_DIV << 4) | 1u);
    wr(se, GENI_SCL_COUNTERS,
       (TB371FC_KTZ_SE_T_HIGH << 20) | (TB371FC_KTZ_SE_T_LOW << 10) | TB371FC_KTZ_SE_T_CYCLE);
    wr(se, GENI_IF_DISABLE, 0u);
}

// Runs the started job to completion (or its own timeouts), one pump every
// kPollUs. Returns false past the ceiling, which only a wedged pump reaches.
bool pumpJob() {
    const uint32_t start = nowUs();
    while (tb371fc_ktz_busy(&gKtz)) {
        IODelay(kPollUs);
        tb371fc_ktz_pump(&gKtz, nowUs());
        if ((uint32_t)(nowUs() - start) >= (uint32_t)kJobCeilingUs) return false;
    }
    return true;
}

// One-shot bring-up: maps, votes, starts roots, muxes, prepares. Safe to call
// again; only the first call touches hardware. Returns the accepted-engine mask.
unsigned bringUp() {
    if (__atomic_exchange_n(&gBrought, 1u, __ATOMIC_ACQ_REL)) return gReadyMask;
    gReadyMask = 0;

    if (!mapWindow(gGcc, TB371FC_KTZ_GCC_BASE, TB371FC_KTZ_GCC_SIZE) ||
        !mapWindow(gSe[KtzChipA], kTb371fcKtzBus[KtzChipA].se_base, TB371FC_KTZ_SE_SIZE) ||
        !mapWindow(gSe[KtzChipB], kTb371fcKtzBus[KtzChipB].se_base, TB371FC_KTZ_SE_SIZE) ||
        !mapWindow(gTlmm, TB371FC_KTZ_TLMM_BASE, TB371FC_KTZ_TLMM_SIZE)) {
        gStage = -1;
        IOLog("[TB371FC ktz] map failed gcc=%d se5=%d se11=%d tlmm=%d\n",
              gGcc.va != nullptr, gSe[KtzChipA].va != nullptr, gSe[KtzChipB].va != nullptr,
              gTlmm.va != nullptr);
        return 0;
    }
    gStage = 1;

    if (!clocksOn()) {
        gStage = -2;
        IOLog("[TB371FC ktz] qup3 wrap clocks did not come up\n");
        return 0;
    }
    gStage = 2;

    bool rcgOk = true;
    rcgOk &= startRcg(KtzChipA);
    rcgOk &= startRcg(KtzChipB);
    gStage = rcgOk ? 3 : -3;
    if (!rcgOk) return 0;

    if (!configurePins()) {
        gStage = -4;
        return 0;
    }
    gStage = 4;

    for (unsigned bus = 0; bus < KtzChipCount; ++bus) {
        programTiming(bus);
        snprintf(gBusTrace[bus], sizeof(gBusTrace[bus]),
                 "se=0x%llx proto=0x%08x clk=0x%08x scl=0x%08x",
                 kTb371fcKtzBus[bus].se_base, rd(gSe[bus].va, GENI_FW_REVISION) >> 8,
                 rd(gSe[bus].va, GENI_CLK_CFG), rd(gSe[bus].va, GENI_SCL_COUNTERS));
    }

    const GeniIo io[KtzChipCount] = {
        {ioRead, ioWrite, const_cast<uint32_t *>(gSe[KtzChipA].va)},
        {ioRead, ioWrite, const_cast<uint32_t *>(gSe[KtzChipB].va)},
    };
    const uint8_t address[KtzChipCount] = {TB371FC_KTZ_ADDR_A, TB371FC_KTZ_ADDR_B};
    gReadyMask = tb371fc_ktz_init(&gKtz, io, address, TB371FC_KTZ_XFER_TIMEOUT_US);
    gStage = gReadyMask ? 5 : -5;
    IOLog("[TB371FC ktz] ready=0x%x se5 %s; se11 %s\n", gReadyMask, gBusTrace[KtzChipA],
          gBusTrace[KtzChipB]);
    return gReadyMask;
}

// Starts a job if the state machine is idle; returns 0, or -1 while one runs.
int startJob(unsigned job, unsigned level) {
    ++gJobs;
    const int rc = (job == KtzJobReadRegs) ? tb371fc_ktz_read_regs(&gKtz)
                                           : tb371fc_ktz_set_level(&gKtz, level);
    if (rc) {
        --gJobs;
        return rc;
    }
    if (job == KtzJobSetLevel) gLogLevel = gKtz.level;
    return 0;
}

void finishJob(const char *what) {
    gLastError = gKtz.last_error;
    if (gKtz.job != KtzJobNone) {
        // The pump ceiling hit without convergence: drop the job so callers stay usable.
        gKtz.job = KtzJobNone;
        ++gJobErrors;
        IOLog("[TB371FC ktz] %s: pump ceiling hit, job abandoned\n", what);
        return;
    }
    if (gKtz.job_failed) {
        ++gJobErrors;
        IOLog("[TB371FC ktz] %s: failed err=%d xfer=%u joberr=%u\n", what, gLastError,
              gKtz.transfers, gJobErrors);
        return;
    }
    if (gKtz.chip[KtzChipA].write_ok && gKtz.chip[KtzChipB].write_ok) ++gLevels;
    IOLog("[TB371FC ktz] %s: ok lvl=%u xfer=%u\n", what, gLogLevel, gKtz.transfers);
    gStage = 6;
}

}  // namespace

extern "C" int tb371fc_ktz8866_set(unsigned level) {
    if (!bringUp()) return -1;
    if (startJob(KtzJobSetLevel, level)) return -2;
    const bool settled = pumpJob();
    finishJob("set-level");
    return (!settled || gKtz.job_failed) ? -3 : 0;
}

extern "C" int tb371fc_ktz8866_regs(char *out, size_t cap) {
    if (!out || cap == 0u) return -1;
    if (!bringUp()) {
        snprintf(out, cap, "[usb] BLREGS: bring-up failed stg=%d\r\n", gStage);
        return -1;
    }
    if (startJob(KtzJobReadRegs, 0u)) {
        snprintf(out, cap, "[usb] BLREGS: a job is already running\r\n");
        return -2;
    }
    const bool settled = pumpJob();
    finishJob("read-regs");
    size_t pos = 0;
    static const char *const kName[KtzChipCount] = {"ktz_a(se5)", "ktz_b(se11)"};
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        const KtzChip &ch = gKtz.chip[c];
        int n = snprintf(out + pos, cap - pos, "[usb] BLREGS: %s addr=0x11 valid=0x%05x%s", kName[c],
                         ch.valid, ch.ready ? "" : " NO_ENGINE");
        if (n > 0 && static_cast<size_t>(n) < cap - pos) pos += static_cast<size_t>(n);
        for (unsigned r = 0; r < KTZ_REG_COUNT; ++r) {
            if (pos + 4u >= cap) break;
            n = snprintf(out + pos, cap - pos, (ch.valid & (1u << r)) ? " %02x=%02x" : " %02x=--",
                         KTZ_REG_FIRST + r, ch.regs[r]);
            if (n > 0 && static_cast<size_t>(n) < cap - pos) pos += static_cast<size_t>(n);
        }
        n = snprintf(out + pos, cap - pos, "\r\n");
        if (n > 0 && static_cast<size_t>(n) < cap - pos) pos += static_cast<size_t>(n);
    }
    return (!settled || gKtz.job_failed) ? -3 : 0;
}

extern "C" void tb371fc_ktz8866_snapshot(char *out, size_t cap) {
    if (!out || cap == 0u) return;
    snprintf(out, cap,
             "[usb] BLKTZ: stg=%d ready=0x%x lvl=%u jobs=%u ok=%u joberr=%u err=%d "
             "xfer=%u a:ro=%u wo=%u b:ro=%u wo=%u\r\n",
             gStage, gReadyMask, gLogLevel, gJobs, gLevels, gJobErrors, gLastError,
             gKtz.transfers, gKtz.chip[KtzChipA].read_ok, gKtz.chip[KtzChipA].write_ok,
             gKtz.chip[KtzChipB].read_ok, gKtz.chip[KtzChipB].write_ok);
}

// Boot-time entry: dormant unless tb371-bl-level or tb371-bl appears. Called
// from J716fLegacyDisplayProbe.cpp next to j716f_backlight_probe().
extern "C" void tb371fc_ktz8866_probe(void) {
    unsigned level = 0u;
    const bool haveLevel = PE_parse_boot_argn("tb371-bl-level", &level, sizeof(level));
    unsigned probe = 0u;
    const bool haveProbe = PE_parse_boot_argn("tb371-bl", &probe, sizeof(probe)) && probe != 0u;
    if (!haveLevel && !haveProbe) return;  // default: not one register or clock touched

    IOLog("[TB371FC ktz] start tb371-bl-level=%u(%d) tb371-bl=%u(%d)\n", level, haveLevel ? 1 : 0,
          probe, haveProbe ? 1 : 0);
    if (!bringUp()) return;

    if (haveLevel) {
        if (startJob(KtzJobSetLevel, level) == 0) {
            pumpJob();
            finishJob("set-level");
        } else {
            IOLog("[TB371FC ktz] set-level: job busy at start\n");
        }
    }
    if (haveProbe) {
        if (startJob(KtzJobReadRegs, 0u) == 0) {
            pumpJob();
            finishJob("read-regs");
            IOLog("[TB371FC ktz] regs a valid=0x%05x b valid=0x%05x\n", gKtz.chip[KtzChipA].valid,
                  gKtz.chip[KtzChipB].valid);
        } else {
            IOLog("[TB371FC ktz] read-regs: job busy at start\n");
        }
    }
}
