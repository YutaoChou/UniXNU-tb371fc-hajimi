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
// Stage one wrote ONLY the brightness pair 0x04/0x05 and, when the read shows
// it clear, bit 6 of BL_EN (0x08); a BL_EN read-back with all six current-sink
// enables clear (bits 5:0 == 0, e.g. the chip unpowered) is refused with
// KTZ_ERR_BL_SINKS_OFF instead of lighting bit 6 into it. That proved not to
// move the LED current. WHY is a hypothesis to test, not a fact: the boot
// loader leaves BL_CFG1 (0x02) at 0xCA - exactly bit 4 away from the 0xDA the
// TB371FC stock kernel writes for this machine's panel (the generic huanqin
// driver's 0xFA adds bit 5 on top) - and bits 5:4 of BL_CFG1 read like a
// dimming-source select; but mainline never writes 0x02 and both TB371FC
// mainline ports dim with brightness-pair-only writes, so the causal story is
// unproven. Stage two therefore writes the TB371FC-aligned values in isolated
// stages (Tb371fcKtz8866.h carries the full provenance):
//   bl.init          stage 1: ONLY 0x02=0xDA goes out (one register, exactly
//                    one attributable bit vs boot); then bl.level shows
//                    whether the screen follows the brightness registers
//                    (boot left 259/2047, about 13%)
//   bl.init full     stage 2: adds BL_OPTION2 0x11=0x37
// Each run snapshots 0x01..0x15 first - the boot image is captured once per
// boot, later runs reuse it instead of re-snapshotting chips this driver may
// already have changed - then writes, re-reads and compares, and the verdict
// is JOINT: a mismatch on either chip (or a chip failing on the bus) sends
// BOTH chips into rewriting their boot values over the sequence, so the two
// half-screens never sit in different dimming modes; init_restored is set
// only after the rewrite re-verifies, and a bus death mid-sequence leaves a
// partial, un-restored state that the log and the bl snapshot name as such.
//   bl.init restore  rewrites the boot values with no snapshot and no compare
//                    - the undo for a sequence that reads back fine but
//                    misbehaves; the other undo is a reboot (verified to
//                    return every register to its boot value).
// The boot table and the old->new diff land in the kernel log, and bl.regs
// prints both tables. The bias registers the chip B probe also writes
// (0x09/0x0C/0x0D/0x0E) are deliberately kept out: the read-back shows a
// working, per-chip different bias configuration. The shared enable GPIOs
// hwen=54/enp=77/enn=78 stay exactly as the boot loader drove them. The
// driver is dormant unless a boot-arg or a debug-port command asks for it:
//   tb371-bl-level=N   N 0..1023: bring the buses up, run the init sequence once, set that brightness
//   tb371-bl=1         bring the buses up and read registers 0x01..0x15 only (still no writes)
// Without either boot-arg nothing is mapped, no clock is voted and no I2C byte
// moves; the debug port's bl.regs / bl.level / bl.init [full|restore] commands
// (J716fUsbDebugCdc.cpp) reach the same bring-up, and bl.init runs the staged
// sequence on demand on an already-brought-up bus. A set-level is refused
// (KTZ_ERR_INIT_GATE) until an init has verified on every ready chip.
//
// MUTUALLY EXCLUSIVE with tb371-backlight=1 stage one (Tb371fcBacklight.cpp):
// that service drives the same shared gpio54/HWEN (plus enp=77/enn=78) and
// pulls them LOW at CoreBrightness level 0, which removes the KTZ8866s' power
// while these buses keep talking - exactly the state the BL_EN read-back guard
// detects. Enable at most one of {tb371-bl-level, tb371-bl} and
// {tb371-backlight} at a time.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include "GeniI2c.h"
#include "Tb371fcKtz8866.h"
#include "Tb371fcKtz8866Board.h"

// Spinlock-serialized read-modify-write of the shared GCC vote register 0x52008
// (defined in J716fLegacyDisplayProbe.cpp; the battery driver takes the same
// weak reference). Weak so this probe also links without it: j716f-usb=1 runs
// Bluetooth's setSerialClockGate bit 16 against this register concurrently, so
// when the helper exists the vote must go through it, and only a missing
// definition falls back to the bare read-modify-write.
extern "C" uint32_t tb371_gcc_vote1_update(volatile uint32_t *gcc, uint32_t setBits, uint32_t clrBits)
    __attribute__((weak_import));

namespace {

constexpr uint32_t kPollUs = 250u;
// A set-level job is at most 4 transfers per chip; a register read is 21; an init
// job is at most 48 (21 snapshot + 2 writes + 21 compare + 2 rollback + 2 verify
// re-reads) and a restore 4. Each transfer self-expires at
// TB371FC_KTZ_XFER_TIMEOUT_US (20 ms, with a cancel grace of its own), so a full
// job of nothing but timeouts stays under this ceiling; the guard only stops a
// wedged pump.
constexpr uint64_t kJobCeilingUs = 4000000u;

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

Window gGcc, gSe[KtzChipCount], gTlmm;
Tb371fcKtz8866 gKtz;
unsigned gBrought;          // one-shot bring-up ran (0/1)
unsigned gInited;           // one-shot init job of this boot started for real (0/1; set only after the job started)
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
// waits for each wrapper branch's halt bit to clear. The vote goes through the
// serialized tb371_gcc_vote1_update when that object is linked in (Bluetooth
// SE6 flips bit 16 of this same register under j716f-usb=1); the bare OR is the
// fallback for builds without it. Existing bits (PCIe0, battery SE3, Bluetooth
// SE6 and every other driver's) are never cleared. Each SE's own branch (index
// 4 of the table) is NOT waited on here: its CLK_OFF follows its RCG root too,
// which startRcg only starts next - waiting now would fail forever on a boot
// loader that left the root off and kill the one-shot bring-up unretryably.
bool clocksOn() {
    if (!gGcc.va) return false;
    if (&tb371_gcc_vote1_update) {
        (void)tb371_gcc_vote1_update(gGcc.va, TB371FC_KTZ_GCC_VOTE_ALL, 0u);
    } else {
        wr(gGcc.va, TB371FC_KTZ_GCC_VOTE, rd(gGcc.va, TB371FC_KTZ_GCC_VOTE) | TB371FC_KTZ_GCC_VOTE_ALL);
    }
    for (unsigned bus = 0; bus < KtzChipCount; ++bus) {
        for (unsigned i = 0; i < 4u; ++i) {  // the wrapper branches; index 4 (the SE's own) is checked in startRcg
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
    const uint32_t perf0 = rd(gGcc.va, b.rcg_cmd + TB371FC_KTZ_RCG_PERF0_OFF);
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
        // Only after UPDATE settled can the SE's own branch (voted in clocksOn)
        // drop CLK_OFF; on the DFS path the check above already did this.
        if (ok) {
            unsigned us = 0;
            while ((rd(gGcc.va, b.cbcr) & TB371FC_KTZ_CBCR_CLK_OFF) && us < 200u) {
                IODelay(1);
                ++us;
            }
            ok = us < 200u;
        }
    }
    IOLog("[TB371FC ktz] se%u rcg dfs=0x%x perf0=0x%x cfg=0x%08x cmd=0x%08x ok=%d cbcr=0x%08x\n",
          bus == KtzChipA ? 5u : 11u, dfs, perf0, rd(gGcc.va, b.rcg_cmd + TB371FC_KTZ_RCG_CFG_OFF),
          rd(gGcc.va, b.rcg_cmd), ok ? 1 : 0, rd(gGcc.va, b.cbcr));
    return ok;
}

// Clears a command the boot loader left running on the engine before the take-
// over reprograms it (J716fBattery se3StopActive): CANCEL, then ABORT when the
// status does not clear, then the M_IRQ status wiped for geni_i2c_prepare.
void stopActive(unsigned bus) {
    volatile uint32_t *se = gSe[bus].va;
    if (rd(se, TB371FC_KTZ_SE_GENI_STATUS) & TB371FC_KTZ_SE_CMD_ACTIVE) {
        IOLog("[TB371FC ktz] se%u residue status=0x%08x, cancelling\n", bus == KtzChipA ? 5u : 11u,
              rd(se, TB371FC_KTZ_SE_GENI_STATUS));
        wr(se, GENI_M_CMD_CTRL, GENI_CMD_CTRL_CANCEL);
        unsigned i = 0;
        for (; i < 500u && (rd(se, TB371FC_KTZ_SE_GENI_STATUS) & TB371FC_KTZ_SE_CMD_ACTIVE); ++i) IODelay(4);
        if (i >= 500u) {
            IOLog("[TB371FC ktz] se%u cancel did not clear, aborting\n", bus == KtzChipA ? 5u : 11u);
            wr(se, GENI_M_CMD_CTRL, GENI_CMD_CTRL_ABORT);
            unsigned j = 0;
            for (; j < 500u && (rd(se, TB371FC_KTZ_SE_GENI_STATUS) & TB371FC_KTZ_SE_CMD_ACTIVE); ++j) IODelay(4);
            if (j >= 500u) {
                IOLog("[TB371FC ktz] se%u abort did not clear status=0x%08x\n", bus == KtzChipA ? 5u : 11u,
                      rd(se, TB371FC_KTZ_SE_GENI_STATUS));
            }
        }
    }
    wr(se, GENI_TX_WATERMARK, 0u);
    wr(se, GENI_M_IRQ_CLEAR, 0xffffffffu);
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

    // The engines' roots run now: flush any command the boot loader left active
    // before the timing programming and geni_i2c_prepare take the engines over.
    for (unsigned bus = 0; bus < KtzChipCount; ++bus) stopActive(bus);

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

// Starts a job if the state machine is idle; returns 0, or the core's refusal (a job running = -1, the set-level
// gate = KTZ_ERR_INIT_GATE, a restore without a boot image = KTZ_ERR_NO_BOOT).
int startJob(unsigned job, unsigned level, unsigned full) {
    ++gJobs;
    int rc;
    if (job == KtzJobReadRegs) rc = tb371fc_ktz_read_regs(&gKtz);
    else if (job == KtzJobInit) rc = tb371fc_ktz_init_seq(&gKtz, full);
    else if (job == KtzJobRestore) rc = tb371fc_ktz_init_restore(&gKtz);
    else rc = tb371fc_ktz_set_level(&gKtz, level);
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

// Appends " %02x=%02x" for every register the validity mask covers. Returns the position to write at.
size_t appendRegTable(char *out, size_t cap, size_t pos, const uint8_t *regs, uint32_t valid) {
    for (unsigned r = 0; r < KTZ_REG_COUNT; ++r) {
        if (pos + 8u >= cap) break;
        int n = snprintf(out + pos, cap - pos, (valid & (1u << r)) ? " %02x=%02x" : " %02x=--", KTZ_REG_FIRST + r, regs[r]);
        if (n > 0 && static_cast<size_t>(n) < cap - pos) pos += static_cast<size_t>(n);
    }
    return pos;
}

// The per-chip story of one init run, into the kernel log: the boot table it read first (the restore reference), what the
// sequence changed (old->new), every register whose compare mismatched with its expected/read pair, and whether the compare
// verified, the boot values were rewritten (and re-verified), or the job ended early with part of the sequence landed.
void logInitChip(unsigned c, unsigned count) {
    static const char *const kTag[KtzChipCount] = {"a", "b"};
    const KtzChip &ch = gKtz.chip[c];
    char line[256];
    size_t pos = 0;
    int n = snprintf(line, sizeof(line), "[TB371FC ktz] init %s boot:", kTag[c]);
    if (n > 0 && static_cast<size_t>(n) < sizeof(line)) pos = static_cast<size_t>(n);
    pos = appendRegTable(line, sizeof(line), pos, ch.boot, ch.boot_valid);
    IOLog("%s\n", line);

    const char *state = ch.init_restored ? "restored"
                        : ch.init_restoring ? "writeback incomplete"
                        : ch.seq_done ? "ended early, partial sequence, NOT restored"
                        : "ended early";
    pos = 0;
    n = snprintf(line, sizeof(line), "[TB371FC ktz] init %s %s:", kTag[c], ch.init_ok ? "changed" : state);
    if (n > 0 && static_cast<size_t>(n) < sizeof(line)) pos = static_cast<size_t>(n);
    for (unsigned r = 0; r < KTZ_REG_COUNT; ++r) {
        const uint32_t bit = 1u << r;
        if (!(ch.valid & bit) || !(ch.boot_valid & bit) || ch.regs[r] == ch.boot[r]) continue;
        n = snprintf(line + pos, sizeof(line) - pos, " %02x %02x->%02x", KTZ_REG_FIRST + r, ch.boot[r], ch.regs[r]);
        if (n > 0 && static_cast<size_t>(n) < sizeof(line) - pos) pos += static_cast<size_t>(n);
    }
    IOLog("%s\n", line);

    pos = 0;
    n = snprintf(line, sizeof(line), "[TB371FC ktz] init %s compare:", kTag[c]);
    if (n > 0 && static_cast<size_t>(n) < sizeof(line)) pos = static_cast<size_t>(n);
    for (unsigned i = 0; i < count; ++i) {
        const unsigned r = ktz_init_seq[i][0] - KTZ_REG_FIRST;
        if (!(ch.mismatch_mask & (1u << r))) continue;
        n = snprintf(line + pos, sizeof(line) - pos, " %02x exp=%02x read=%02x", KTZ_REG_FIRST + r, ktz_init_seq[i][1],
                     (ch.valid & (1u << r)) ? ch.regs[r] : (uint8_t)0);
        if (n > 0 && static_cast<size_t>(n) < sizeof(line) - pos) pos += static_cast<size_t>(n);
    }
    IOLog("%s\n", line);

    IOLog("[TB371FC ktz] init %s: %s err=%d\n", kTag[c],
          ch.init_ok ? "verified"
                     : (ch.init_restored ? "boot values rewritten"
                                         : (ch.init_restoring ? "writeback incomplete" : "failed")),
          ch.error);
}

// Runs the init sequence to completion (bring-up must have happened first): stage 1 by default, both table entries with
// full. The automatic run before the first brightness write happens once per boot and only counts once the job actually
// STARTED (gInited; a run whose start kept failing gives the claim back, so a later set-level can try the init again);
// the debug port's bl.init / bl.init full always run. Returns 0 when both chips verified, -3 when the run was skipped
// (the job slot stayed busy), -4 when it ran but did not verify on both chips (or did not settle).
int runInitOnce(bool force, unsigned full) {
    if (!gReadyMask) return -3;
    if (!force && __atomic_exchange_n(&gInited, 1u, __ATOMIC_ACQ_REL)) return 0;
    int rc = -1;
    for (unsigned i = 0; i < 40u; ++i) {
        rc = startJob(KtzJobInit, 0u, full);
        if (rc == 0) break;
        IODelay(500);
    }
    if (rc) {
        if (!force) __atomic_store_n(&gInited, 0u, __ATOMIC_RELEASE); // claim given back: a later run may try again
        IOLog("[TB371FC ktz] init: a job stayed busy, skipped\n");
        return -3;
    }
    if (force) __atomic_store_n(&gInited, 1u, __ATOMIC_RELEASE); // claimed only now: the job really started
    const bool settled = pumpJob();
    gLastError = gKtz.last_error;
    if (!settled) {
        finishJob("init"); // the pump ceiling hit: finishJob logs it and drops the job so callers stay usable
        return -4;
    }
    for (unsigned c = 0; c < KtzChipCount; ++c) logInitChip(c, gKtz.full ? KTZ_INIT_COUNT : KTZ_INIT_STAGE1);
    if (gKtz.job_failed) ++gJobErrors;
    const bool ok = gKtz.chip[KtzChipA].init_ok && gKtz.chip[KtzChipB].init_ok;
    IOLog("[TB371FC ktz] init%s: %s xfer=%u joberr=%u\n", full ? " full" : "", ok ? "ok" : "not verified",
          gKtz.transfers, gJobErrors);
    if (ok) gStage = 6;
    else if (!force) __atomic_store_n(&gInited, 0u, __ATOMIC_RELEASE); // failed init: a later set-level may retry
    return ok ? 0 : -4;
}

}  // namespace

// 0 applied; -1 bring-up failed; -2 a job is already running; -3 the init before it was skipped (a job stayed busy);
// -4 init not in place (skipped-run failure or the core's KTZ_ERR_INIT_GATE: a ready chip has no verified init);
// -5 the level job failed or did not settle.
extern "C" int tb371fc_ktz8866_set(unsigned level) {
    if (!bringUp()) return -1;
    // The first brightness write of the boot runs the full stock-aligned init (BL_CFG1 0x02=0xDA and BL_OPTION2
    // 0x11=0x37); the debug port's bl.init / bl.init full keep their staged behaviour.
    const int rc = runInitOnce(false, 1u);
    if (rc) return (rc == -3) ? -3 : -4;
    const int src = startJob(KtzJobSetLevel, level, 0u);
    if (src == KTZ_ERR_INIT_GATE) return -4;
    if (src) return -2;
    const bool settled = pumpJob();
    finishJob("set-level");
    return (!settled || gKtz.job_failed) ? -5 : 0;
}

// The debug port's bl.init [full]: bring-up plus the init sequence, always a fresh run (stage 1 without the argument -
// only 0x02=0xDA; both table entries with "full"). Returns 0 when both chips verified; -1 bring-up failed; -2 skipped
// (a job stayed busy); -3 mismatch (both chips got their boot values rewritten); -4 bus error or unsettled; -5 no engine.
extern "C" int tb371fc_ktz8866_init_seq(unsigned full) {
    if (!bringUp()) return -1;
    const int rc = runInitOnce(true, full ? 1u : 0u);
    if (rc == -3) return -2;
    if (gKtz.chip[KtzChipA].init_ok && gKtz.chip[KtzChipB].init_ok) return 0;
    if (!gKtz.chip[KtzChipA].ready && !gKtz.chip[KtzChipB].ready) return -5;
    return (gLastError == KTZ_ERR_INIT_MISMATCH) ? -3 : -4;
}

// The debug port's bl.init restore: write the boot values back over the sequence with no snapshot and no compare - the
// undo for a sequence that reads back consistent but misbehaves on the screen. The other undo is a reboot (verified to
// return every register to its boot value). Returns 0 restored; -1 bring-up failed; -2 a job is already running;
// -3 no boot snapshot (run bl.init first); -4 the restore failed or did not settle.
extern "C" int tb371fc_ktz8866_init_restore(void) {
    if (!bringUp()) return -1;
    bool any = false;
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        const KtzChip &ch = gKtz.chip[c];
        for (unsigned i = 0; i < KTZ_INIT_COUNT; ++i) {
            any = any || ((ch.boot_valid >> (ktz_init_seq[i][0] - KTZ_REG_FIRST)) & 1u) != 0u;
        }
    }
    if (!any) return -3;
    if (startJob(KtzJobRestore, 0u, 0u)) return -2;
    const bool settled = pumpJob();
    finishJob("restore");
    return (!settled || gKtz.job_failed) ? -4 : 0;
}

extern "C" int tb371fc_ktz8866_regs(char *out, size_t cap) {
    if (!out || cap == 0u) return -1;
    if (!bringUp()) {
        snprintf(out, cap, "[usb] BLREGS: bring-up failed stg=%d\r\n", gStage);
        return -1;
    }
    if (startJob(KtzJobReadRegs, 0u, 0u)) {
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
        pos = appendRegTable(out, cap, pos, ch.regs, ch.valid);
        n = snprintf(out + pos, cap - pos, "\r\n");
        if (n > 0 && static_cast<size_t>(n) < cap - pos) pos += static_cast<size_t>(n);
        if (ch.boot_valid) {
            /* The state the boot loader left, as the init job read it right before the sequence went out. */
            n = snprintf(out + pos, cap - pos, "[usb] BLREGS: %s boot=valid=0x%05x init=%s", kName[c], ch.boot_valid,
                         ch.init_ok ? "ok" : (ch.init_restored ? "restored" : "-"));
            if (n > 0 && static_cast<size_t>(n) < cap - pos) pos += static_cast<size_t>(n);
            pos = appendRegTable(out, cap, pos, ch.boot, ch.boot_valid);
            n = snprintf(out + pos, cap - pos, "\r\n");
            if (n > 0 && static_cast<size_t>(n) < cap - pos) pos += static_cast<size_t>(n);
        }
    }
    return (!settled || gKtz.job_failed) ? -3 : 0;
}

extern "C" void tb371fc_ktz8866_snapshot(char *out, size_t cap) {
    if (!out || cap == 0u) return;
    snprintf(out, cap,
             "[usb] BLKTZ: stg=%d ready=0x%x lvl=%u jobs=%u ok=%u joberr=%u err=%d "
             "xfer=%u a:ro=%u wo=%u b:ro=%u wo=%u inited=%u initok=0x%x initres=0x%x initing=0x%x\r\n",
             gStage, gReadyMask, gLogLevel, gJobs, gLevels, gJobErrors, gLastError,
             gKtz.transfers, gKtz.chip[KtzChipA].read_ok, gKtz.chip[KtzChipA].write_ok,
             gKtz.chip[KtzChipB].read_ok, gKtz.chip[KtzChipB].write_ok, gInited,
             (gKtz.chip[KtzChipA].init_ok ? 1u : 0u) | (gKtz.chip[KtzChipB].init_ok ? 2u : 0u),
             (gKtz.chip[KtzChipA].init_restored ? 1u : 0u) | (gKtz.chip[KtzChipB].init_restored ? 2u : 0u),
             (gKtz.chip[KtzChipA].init_restoring ? 1u : 0u) | (gKtz.chip[KtzChipB].init_restoring ? 2u : 0u));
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
        const int rc = runInitOnce(false, 0u);  // the stock-aligned sequence, once, before this boot's first brightness write
        if (rc) IOLog("[TB371FC ktz] init not in place rc=%d: set-level will be refused\n", rc);
        if (startJob(KtzJobSetLevel, level, 0u) == 0) {
            pumpJob();
            finishJob("set-level");
        } else {
            IOLog("[TB371FC ktz] set-level: refused (no verified init) or job busy\n");
        }
    }
    if (haveProbe) {
        if (startJob(KtzJobReadRegs, 0u, 0u) == 0) {
            pumpJob();
            finishJob("read-regs");
            IOLog("[TB371FC ktz] regs a valid=0x%05x b valid=0x%05x\n", gKtz.chip[KtzChipA].valid,
                  gKtz.chip[KtzChipB].valid);
        } else {
            IOLog("[TB371FC ktz] read-regs: job busy at start\n");
        }
    }
}
