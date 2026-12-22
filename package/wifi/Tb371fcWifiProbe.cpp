// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB371FC (SM8250-AC) PCIe0 + Qualcomm QCA6390 Wi-Fi bring-up probe (Milestone 1).
//
// Staged bring-up controlled by boot-arg `tb371fc-wifi=N` (default 0: standby until
// triggered via USB debug console `wifi.probe [1..5]`):
//   mode 1: Read-only audit of cmd-db rails, TLMM GPIOs, GCC PCIe0 GDSC/clocks.
//   mode 2: Vote RPMh power rails (QCA6390 + PCIe0 PHY + cx.lvl) and assert WLAN_EN (GPIO20).
//   mode 3: Power PCIE_0_GDSC, enable GCC clocks, configure pins, reset & initialize PARF + QMP PHY.
//   mode 4: Deassert PERST# (GPIO79), setup DWC RC + BDF-to-SID + LTSSM Link Up, enumerate EP (CFG0).
//   mode 5: Assign EP BAR0 (0x60400000), setup MEM iATU + APPS SMMU SID 0x1c00/0x1c01 bypass,
//           and read QCA6390 MHI / BHI registers (MHIVER, MHISTATUS, BHI_EXECENV, BHI_SERIALNU).
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "J716fQcomRpmh.h"
#include "J716fSmmuBypass.h"
#include "Tb371fcPcieBoard.h"
}

namespace {

struct Region {
    IOMemoryMap *keep = nullptr;
    uintptr_t va = 0;
};

bool mapRegion(uint64_t phys, uint64_t len, Region &r) {
    if (r.va) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, len);
    if (!mem) return false;
    r.keep = mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    mem->release();
    r.va = r.keep ? static_cast<uintptr_t>(r.keep->getVirtualAddress()) : 0;
    return r.va != 0;
}

inline uint32_t rd32(uintptr_t base, uint32_t off) {
    return *reinterpret_cast<volatile uint32_t *>(base + off);
}

inline void wr32(uintptr_t base, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

inline uint16_t rd16(uintptr_t base, uint32_t off) {
    return *reinterpret_cast<volatile uint16_t *>(base + off);
}

inline void wr16(uintptr_t base, uint32_t off, uint16_t val) {
    *reinterpret_cast<volatile uint16_t *>(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t smmuRd(void *ctx, unsigned off) { return rd32(reinterpret_cast<uintptr_t>(ctx), off); }
void smmuWr(void *ctx, unsigned off, uint32_t val) { wr32(reinterpret_cast<uintptr_t>(ctx), off, val); }

struct RailSpec {
    const char *name;
    uint32_t mv;
};

constexpr RailSpec kWifiRails[7] = {
    { "smpa6", 950u  }, /* vdd-wlan-aon / vdd-wlan-dig */
    { "smpa4", 1800u }, /* vdd-wlan-io */
    { "smpa5", 1900u }, /* vdd-wlan-rfa1 */
    { "smpc8", 1350u }, /* vdd-wlan-rfa2 */
    { "ldoc5", 1800u }, /* wlan-ant-switch */
    { "ldoa5", 880u  }, /* pcie0 vdda-phy */
    { "ldoa9", 1200u }, /* pcie0 vdda-pll */
};

struct WifiState {
    Region cmdDb, rscDrv;
    Region gccGpll, gccVote, gccPcie0, gccPcie0Rst, gccPhy, gccRef, gccSfTbu, gccAnocTbu;
    Region gpioWlan, gpioBt, gpioPerst, gpioClkreq, gpioWake, gpioSwCtrl;
    Region parf, phy, dbi, atu, cfg, bar0, smmu;

    volatile uint32_t busy = 0;
    uint32_t targetMode = 0;
    uint32_t stageDone = 0;
    uint32_t failedStep = 0;
    int lastErr = 0;

    /* Stage 1: cmd-db & initial hardware audit */
    uint32_t rscDrvId = 0;
    uint32_t railAddr[7] = {};
    int railRc[7] = {};
    uint32_t cxAddr = 0;
    int cxRc = 0;
    uint32_t extraAddr[2] = {}; /* smpf2, rfclka1 */
    uint32_t gpioSnap[6] = {};  /* WLAN_EN, BT_EN, PERST, CLKREQ, WAKE, SW_CTRL */
    uint32_t gdscBefore = 0, gdscAfter = 0;

    /* Stage 3: clocks & PHY */
    uint32_t clkCbcr[8] = {};   /* slv_q2a, slv_axi, mstr_axi, cfg_ahb, aux, phy_aux, refgen, clkref */
    uint32_t tbuCbcr[2] = {};   /* aggre_noc, ddrss_sf */
    uint32_t phyStatus = 0xffffffffu;
    uint32_t phyWaitUs = 0;

    /* Stage 4: DWC RC + Link Up + EP CFG0 */
    uint32_t dwcVer = 0;
    uint32_t rcVidDid = 0;
    uint32_t pcieCapOff = 0;
    uint16_t lnkSta = 0;
    uint32_t dbg0 = 0, dbg1 = 0;
    uint32_t linkWaitMs = 0;
    uint32_t epVidDid = 0xffffffffu;
    uint32_t epClassRev = 0;
    uint32_t epSubsys = 0;
    uint32_t epBar0Raw = 0;
    uint64_t epBar0Size = 0;
    uint8_t epBar0Is64 = 0;

    /* Stage 5: BAR0 + SMMU + MHI/BHI */
    int smmuRcSlot = -1, smmuEpSlot = -1, smmuBank = -1;
    char smmuErr[48] = "";
    uint32_t mhiRegLen = 0, mhiVer = 0, mhiCfg = 0, mhiStatus = 0;
    uint32_t bhiOff = 0, bhieOff = 0, tcsrHwVer = 0;
    uint32_t bhiVerMin = 0, bhiVerMaj = 0, bhiExecEnv = 0xffffffffu, bhiStatus = 0, bhiSerial = 0;
};

WifiState gWifi;

int rscActiveWrite(uintptr_t tcsVa, const QcomRscLayout &layout,
                   const uint32_t *addrs, const uint32_t *vals, unsigned count) {
    for (unsigned i = 0; i < 2000u; ++i) {
        if (rd32(tcsVa, layout.status) != 0u) break;
        IODelay(5);
    }
    QcomRpmhWrite fin[8] = {};
    unsigned fn = qcom_rpmh_finish(&layout, 0u, fin, 8u);
    for (unsigned i = 0; i < fn; ++i) wr32(tcsVa, fin[i].offset, fin[i].value);

    QcomRpmhWrite writes[20] = {};
    unsigned wn = qcom_rpmh_active_request(&layout, 0u, addrs, vals, count, writes, 20u);
    if (!wn) return -10;
    for (unsigned i = 0; i < wn; ++i) wr32(tcsVa, writes[i].offset, writes[i].value);

    bool done = false;
    for (unsigned i = 0; i < 5000u; ++i) {
        if (rd32(tcsVa, layout.irq_status) & 1u) { done = true; break; }
        IODelay(5);
    }
    fn = qcom_rpmh_finish(&layout, 0u, fin, 8u);
    for (unsigned i = 0; i < fn; ++i) wr32(tcsVa, fin[i].offset, fin[i].value);
    IOSleep(2);
    return done ? 0 : -110;
}

int voteVrmRail(const uint8_t *db, uintptr_t tcsVa, const QcomRscLayout &layout,
                const char *name, uint32_t mv, uint32_t *outAddr) {
    QcomRpmhResource res = {};
    int r = qcom_cmd_db_find(db, TB_WIFI_CMD_DB_SIZE, name, &res);
    if (r != QcomRpmhOk) return r;
    if (outAddr) *outAddr = res.address;
    const uint32_t addrs[3] = {
        res.address + TB_VRM_REG_MODE,
        res.address + TB_VRM_REG_VOLTAGE,
        res.address + TB_VRM_REG_ENABLE,
    };
    const uint32_t vals[3] = { TB_PMIC5_MODE_HPM, mv, 1u };
    return rscActiveWrite(tcsVa, layout, addrs, vals, 3u);
}

int voteArcMinLevel(const uint8_t *db, uintptr_t tcsVa, const QcomRscLayout &layout,
                    const char *name, uint32_t minLevel, uint32_t *outAddr) {
    QcomRpmhResource res = {};
    int r = qcom_cmd_db_find(db, TB_WIFI_CMD_DB_SIZE, name, &res);
    if (r != QcomRpmhOk) return r;
    if (outAddr) *outAddr = res.address;
    uint32_t idx = 0;
    r = qcom_rpmh_level_index(&res, minLevel, &idx);
    if (r != QcomRpmhOk) return r;
    const uint32_t addrs[1] = { res.address };
    const uint32_t vals[1]  = { idx };
    return rscActiveWrite(tcsVa, layout, addrs, vals, 1u);
}

bool waitCbcrOn(uintptr_t base, uint32_t off, uint32_t *outVal) {
    uint32_t v = 0xffffffffu;
    for (unsigned i = 0; i < 3000u; ++i) {
        v = rd32(base, off);
        if (!(v & TB_GCC_CBCR_CLK_OFF) || (v & TB_GCC_CBCR_HW_CTL)) {
            if (outVal) *outVal = v;
            return true;
        }
        IODelay(10);
    }
    if (outVal) *outVal = v;
    return false;
}

bool updateRcg(uintptr_t base, uint32_t cmdOff, uint32_t cfgOff, uint32_t cfgVal) {
    wr32(base, cfgOff, cfgVal);
    wr32(base, cmdOff, rd32(base, cmdOff) | TB_GCC_RCG_CMD_UPDATE);
    for (unsigned i = 0; i < 2000u; ++i) {
        if (!(rd32(base, cmdOff) & TB_GCC_RCG_CMD_UPDATE)) return true;
        IODelay(5);
    }
    return false;
}

void writeGpioOut(uintptr_t gpioVa, uint32_t cfgVal, bool high) {
    wr32(gpioVa, TB_WIFI_TLMM_IN_OUT_OFF, high ? 2u : 0u);
    wr32(gpioVa, TB_WIFI_TLMM_CFG_OFF, cfgVal);
    wr32(gpioVa, TB_WIFI_TLMM_IN_OUT_OFF, high ? 2u : 0u);
}

void snapshotGpios(WifiState &w) {
    const uintptr_t vas[6] = {
        w.gpioWlan.va, w.gpioBt.va, w.gpioPerst.va,
        w.gpioClkreq.va, w.gpioWake.va, w.gpioSwCtrl.va
    };
    for (unsigned i = 0; i < 6u; ++i) {
        if (!vas[i]) continue;
        const uint32_t cfg = rd32(vas[i], TB_WIFI_TLMM_CFG_OFF) & 0xfffu;
        const uint32_t io  = rd32(vas[i], TB_WIFI_TLMM_IN_OUT_OFF) & 0x3u;
        w.gpioSnap[i] = (io << 16) | cfg;
    }
}

uint32_t findPciCap(uintptr_t dbiVa, uint8_t capId) {
    uint32_t ptr = rd32(dbiVa, TB_PCI_CAP_PTR) & 0xfcu;
    for (unsigned hops = 0; ptr >= 0x40u && ptr < 0x100u && hops < 48u; ++hops) {
        const uint32_t hdr = rd32(dbiVa, ptr);
        if ((hdr & 0xffu) == capId) return ptr;
        ptr = (hdr >> 8) & 0xfcu;
    }
    return 0u;
}

bool progOutboundAtu(uintptr_t atuVa, uint32_t index, uint32_t type,
                     uint64_t cpuAddr, uint64_t pciAddr, uint64_t size) {
    if (!size) return false;
    const uint64_t limit = cpuAddr + size - 1ULL;
    wr32(atuVa, tb371fc_pcie_atu_ob_off(index, TB_ATU_LOWER_BASE), static_cast<uint32_t>(cpuAddr));
    wr32(atuVa, tb371fc_pcie_atu_ob_off(index, TB_ATU_UPPER_BASE), static_cast<uint32_t>(cpuAddr >> 32));
    wr32(atuVa, tb371fc_pcie_atu_ob_off(index, TB_ATU_LIMIT), static_cast<uint32_t>(limit));
    wr32(atuVa, tb371fc_pcie_atu_ob_off(index, TB_ATU_UPPER_LIMIT), static_cast<uint32_t>(limit >> 32));
    wr32(atuVa, tb371fc_pcie_atu_ob_off(index, TB_ATU_LOWER_TARGET), static_cast<uint32_t>(pciAddr));
    wr32(atuVa, tb371fc_pcie_atu_ob_off(index, TB_ATU_UPPER_TARGET), static_cast<uint32_t>(pciAddr >> 32));
    wr32(atuVa, tb371fc_pcie_atu_ob_off(index, TB_ATU_REGION_CTRL1), type);
    wr32(atuVa, tb371fc_pcie_atu_ob_off(index, TB_ATU_REGION_CTRL2), TB_ATU_ENABLE);
    for (unsigned i = 0; i < 20u; ++i) {
        if (rd32(atuVa, tb371fc_pcie_atu_ob_off(index, TB_ATU_REGION_CTRL2)) & TB_ATU_ENABLE) {
            return true;
        }
        IOSleep(1);
    }
    return false;
}

void programBdfToSid(uintptr_t parfVa) {
    wr32(parfVa, TB_PARF_BDF_TO_SID_CFG,
         rd32(parfVa, TB_PARF_BDF_TO_SID_CFG) & ~TB_PARF_BDF_TO_SID_BYPASS);
    for (uint32_t i = 0; i < 256u; ++i) {
        wr32(parfVa, TB_PARF_BDF_TO_SID_TABLE_N + i * 4u, 0u);
    }
    const uint16_t bdfs[2] = { TB_PCIE0_BDF_RC, TB_PCIE0_BDF_EP };
    const uint16_t sids[2] = { TB_PCIE0_SMMU_SID_RC, TB_PCIE0_SMMU_SID_EP };
    for (unsigned i = 0; i < 2u; ++i) {
        uint8_t h = tb371fc_pcie_crc8_bdf(bdfs[i]);
        uint32_t cur = rd32(parfVa, TB_PARF_BDF_TO_SID_TABLE_N + (uint32_t)h * 4u);
        while (cur) {
            const uint8_t prev = h++;
            if (!(cur & 0xffu)) {
                cur |= static_cast<uint32_t>(h);
                wr32(parfVa, TB_PARF_BDF_TO_SID_TABLE_N + (uint32_t)prev * 4u, cur);
            }
            cur = rd32(parfVa, TB_PARF_BDF_TO_SID_TABLE_N + (uint32_t)h * 4u);
        }
        const uint32_t entry = tb371fc_pcie_bdf_to_sid_entry(bdfs[i], sids[i], TB_PCIE0_SMMU_SID_BASE);
        wr32(parfVa, TB_PARF_BDF_TO_SID_TABLE_N + (uint32_t)h * 4u, entry);
    }
}

bool ensureBaseMappings(WifiState &w) {
    return mapRegion(TB_WIFI_CMD_DB_BASE, TB_WIFI_CMD_DB_SIZE, w.cmdDb) &&
           mapRegion(TB_WIFI_RSC_DRV_BASE, TB_WIFI_RSC_DRV_SIZE, w.rscDrv) &&
           mapRegion(TB_WIFI_GCC_BASE + 0x00000u, 0x1000u, w.gccGpll) &&
           mapRegion(TB_WIFI_GCC_BASE + 0x52000u, 0x1000u, w.gccVote) &&
           mapRegion(TB_WIFI_GCC_BASE + 0x6b000u, 0x1000u, w.gccPcie0) &&
           mapRegion(TB_WIFI_GCC_BASE + 0x6c000u, 0x1000u, w.gccPcie0Rst) &&
           mapRegion(TB_WIFI_GCC_BASE + 0x6f000u, 0x1000u, w.gccPhy) &&
           mapRegion(TB_WIFI_GCC_BASE + 0x8c000u, 0x1000u, w.gccRef) &&
           mapRegion(TB_WIFI_GCC_BASE + 0x8d000u, 0x1000u, w.gccSfTbu) &&
           mapRegion(TB_WIFI_GCC_BASE + 0x90000u, 0x1000u, w.gccAnocTbu) &&
           mapRegion(tb371fc_pcie_tlmm_north_gpio_phys(TB_WIFI_GPIO_WLAN_EN), 0x1000u, w.gpioWlan) &&
           mapRegion(tb371fc_pcie_tlmm_north_gpio_phys(TB_WIFI_GPIO_BT_EN), 0x1000u, w.gpioBt) &&
           mapRegion(tb371fc_pcie_tlmm_north_gpio_phys(TB_WIFI_GPIO_PERST_N), 0x1000u, w.gpioPerst) &&
           mapRegion(tb371fc_pcie_tlmm_north_gpio_phys(TB_WIFI_GPIO_CLKREQ_N), 0x1000u, w.gpioClkreq) &&
           mapRegion(tb371fc_pcie_tlmm_north_gpio_phys(TB_WIFI_GPIO_WAKE_N), 0x1000u, w.gpioWake) &&
           mapRegion(tb371fc_pcie_tlmm_north_gpio_phys(TB_WIFI_GPIO_SW_CTRL), 0x1000u, w.gpioSwCtrl);
}

bool runStage1Audit(WifiState &w) {
    if (!ensureBaseMappings(w)) {
        w.failedStep = 10; w.lastErr = -12; return false;
    }
    const uint8_t *db = reinterpret_cast<const uint8_t *>(w.cmdDb.va);
    w.rscDrvId = rd32(w.rscDrv.va, 0u);
    for (unsigned i = 0; i < 7u; ++i) {
        QcomRpmhResource res = {};
        int r = qcom_cmd_db_find(db, TB_WIFI_CMD_DB_SIZE, kWifiRails[i].name, &res);
        w.railAddr[i] = (r == QcomRpmhOk) ? res.address : 0u;
    }
    {
        QcomRpmhResource res = {};
        w.cxAddr = (qcom_cmd_db_find(db, TB_WIFI_CMD_DB_SIZE, "cx.lvl", &res) == QcomRpmhOk) ? res.address : 0u;
        w.extraAddr[0] = (qcom_cmd_db_find(db, TB_WIFI_CMD_DB_SIZE, "smpf2", &res) == QcomRpmhOk) ? res.address : 0u;
        w.extraAddr[1] = (qcom_cmd_db_find(db, TB_WIFI_CMD_DB_SIZE, "rfclka1", &res) == QcomRpmhOk) ? res.address : 0u;
    }
    snapshotGpios(w);
    w.gdscBefore = rd32(w.gccPcie0.va, TB_GCC_PCIE_0_GDSCR & 0xfffu);
    w.stageDone = 1u;
    IOLog("[TB371FC wifi] stage1 audit: rsc=0x%08x gdsc=0x%08x smpa6=0x%x ldoa5=0x%x ldoa9=0x%x smpf2=0x%x\n",
          w.rscDrvId, w.gdscBefore, w.railAddr[0], w.railAddr[5], w.railAddr[6], w.extraAddr[0]);
    return true;
}

bool runStage2Power(WifiState &w) {
    const uint8_t *db = reinterpret_cast<const uint8_t *>(w.cmdDb.va);
    const QcomRscLayout layout = qcom_rsc_layout(w.rscDrvId);
    const uintptr_t tcsVa = w.rscDrv.va + TB_WIFI_RSC_TCS_OFFSET;
    wr32(tcsVa, 0u, rd32(tcsVa, 0u) | 3u);

    /* Ensure PERST# is asserted (LOW) and WLAN_EN starts clean before raising rails */
    const uint32_t perstCfg = tb371fc_pcie_tlmm_cfg_val(1u /* pull-down */, 0u /* gpio */, 0u /* 2mA */, 1u /* oe */);
    writeGpioOut(w.gpioPerst.va, perstCfg, false);

    int worst = 0;
    for (unsigned i = 0; i < 7u; ++i) {
        w.railRc[i] = voteVrmRail(db, tcsVa, layout, kWifiRails[i].name, kWifiRails[i].mv, &w.railAddr[i]);
        if (w.railRc[i] != 0 && worst == 0) worst = w.railRc[i];
    }
    w.cxRc = voteArcMinLevel(db, tcsVa, layout, "cx.lvl", 128u, &w.cxAddr);
    if (w.cxRc != 0 && worst == 0) worst = w.cxRc;
    if (worst != 0) {
        w.failedStep = 20; w.lastErr = worst;
        IOLog("[TB371FC wifi] stage2 RPMh rail vote failed rc=%d\n", worst);
        return false;
    }

    /* Assert WLAN_EN (GPIO20 HIGH, 16mA, pull-up) and wait QCA6390 PMU power-up delay (60ms) */
    const uint32_t wlanEnCfg = tb371fc_pcie_tlmm_cfg_val(3u /* pull-up */, 0u /* gpio */, 7u /* 16mA */, 1u /* oe */);
    writeGpioOut(w.gpioWlan.va, wlanEnCfg, true);
    IOSleep(65);

    snapshotGpios(w);
    w.stageDone = 2u;
    IOLog("[TB371FC wifi] stage2 power OK: rails 7/7 + cx.lvl, WLAN_EN=HIGH gpio20=0x%x\n", w.gpioSnap[0]);
    return true;
}

bool runStage3ClocksAndPhy(WifiState &w) {
    if (!mapRegion(TB_PCIE0_PARF_BASE, TB_PCIE0_PARF_SIZE, w.parf) ||
        !mapRegion(TB_PCIE0_PHY_BASE, TB_PCIE0_PHY_SIZE, w.phy)) {
        w.failedStep = 30; w.lastErr = -12; return false;
    }

    /* 1. Configure PCIe0 pins: PERST# LOW (asserted), CLKREQ# func1 (pci_e0), WAKE# input pull-up */
    writeGpioOut(w.gpioPerst.va, tb371fc_pcie_tlmm_cfg_val(1u, 0u, 0u, 1u), false);
    wr32(w.gpioClkreq.va, TB_WIFI_TLMM_CFG_OFF, tb371fc_pcie_tlmm_cfg_val(3u, 1u /* pci_e0 */, 0u, 0u));
    wr32(w.gpioWake.va,   TB_WIFI_TLMM_CFG_OFF, tb371fc_pcie_tlmm_cfg_val(3u, 0u /* gpio */, 0u, 0u));

    /* 2. Vote GPLL0 and power PCIE_0_GDSC (0x6b004) */
    wr32(w.gccVote.va, TB_GCC_GPLL0_VOTE & 0xfffu, rd32(w.gccVote.va, TB_GCC_GPLL0_VOTE & 0xfffu) | 1u);
    for (unsigned i = 0; i < 5000u && !(rd32(w.gccGpll.va, TB_GCC_GPLL0_MODE) & (1u << 31)); ++i) IODelay(10);

    uint32_t gdsc = rd32(w.gccPcie0.va, TB_GCC_PCIE_0_GDSCR & 0xfffu);
    if (!(gdsc & TB_GCC_GDSCR_PWR_ON)) {
        wr32(w.gccPcie0.va, TB_GCC_PCIE_0_GDSCR & 0xfffu, gdsc & ~TB_GCC_GDSCR_SW_COLLAPSE);
        for (unsigned i = 0; i < 2000u; ++i) {
            gdsc = rd32(w.gccPcie0.va, TB_GCC_PCIE_0_GDSCR & 0xfffu);
            if (gdsc & TB_GCC_GDSCR_PWR_ON) break;
            IODelay(10);
        }
    }
    w.gdscAfter = gdsc;
    if (!(gdsc & TB_GCC_GDSCR_PWR_ON)) {
        w.failedStep = 31; w.lastErr = -110;
        IOLog("[TB371FC wifi] stage3 PCIE_0_GDSC failed: 0x%08x\n", gdsc);
        return false;
    }

    /* 3. Program AUX RCG (19.2 MHz BI_TCXO: src=0, hid=1 -> cfg=0x0) and REFGEN RCG (100 MHz GPLL0/6: src=1, hid=11 -> 0x10b) */
    wr32(w.gccPcie0.va, TB_GCC_PCIE_0_AUX_M & 0xfffu, 0u);
    wr32(w.gccPcie0.va, TB_GCC_PCIE_0_AUX_N & 0xfffu, 0u);
    wr32(w.gccPcie0.va, TB_GCC_PCIE_0_AUX_D & 0xfffu, 0u);
    if (!updateRcg(w.gccPcie0.va, TB_GCC_PCIE_0_AUX_CMD_RCGR & 0xfffu, TB_GCC_PCIE_0_AUX_CFG_RCGR & 0xfffu, 0x00000000u)) {
        w.failedStep = 32; w.lastErr = -110; return false;
    }
    if (!updateRcg(w.gccPhy.va, TB_GCC_PCIE_PHY_REFGEN_CMD & 0xfffu, TB_GCC_PCIE_PHY_REFGEN_CFG & 0xfffu, 0x0000010bu)) {
        w.failedStep = 33; w.lastErr = -110; return false;
    }

    /* 4. Enable PCIe0 core & TBU & PHY clocks (before pipe_clk) */
    wr32(w.gccAnocTbu.va, TB_GCC_AGGRE_NOC_PCIE_TBU_CBCR & 0xfffu,
         rd32(w.gccAnocTbu.va, TB_GCC_AGGRE_NOC_PCIE_TBU_CBCR & 0xfffu) | TB_GCC_CBCR_ENABLE);
    wr32(w.gccSfTbu.va, TB_GCC_DDRSS_PCIE_SF_TBU_CBCR & 0xfffu,
         rd32(w.gccSfTbu.va, TB_GCC_DDRSS_PCIE_SF_TBU_CBCR & 0xfffu) | TB_GCC_CBCR_ENABLE);
    wr32(w.gccVote.va, TB_GCC_VOTE_REG & 0xfffu,
         rd32(w.gccVote.va, TB_GCC_VOTE_REG & 0xfffu) | TB_GCC_VOTE_PCIE0_PRE_PHY);
    wr32(w.gccPhy.va, TB_GCC_PCIE_PHY_AUX_CBCR & 0xfffu,
         rd32(w.gccPhy.va, TB_GCC_PCIE_PHY_AUX_CBCR & 0xfffu) | TB_GCC_CBCR_ENABLE);
    wr32(w.gccPhy.va, TB_GCC_PCIE0_PHY_REFGEN_CBCR & 0xfffu,
         rd32(w.gccPhy.va, TB_GCC_PCIE0_PHY_REFGEN_CBCR & 0xfffu) | TB_GCC_CBCR_ENABLE);
    wr32(w.gccRef.va, TB_GCC_PCIE_WIFI_CLKREF_EN & 0xfffu,
         rd32(w.gccRef.va, TB_GCC_PCIE_WIFI_CLKREF_EN & 0xfffu) | TB_GCC_CBCR_ENABLE);

    bool clksOk =
        waitCbcrOn(w.gccPcie0.va, TB_GCC_PCIE_0_SLV_Q2A_CBCR & 0xfffu, &w.clkCbcr[0]) &&
        waitCbcrOn(w.gccPcie0.va, TB_GCC_PCIE_0_SLV_AXI_CBCR & 0xfffu, &w.clkCbcr[1]) &&
        waitCbcrOn(w.gccPcie0.va, TB_GCC_PCIE_0_MSTR_AXI_CBCR & 0xfffu, &w.clkCbcr[2]) &&
        waitCbcrOn(w.gccPcie0.va, TB_GCC_PCIE_0_CFG_AHB_CBCR & 0xfffu, &w.clkCbcr[3]) &&
        waitCbcrOn(w.gccPcie0.va, TB_GCC_PCIE_0_AUX_CBCR & 0xfffu, &w.clkCbcr[4]) &&
        waitCbcrOn(w.gccPhy.va, TB_GCC_PCIE_PHY_AUX_CBCR & 0xfffu, &w.clkCbcr[5]) &&
        waitCbcrOn(w.gccPhy.va, TB_GCC_PCIE0_PHY_REFGEN_CBCR & 0xfffu, &w.clkCbcr[6]) &&
        waitCbcrOn(w.gccRef.va, TB_GCC_PCIE_WIFI_CLKREF_EN & 0xfffu, &w.clkCbcr[7]);
    (void)waitCbcrOn(w.gccAnocTbu.va, TB_GCC_AGGRE_NOC_PCIE_TBU_CBCR & 0xfffu, &w.tbuCbcr[0]);
    (void)waitCbcrOn(w.gccSfTbu.va, TB_GCC_DDRSS_PCIE_SF_TBU_CBCR & 0xfffu, &w.tbuCbcr[1]);
    if (!clksOk) {
        w.failedStep = 34; w.lastErr = -110;
        IOLog("[TB371FC wifi] stage3 clock timeout cbcr=%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x\n",
              w.clkCbcr[0], w.clkCbcr[1], w.clkCbcr[2], w.clkCbcr[3],
              w.clkCbcr[4], w.clkCbcr[5], w.clkCbcr[6], w.clkCbcr[7]);
        return false;
    }

    /* 5. Reset PCIe0 controller core (GCC_PCIE_0_BCR) and program PARF (pcie-qcom.c qcom_pcie_init_2_7_0) */
    wr32(w.gccPcie0.va, TB_GCC_PCIE_0_BCR & 0xfffu, 1u);
    IOSleep(2);
    wr32(w.gccPcie0.va, TB_GCC_PCIE_0_BCR & 0xfffu, 0u);
    IOSleep(2);

    wr32(w.parf.va, TB_PARF_DEVICE_TYPE, TB_PARF_DEVICE_TYPE_RC);
    wr32(w.parf.va, TB_PARF_PHY_CTRL, rd32(w.parf.va, TB_PARF_PHY_CTRL) & ~TB_PARF_PHY_CTRL_PWR_DOWN);
    wr32(w.parf.va, TB_PARF_DBI_BASE_ADDR_V2, static_cast<uint32_t>(TB_PCIE0_DBI_BASE));
    wr32(w.parf.va, TB_PARF_DBI_BASE_ADDR_V2_HI, static_cast<uint32_t>(TB_PCIE0_DBI_BASE >> 32));
    wr32(w.parf.va, TB_PARF_ATU_BASE_ADDR, static_cast<uint32_t>(TB_PCIE0_ATU_BASE));
    wr32(w.parf.va, TB_PARF_ATU_BASE_ADDR_HI, static_cast<uint32_t>(TB_PCIE0_ATU_BASE >> 32));
    wr32(w.parf.va, TB_PARF_SLV_ADDR_SPACE_SZ_V2, 0u);
    wr32(w.parf.va, TB_PARF_SLV_ADDR_SPACE_SZ_V2HI, TB_PARF_SLV_ADDR_SPACE_HI_VAL);
    wr32(w.parf.va, TB_PARF_SYS_CTRL, rd32(w.parf.va, TB_PARF_SYS_CTRL) & ~TB_PARF_SYS_CTRL_MAC_PWRDN_MUX);
    wr32(w.parf.va, TB_PARF_MHI_CLOCK_RESET_CTRL, rd32(w.parf.va, TB_PARF_MHI_CLOCK_RESET_CTRL) | TB_PARF_MHI_BYPASS);
    wr32(w.parf.va, TB_PARF_PM_CTRL, rd32(w.parf.va, TB_PARF_PM_CTRL) & ~TB_PARF_PM_CTRL_REQ_NOT_L1);
    wr32(w.parf.va, TB_PARF_AXI_MSTR_WR_ADDR_HALT2, rd32(w.parf.va, TB_PARF_AXI_MSTR_WR_ADDR_HALT2) | TB_PARF_WR_ADDR_HALT_EN);

    /* 6. Reset QMP PHY (GCC_PCIE_0_PHY_BCR) and apply stock TB371FC 99-entry init sequence */
    wr32(w.gccPcie0Rst.va, TB_GCC_PCIE_0_PHY_BCR & 0xfffu, 1u);
    IODelay(300);
    wr32(w.gccPcie0Rst.va, TB_GCC_PCIE_0_PHY_BCR & 0xfffu, 0u);
    IODelay(300);

    for (unsigned i = 0; i < TB_PCIE0_PHY_SEQ_PRE_PIPE_COUNT; ++i) {
        wr32(w.phy.va, kTb371fcPcie0PhySeq[i].offset, kTb371fcPcie0PhySeq[i].value);
        if (kTb371fcPcie0PhySeq[i].delay_us) IODelay(kTb371fcPcie0PhySeq[i].delay_us);
    }

    /* Enable GCC_PCIE_0_PIPE_CLK (HALT_SKIP) right before releasing PHY SW_RESET & starting SerDes */
    wr32(w.gccVote.va, TB_GCC_VOTE_REG & 0xfffu,
         rd32(w.gccVote.va, TB_GCC_VOTE_REG & 0xfffu) | TB_GCC_VOTE_PCIE0_PIPE);
    IODelay(100);

    for (unsigned i = TB_PCIE0_PHY_SEQ_PRE_PIPE_COUNT; i < TB_PCIE0_PHY_SEQ_TOTAL_COUNT; ++i) {
        wr32(w.phy.va, kTb371fcPcie0PhySeq[i].offset, kTb371fcPcie0PhySeq[i].value);
    }
    IOSleep(2);

    bool phyReady = false;
    w.phyWaitUs = 0;
    for (unsigned i = 0; i < 1000u; ++i) {
        w.phyStatus = rd32(w.phy.va, TB_QMP_PCS_STATUS1);
        if (!(w.phyStatus & TB_QMP_PCS_STATUS1_PHYSTATUS)) {
            phyReady = true;
            w.phyWaitUs = i * 200u;
            break;
        }
        IODelay(200);
    }
    if (!phyReady) {
        w.failedStep = 35; w.lastErr = -110;
        IOLog("[TB371FC wifi] stage3 QMP PHY lock timeout status1=0x%08x\n", w.phyStatus);
        return false;
    }

    w.stageDone = 3u;
    IOLog("[TB371FC wifi] stage3 clocks + QMP PHY LOCKED (status1=0x%08x in %uus)\n", w.phyStatus, w.phyWaitUs);
    return true;
}

bool runStage4LinkAndEnum(WifiState &w) {
    if (!mapRegion(TB_PCIE0_DBI_BASE, TB_PCIE0_DBI_SIZE, w.dbi) ||
        !mapRegion(TB_PCIE0_ATU_BASE, TB_PCIE0_ATU_SIZE, w.atu) ||
        !mapRegion(TB_PCIE0_CFG_BASE, TB_PCIE0_CFG_SIZE, w.cfg)) {
        w.failedStep = 40; w.lastErr = -12; return false;
    }

    /* 1. Verify DWC RC is alive now that pipe_clk is locked */
    w.rcVidDid = rd32(w.dbi.va, TB_PCI_VENDOR_DEVICE_ID);
    w.dwcVer   = rd32(w.dbi.va, TB_DWC_VERSION_NUMBER);
    w.pcieCapOff = findPciCap(w.dbi.va, TB_PCI_CAP_ID_EXP);
    if (w.rcVidDid == 0xffffffffu || w.rcVidDid == 0u || !w.pcieCapOff) {
        w.failedStep = 41; w.lastErr = -5;
        IOLog("[TB371FC wifi] stage4 invalid RC DBI vidDid=0x%08x ver=0x%08x cap=0x%x\n",
              w.rcVidDid, w.dwcVer, w.pcieCapOff);
        return false;
    }

    /* 2. Configure DWC Root Complex (pcie-designware-host.c dw_pcie_setup_rc + qcom_pcie_post_init_2_7_0) */
    wr32(w.dbi.va, TB_DWC_MISC_CONTROL_1, rd32(w.dbi.va, TB_DWC_MISC_CONTROL_1) | TB_DWC_DBI_RO_WR_EN);

    /* Clear HPC and ASPM L0s (base.dts: qcom,no-l0s-supported) */
    wr32(w.dbi.va, w.pcieCapOff + TB_PCI_EXP_SLTCAP,
         rd32(w.dbi.va, w.pcieCapOff + TB_PCI_EXP_SLTCAP) & ~TB_PCI_EXP_SLTCAP_HPC);
    wr32(w.dbi.va, w.pcieCapOff + TB_PCI_EXP_LNKCAP,
         rd32(w.dbi.va, w.pcieCapOff + TB_PCI_EXP_LNKCAP) & ~TB_PCI_EXP_LNKCAP_ASPM_L0S);

    /* Single-lane Gen3 RC port link control */
    uint32_t plc = rd32(w.dbi.va, TB_DWC_PORT_LINK_CTRL);
    plc &= ~(TB_DWC_PORT_LINK_FAST_MODE | TB_DWC_PORT_LINK_MODE_MASK);
    plc |= TB_DWC_PORT_LINK_DLL_EN | TB_DWC_PORT_LINK_MODE_1_LANE;
    wr32(w.dbi.va, TB_DWC_PORT_LINK_CTRL, plc);

    uint32_t lwsc = rd32(w.dbi.va, TB_DWC_LINK_WIDTH_SPEED_CTRL);
    lwsc &= ~TB_DWC_PORT_LOGIC_WIDTH_MASK;
    lwsc |= TB_DWC_PORT_LOGIC_WIDTH_1_LANE | TB_DWC_PORT_LOGIC_SPEED_CHANGE;
    wr32(w.dbi.va, TB_DWC_LINK_WIDTH_SPEED_CTRL, lwsc);

    /* RC BAR0/BAR1 cleared, Bus 0/1/0xff, MEM window 0x60300000..0x63ffffff, PCI Bridge class, CMD enabled */
    wr32(w.dbi.va, TB_PCI_BAR0, 0u);
    wr32(w.dbi.va, TB_PCI_BAR1, 0u);
    wr32(w.dbi.va, TB_PCI_PRIMARY_BUS, (rd32(w.dbi.va, TB_PCI_PRIMARY_BUS) & 0xff000000u) | 0x00ff0100u);
    wr32(w.dbi.va, TB_PCI_MEMORY_BASE, 0x63f06030u); /* base=0x60300000, limit=0x63ffffff */
    wr32(w.dbi.va, TB_PCI_PREF_MEMORY_BASE, 0x0000fff0u); /* disabled prefetch window */
    wr16(w.dbi.va, TB_PCI_CLASS_REVISION + 2u, 0x0604u); /* PCI_CLASS_BRIDGE_PCI */
    wr32(w.dbi.va, TB_PCI_COMMAND,
         (rd32(w.dbi.va, TB_PCI_COMMAND) & 0xffff0000u) |
         TB_PCI_CMD_IO | TB_PCI_CMD_MEMORY | TB_PCI_CMD_MASTER | TB_PCI_CMD_SERR);

    wr32(w.dbi.va, TB_DWC_MISC_CONTROL_1, rd32(w.dbi.va, TB_DWC_MISC_CONTROL_1) & ~TB_DWC_DBI_RO_WR_EN);

    /* 3. Program BDF-to-SID table (0x0000->0x1c00, 0x0100->0x1c01) */
    programBdfToSid(w.parf.va);

    /* 4. Deassert PERST# (hold LOW >= 100ms total, then drive HIGH) and start LTSSM */
    IOSleep(105);
    writeGpioOut(w.gpioPerst.va, tb371fc_pcie_tlmm_cfg_val(1u, 0u, 0u, 1u), true);
    IOSleep(2);
    snapshotGpios(w);

    wr32(w.parf.va, TB_PARF_LTSSM, rd32(w.parf.va, TB_PARF_LTSSM) | TB_PARF_LTSSM_EN);

    bool linkUp = false;
    w.linkWaitMs = 0;
    for (unsigned ms = 0; ms < 500u; ++ms) {
        w.lnkSta = rd16(w.dbi.va, w.pcieCapOff + TB_PCI_EXP_LNKSTA);
        w.dbg0   = rd32(w.dbi.va, TB_DWC_PORT_DEBUG0);
        w.dbg1   = rd32(w.dbi.va, TB_DWC_PORT_DEBUG1);
        if ((w.lnkSta & TB_PCI_EXP_LNKSTA_DLLLA) && (w.dbg1 & TB_DWC_PORT_DEBUG1_LINK_UP)) {
            linkUp = true;
            w.linkWaitMs = ms;
            break;
        }
        IOSleep(1);
    }
    if (!linkUp) {
        w.failedStep = 42; w.lastErr = -110;
        IOLog("[TB371FC wifi] stage4 LTSSM link timeout lnkSta=0x%04x dbg0=0x%08x dbg1=0x%08x\n",
              w.lnkSta, w.dbg0, w.dbg1);
        return false;
    }

    /* Give EP 20ms after DLLLA before first CFG0 read (PCIe spec T_rhfa) */
    IOSleep(20);

    /* 5. Program iATU OB0 for CFG0 -> Bus 1, Dev 0, Func 0 and enumerate endpoint */
    if (!progOutboundAtu(w.atu.va, 0u, TB_ATU_TYPE_CFG0,
                         TB_PCIE0_CFG_BASE, tb371fc_pcie_atu_cfg_target(1u, 0u, 0u), 0x10000u)) {
        w.failedStep = 43; w.lastErr = -110; return false;
    }
    /* Re-verify link is up right before touching CFG0 to avoid SError */
    if (!(rd16(w.dbi.va, w.pcieCapOff + TB_PCI_EXP_LNKSTA) & TB_PCI_EXP_LNKSTA_DLLLA)) {
        w.failedStep = 44; w.lastErr = -6; return false;
    }

    w.epVidDid   = rd32(w.cfg.va, TB_PCI_VENDOR_DEVICE_ID);
    w.epClassRev = rd32(w.cfg.va, TB_PCI_CLASS_REVISION);
    w.epSubsys   = rd32(w.cfg.va, 0x2cu);
    if (w.epVidDid == 0xffffffffu || w.epVidDid == 0u) {
        w.failedStep = 45; w.lastErr = -19;
        IOLog("[TB371FC wifi] stage4 EP CFG0 read empty: 0x%08x\n", w.epVidDid);
        return false;
    }

    /* Probe EP BAR0 size */
    const uint32_t origBar0 = rd32(w.cfg.va, TB_PCI_BAR0);
    w.epBar0Raw = origBar0;
    w.epBar0Is64 = ((origBar0 & 0x6u) == 0x4u) ? 1u : 0u;
    wr32(w.cfg.va, TB_PCI_BAR0, 0xffffffffu);
    const uint32_t maskLo = rd32(w.cfg.va, TB_PCI_BAR0);
    uint32_t maskHi = 0u;
    if (w.epBar0Is64) {
        wr32(w.cfg.va, TB_PCI_BAR1, 0xffffffffu);
        maskHi = rd32(w.cfg.va, TB_PCI_BAR1);
        wr32(w.cfg.va, TB_PCI_BAR1, 0u);
    }
    wr32(w.cfg.va, TB_PCI_BAR0, origBar0);
    w.epBar0Size = tb371fc_pcie_bar_size(maskLo, maskHi, w.epBar0Is64);

    w.stageDone = 4u;
    IOLog("[TB371FC wifi] stage4 LINK UP (%ums Gen%u x%u) EP=0x%08x class=0x%08x BAR0_sz=0x%llx (64b=%u)\n",
          w.linkWaitMs, w.lnkSta & 0xfu, (w.lnkSta >> 4) & 0x3fu,
          w.epVidDid, w.epClassRev, static_cast<unsigned long long>(w.epBar0Size), w.epBar0Is64);
    return true;
}

bool runStage5BarAndMhi(WifiState &w) {
    if (w.epBar0Size < 0x1000u || w.epBar0Size > 0x02000000ULL) {
        w.failedStep = 50; w.lastErr = -22; return false;
    }
    if (!(rd16(w.dbi.va, w.pcieCapOff + TB_PCI_EXP_LNKSTA) & TB_PCI_EXP_LNKSTA_DLLLA)) {
        w.failedStep = 51; w.lastErr = -6; return false;
    }

    /* 1. Assign BAR0 = 0x60400000 (4 MiB aligned inside 0x60300000..0x63ffffff) & enable MEM+MASTER */
    wr32(w.cfg.va, TB_PCI_BAR0, static_cast<uint32_t>(TB_PCIE0_EP_BAR0_ADDR));
    if (w.epBar0Is64) wr32(w.cfg.va, TB_PCI_BAR1, 0u);
    wr16(w.cfg.va, TB_PCI_COMMAND,
         static_cast<uint16_t>(rd16(w.cfg.va, TB_PCI_COMMAND) | TB_PCI_CMD_MEMORY | TB_PCI_CMD_MASTER));

    /* 2. Configure iATU OB1 for MEM window covering BAR0 */
    if (!progOutboundAtu(w.atu.va, 1u, TB_ATU_TYPE_MEM,
                         TB_PCIE0_EP_BAR0_ADDR, TB_PCIE0_EP_BAR0_ADDR, w.epBar0Size)) {
        w.failedStep = 52; w.lastErr = -110; return false;
    }

    /* 3. Configure APPS SMMU bypass for SID 0x1c00 (RC) and 0x1c01 (EP) so future MHI DMA works */
    if (mapRegion(TB_WIFI_SMMU_BASE, TB_WIFI_SMMU_SIZE, w.smmu)) {
        struct smmu_io io = { reinterpret_cast<void *>(w.smmu.va), smmuRd, smmuWr };
        struct smmu_plan pRc = smmu_plan_bypass(&io, TB_PCIE0_SMMU_SID_RC, 0x80000000ULL, 0x200000000ULL);
        const char *e1 = smmu_configure_bypass(&io, &pRc, TB_PCIE0_SMMU_SID_RC);
        struct smmu_plan pEp = smmu_plan_bypass(&io, TB_PCIE0_SMMU_SID_EP, 0x80000000ULL, 0x200000000ULL);
        const char *e2 = smmu_configure_bypass(&io, &pEp, TB_PCIE0_SMMU_SID_EP);
        w.smmuRcSlot = e1 ? -1 : static_cast<int>(pRc.slot);
        w.smmuEpSlot = e2 ? -1 : static_cast<int>(pEp.slot);
        w.smmuBank   = (!e2) ? static_cast<int>(pEp.bank) : ((!e1) ? static_cast<int>(pRc.bank) : -1);
        const char *err = e2 ? e2 : e1;
        if (err) {
            snprintf(w.smmuErr, sizeof(w.smmuErr), "%s", err);
        } else {
            w.smmuErr[0] = '\0';
        }
    }

    /* 4. Map EP BAR0 and read QCA6390 MHI + BHI registers */
    const uint64_t mapLen = (w.epBar0Size > 0x00200000ULL) ? 0x00200000ULL : w.epBar0Size;
    if (!mapRegion(TB_PCIE0_EP_BAR0_ADDR, mapLen, w.bar0)) {
        w.failedStep = 53; w.lastErr = -12; return false;
    }

    w.mhiRegLen = rd32(w.bar0.va, TB_MHI_REGLEN);
    w.mhiVer    = rd32(w.bar0.va, TB_MHI_VER);
    w.mhiCfg    = rd32(w.bar0.va, TB_MHI_CFG);
    w.bhiOff    = rd32(w.bar0.va, TB_MHI_BHIOFF);
    w.bhieOff   = rd32(w.bar0.va, TB_MHI_BHIEOFF);
    w.mhiStatus = rd32(w.bar0.va, TB_MHI_STATUS);
    w.tcsrHwVer = rd32(w.bar0.va, TB_TCSR_SOC_HW_VERSION);

    if (w.bhiOff > 0u && w.bhiOff + 0x50u <= mapLen) {
        w.bhiVerMin  = rd32(w.bar0.va, w.bhiOff + TB_BHI_VERSION_MINOR);
        w.bhiVerMaj  = rd32(w.bar0.va, w.bhiOff + TB_BHI_VERSION_MAJOR);
        w.bhiExecEnv = rd32(w.bar0.va, w.bhiOff + TB_BHI_EXECENV);
        w.bhiStatus  = rd32(w.bar0.va, w.bhiOff + TB_BHI_STATUS);
        w.bhiSerial  = rd32(w.bar0.va, w.bhiOff + TB_BHI_SERIALNU);
    }

    w.stageDone = 5u;
    IOLog("[TB371FC wifi] stage5 MHI ver=0x%08x sts=0x%08x bhi=0x%x bhie=0x%x ee=%u(%s) sn=0x%08x hw=0x%08x smmu=(%d,%d/b%d)\n",
          w.mhiVer, w.mhiStatus, w.bhiOff, w.bhieOff, w.bhiExecEnv,
          tb371fc_pcie_bhi_ee_name(w.bhiExecEnv), w.bhiSerial, w.tcsrHwVer,
          w.smmuRcSlot, w.smmuEpSlot, w.smmuBank);
    return true;
}

void wifiWorkerThread(void *param, wait_result_t) {
    const uint32_t req = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(param));
    WifiState &w = gWifi;
    w.targetMode = req;
    w.failedStep = 0;
    w.lastErr = 0;

    bool ok = true;
    if (ok && req >= 1u && w.stageDone < 1u) ok = runStage1Audit(w);
    if (ok && req >= 2u && w.stageDone < 2u) ok = runStage2Power(w);
    if (ok && req >= 3u && w.stageDone < 3u) ok = runStage3ClocksAndPhy(w);
    if (ok && req >= 4u && w.stageDone < 4u) ok = runStage4LinkAndEnum(w);
    if (ok && req >= 5u && w.stageDone < 5u) ok = runStage5BarAndMhi(w);

    __atomic_store_n(&w.busy, 0u, __ATOMIC_RELEASE);
}

} // namespace

extern "C" {

bool tb371fc_wifi_request_mode(uint32_t mode) {
    if (mode < 1u || mode > 5u) return false;
    if (__atomic_exchange_n(&gWifi.busy, 1u, __ATOMIC_ACQ_REL) != 0u) return false;
    thread_t th = nullptr;
    if (kernel_thread_start(wifiWorkerThread, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
        return true;
    }
    __atomic_store_n(&gWifi.busy, 0u, __ATOMIC_RELEASE);
    return false;
}

void tb371fc_wifi_probe(void) {
    static int started = 0;
    if (started) return;
    started = 1;
    unsigned mode = 0;
    if (PE_parse_boot_argn("tb371fc-wifi", &mode, sizeof(mode)) && mode >= 1u) {
        if (mode > 5u) mode = 5u;
        (void)tb371fc_wifi_request_mode(mode);
    }
}

void tb371fc_wifi_snapshot(char *buf, size_t cap) {
    if (!buf || !cap) return;
    const WifiState &w = gWifi;
    int n = snprintf(
        buf, cap,
        "[usb] WIFI: stg=%u/%u busy=%u fail=%u err=%d gdsc=%08x>%08x rsc=%08x "
        "rails=(%d,%d,%d,%d,%d,%d,%d,cx=%d) smpf2=%x rfclk1=%x\r\n",
        w.stageDone, w.targetMode, __atomic_load_n(&w.busy, __ATOMIC_ACQUIRE),
        w.failedStep, w.lastErr, w.gdscBefore, w.gdscAfter, w.rscDrvId,
        w.railRc[0], w.railRc[1], w.railRc[2], w.railRc[3], w.railRc[4], w.railRc[5], w.railRc[6], w.cxRc,
        w.extraAddr[0], w.extraAddr[1]);
    if (n < 0 || static_cast<size_t>(n) >= cap) return;
    size_t pos = static_cast<size_t>(n);

    n = snprintf(
        buf + pos, cap - pos,
        "[usb] WIFI_PHY: gpio(20=%x 21=%x 79=%x 80=%x 81=%x 124=%x) phy_sts=%08x(%uus) tbu=%08x/%08x\r\n",
        w.gpioSnap[0], w.gpioSnap[1], w.gpioSnap[2], w.gpioSnap[3], w.gpioSnap[4], w.gpioSnap[5],
        w.phyStatus, w.phyWaitUs, w.tbuCbcr[0], w.tbuCbcr[1]);
    if (n < 0 || pos + static_cast<size_t>(n) >= cap) return;
    pos += static_cast<size_t>(n);

    n = snprintf(
        buf + pos, cap - pos,
        "[usb] WIFI_PCI: rc=%08x ver=%08x cap=%x lnk=%04x(Gen%u x%u %ums) dbg=%08x/%08x ep=%08x cls=%08x sub=%08x bar0=0x%llx(64=%u)\r\n",
        w.rcVidDid, w.dwcVer, w.pcieCapOff, w.lnkSta,
        w.lnkSta & 0xfu, (w.lnkSta >> 4) & 0x3fu, w.linkWaitMs, w.dbg0, w.dbg1,
        w.epVidDid, w.epClassRev, w.epSubsys,
        static_cast<unsigned long long>(w.epBar0Size), w.epBar0Is64);
    if (n < 0 || pos + static_cast<size_t>(n) >= cap) return;
    pos += static_cast<size_t>(n);

    snprintf(
        buf + pos, cap - pos,
        "[usb] WIFI_MHI: ver=%08x cfg=%08x sts=%08x bhi=%x bhie=%x ee=%u(%s) bsts=%08x sn=%08x hw=%08x smmu=(%d,%d/b%d%s%s)\r\n",
        w.mhiVer, w.mhiCfg, w.mhiStatus, w.bhiOff, w.bhieOff,
        w.bhiExecEnv, tb371fc_pcie_bhi_ee_name(w.bhiExecEnv), w.bhiStatus, w.bhiSerial, w.tcsrHwVer,
        w.smmuRcSlot, w.smmuEpSlot, w.smmuBank, w.smmuErr[0] ? " err=" : "", w.smmuErr);
}

} // extern "C"
