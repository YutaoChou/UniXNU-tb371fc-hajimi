// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB371FC Wi-Fi RPMH adapter: one ACTIVE VRM vote per call on the application processor's RSC DRV2
// (0x18220000), the same helper T970WifiProbe.cpp called t970_rpmh_write. The command database and the
// RSC window are mapped once, lazily, and kept. Votes use TCS 1: sm8250's apps RSC declares
// <ACTIVE_TCS 2>, so active TCSes are 0 and 1 only; the touch driver and the USB debug bring-up own TCS 0
// early in boot, and two writers filling one TCS at once can make the AOP/APPS RSC report a fatal error.
//
// Word semantics (as the probe and the T970 helper): 0 = voltage in mV, 4 = enable (1) / disable (0),
// 8 = mode (7 = HPM/PWM for the LDOs). The resource name is the command-DB key (at most 8 bytes).
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <stdint.h>
#include "J716fQcomRpmh.h"

namespace {
constexpr uint64_t kCmdDbBase = 0x80860000ull, kCmdDbBytes = 0x20000;
constexpr uint64_t kRscBase = 0x18220000ull, kRscBytes = 0x10000;
constexpr unsigned kTcsOffset = 0x0d00;
constexpr unsigned kTcsIndex = 1;

IOMemoryMap *gDbMap;
IOMemoryMap *gRscMap;
const uint8_t *gDb;
volatile uint8_t *gTcs;
volatile uint32_t *gRsc;
bool gBusy;

bool ensureMapped() {
    if (gTcs) return true;
    IODeviceMemory *db = IODeviceMemory::withRange(kCmdDbBase, kCmdDbBytes);
    IODeviceMemory *rsc = IODeviceMemory::withRange(kRscBase, kRscBytes);
    if (db) {
        gDbMap = db->map(kIOMapAnywhere | kIOMapInhibitCache);
        db->release();
    }
    if (rsc) {
        gRscMap = rsc->map(kIOMapAnywhere | kIOMapInhibitCache);
        rsc->release();
    }
    if (!gDbMap || !gRscMap) return false;
    gDb = reinterpret_cast<const uint8_t *>(gDbMap->getVirtualAddress());
    gRsc = reinterpret_cast<volatile uint32_t *>(gRscMap->getVirtualAddress());
    gTcs = reinterpret_cast<volatile uint8_t *>(gRsc) + kTcsOffset;
    return gDb && gRsc;
}

// Copy of J716fUsbDebugHw.h's rpmhSendActive for TCS 1 (that one is private to the USB file's anonymous
// namespace and hard-codes TCS 0).
int sendActive(const uint32_t *addrs, const uint32_t *vals, unsigned count) {
    const QcomRscLayout layout = qcom_rsc_layout(gRsc[0]);
    QcomRpmhWrite writes[16], fin[8];
    const uint32_t bit = 1u << kTcsIndex;

    *reinterpret_cast<volatile uint32_t *>(gTcs + 0x00u) |= bit;   // DRV_IRQ_ENABLE for this TCS
    __asm__ volatile("dsb sy" ::: "memory");
    const unsigned preFn = qcom_rpmh_finish(&layout, kTcsIndex, fin, 8);
    for (unsigned i = 0; i < preFn; ++i)
        *reinterpret_cast<volatile uint32_t *>(gTcs + fin[i].offset) = fin[i].value;
    __asm__ volatile("dsb sy" ::: "memory");

    const unsigned wn = qcom_rpmh_active_request(&layout, kTcsIndex, addrs, vals, count, writes, 16);
    if (!wn) return -22;
    for (unsigned i = 0; i < wn; ++i)
        *reinterpret_cast<volatile uint32_t *>(gTcs + writes[i].offset) = writes[i].value;
    __asm__ volatile("dsb sy" ::: "memory");

    bool done = false;
    for (unsigned i = 0; i < 10000; ++i) {
        if (*reinterpret_cast<volatile uint32_t *>(gTcs + layout.irq_status) & bit) {
            done = true;
            break;
        }
        IODelay(5);
    }
    const unsigned fn = qcom_rpmh_finish(&layout, kTcsIndex, fin, 8);
    for (unsigned i = 0; i < fn; ++i)
        *reinterpret_cast<volatile uint32_t *>(gTcs + fin[i].offset) = fin[i].value;
    __asm__ volatile("dsb sy" ::: "memory");
    return done ? 0 : -110;
}

int rawWrite(const char *name, uint32_t word, uint32_t value) {
    QcomRpmhResource res = {};
    if (qcom_cmd_db_find(gDb, kCmdDbBytes, name, &res) != QcomRpmhOk || !res.address) return -2;
    uint32_t addr = res.address + word, val = value;
    return sendActive(&addr, &val, 1);
}
}  // namespace

extern "C" int tb371_rpmh_write(const char *name, uint32_t word, uint32_t value) {
    if (!name) return -5;
    while (__atomic_exchange_n(&gBusy, true, __ATOMIC_ACQUIRE)) IOSleep(1);
    const int rc = ensureMapped() ? rawWrite(name, word, value) : -200;
    __atomic_store_n(&gBusy, false, __ATOMIC_RELEASE);
    return rc;
}

extern "C" int tb371_rpmh_send_active(const uint32_t *addrs, const uint32_t *vals, unsigned count) {
    if (!addrs || !vals || !count || count > 4u) return -22;
    while (__atomic_exchange_n(&gBusy, true, __ATOMIC_ACQUIRE)) IOSleep(1);
    const int rc = ensureMapped() ? sendActive(addrs, vals, count) : -200;
    __atomic_store_n(&gBusy, false, __ATOMIC_RELEASE);
    return rc;
}
