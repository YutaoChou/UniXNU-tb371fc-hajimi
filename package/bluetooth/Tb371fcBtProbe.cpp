// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB371FC (SM8250-AC) Qualcomm QCA6390 Bluetooth driver over QUPv3 wrapper 0 SE6 UART.
//
// Coordinates shared QCA6390 power rails and GCC vote register 0x52008 with Wi-Fi
// (J716fWifiProbe.cpp), loads htbtfw20.tlv / htnv20.bin read-only from UFS LUN 4
// bluetooth_a (Tb371fcBtFirmware.c), drives GENI UART DMA + IBS via QcaBluetooth,
// and exposes Apple's native com.apple.uart.sk.bluetooth (UART.SK) transport and
// /arm-io/bluetooth IOService for iPadOS 17.7.11 bluetoothd + BlueTool.
//
// Boot args:
//   tb371-bt=1       Enable QCA6390 Bluetooth bring-up and UART.SK transport.
//   tb371-bt-log=2   Enable pre-boot GENI internal loopback test and verbose traces.
//   tb371-bt-noibs=1 Keep SE6 serial clock always on (disable IBS clock gating).
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "qbt.h"
#include "qbt_geni.h"
#include "qbt_transport.h"
#include "J716fSmmuBypass.h"
#include "Tb371fcBtBoard.h"
#include "Tb371fcBtFirmware.h"

int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
int armcpu_spi_share(uint32_t, void (*)(void *), void *) __attribute__((weak_import));
int armcpu_spi_mask(uint32_t, bool) __attribute__((weak_import));
int tb371_rpmh_write(const char *name, uint32_t word, uint32_t value) __attribute__((weak_import));
uint32_t tb371_gcc_vote1_update(volatile uint32_t *gcc, uint32_t setBits, uint32_t clrBits) __attribute__((weak_import));
extern volatile int native_gpu_addon_stage __attribute__((weak_import));
extern volatile uint32_t tb371_wifi_stats[28] __attribute__((weak_import));

volatile uint64_t tb371_bt_stats[32];
volatile uint32_t tb371_bt_boot_state[12];
uint8_t tb371_bt_boot_rx[128];
volatile uint32_t tb371_bt_boot_rx_len;
volatile uint64_t tb371_bt_ibs[8];
volatile uint32_t tb371_bt_procs[4];
volatile uint32_t tb371_bt_disc[4];

struct proc;
void proc_iterate(unsigned int, int (*)(struct proc *, void *), void *,
                  int (*)(struct proc *, void *), void *);
int proc_pid(struct proc *);
char *proc_best_name(struct proc *);
}

namespace {

struct Region {
    IOMemoryMap *map = nullptr;
    volatile uint32_t *va = nullptr;
};

struct BluetoothState {
    Region gcc, uart, wrapper, tlmm, smmu;
    IOService *radio = nullptr;
    IOBufferMemoryDescriptor *dma = nullptr;
    struct smmu_plan domain = {};
    uint64_t dma_pa = 0;
    struct qbt_geni geni = {};
    struct qbt *core = nullptr;
    uint64_t rx_seq = 0;
    uint32_t pending = 0;
    uint32_t rx_wake = 0;
    uint32_t power_req = 0;
    uint32_t started = 0;
    uint32_t hw_ver = 0;
    uint32_t fw_rev = 0;
    uint32_t dfs_ctrl = 0;
    uint32_t rcg_hz = 0;
    unsigned oversampling = 16u;
    unsigned log_level = 0u;
    unsigned no_ibs = 0u;
    unsigned baud = 0u;
    uint8_t address[6] = {};
    char fw_label[64] = {};
    bool resources = false;
    bool powered = false;
    bool gated = false;
    bool clocked = false;
    bool serial_irq = false;
    bool wake_irq = false;
    bool service = false;
    bool initializing = false;
    bool loopback = false;
    uint8_t loop_rx[16] = {};
    unsigned loop_len = 0u;
} bt;

constexpr uint32_t kDmaBytes = 32768u;

bool mapRegion(Region &r, uint64_t base, uint64_t bytes) {
    if (r.va) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(base, bytes);
    r.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    r.va = r.map ? reinterpret_cast<volatile uint32_t *>(r.map->getVirtualAddress()) : nullptr;
    return r.va != nullptr;
}

inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }

uint64_t nowNs(void *) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

void wakeWorker(void *) {
    __atomic_store_n(&bt.pending, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(&bt.pending));
}

void waitUntil(void *, uint64_t deadline) {
    if (__atomic_exchange_n(&bt.pending, 0u, __ATOMIC_ACQ_REL)) return;
    if (deadline == UINT64_MAX) {
        assert_wait(reinterpret_cast<event_t>(&bt.pending), THREAD_UNINT);
    } else {
        uint64_t absTime = 0;
        nanoseconds_to_absolutetime(deadline, &absTime);
        assert_wait_deadline(reinterpret_cast<event_t>(&bt.pending), THREAD_UNINT, absTime);
    }
    if (__atomic_exchange_n(&bt.pending, 0u, __ATOMIC_ACQ_REL)) {
        clear_wait(current_thread(), THREAD_AWAKENED);
    } else {
        thread_block(THREAD_CONTINUE_NULL);
    }
}

uint32_t urd(void *, uint32_t reg) { return bt.uart.va[reg / 4u]; }
void uwr(void *, uint32_t reg, uint32_t val) { bt.uart.va[reg / 4u] = val; barrier(); }
uint32_t grd(uint32_t reg) { return bt.gcc.va[reg / 4u]; }
void gwr(uint32_t reg, uint32_t val) { bt.gcc.va[reg / 4u] = val; barrier(); }
uint32_t srd(void *, unsigned reg) { return bt.smmu.va[reg / 4u]; }
void swr(void *, unsigned reg, uint32_t val) { bt.smmu.va[reg / 4u] = val; barrier(); }
void dmaBarrier(void *) { barrier(); }

void dmaSync(void *, const struct qbt_dma_buffer *buffer, size_t bytes, bool forDevice, bool tx) {
    if (bytes && (forDevice || !tx)) {
        uint64_t ctr = 0;
        __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
        const size_t line = 4u << ((ctr >> 16) & 15u);
        uintptr_t at = reinterpret_cast<uintptr_t>(buffer->bytes) & ~(line - 1u);
        const uintptr_t end = reinterpret_cast<uintptr_t>(buffer->bytes) + bytes;
        for (; at < end; at += line) {
            if (tx) __asm__ volatile("dc cvac, %0" :: "r"(at) : "memory");
            else if (forDevice) __asm__ volatile("dc civac, %0" :: "r"(at) : "memory");
            else __asm__ volatile("dc ivac, %0" :: "r"(at) : "memory");
        }
    }
    barrier();
}

void irqMask(void *, bool masked) {
    if (bt.serial_irq && &armcpu_spi_mask) {
        (void)armcpu_spi_mask(TB371_BT_UART_INTID, masked);
    }
}

void serialIrq(void *) {
    qbt_geni_irq(&bt.geni);
}

inline volatile uint32_t *gpioRegs(unsigned gpio) {
    return bt.tlmm.va + (tb371_bt_tlmm_north_off(gpio) / 4u);
}

void setPin(unsigned gpio, uint32_t cfg, int output = -1) {
    volatile uint32_t *r = gpioRegs(gpio);
    if (output >= 0) r[1] = output ? 2u : 0u;
    r[0] = cfg;
    if (output >= 0) r[1] = output ? 2u : 0u;
    barrier();
}

void rxIrq(void *) {
    volatile uint32_t *r = gpioRegs(TB371_BT_GPIO_RX);
    if (!(r[3] & 1u)) return;
    /* Shared TLMM summary line: only fire when RX wake IRQ is actively armed. */
    if (!(r[2] & 1u)) {
        tb371_bt_ibs[5] = tb371_bt_ibs[5] + 1u;
        return;
    }
    r[2] &= ~1u;
    r[3] = 0u;
    barrier();
    tb371_bt_ibs[7] = tb371_bt_ibs[7] + 1u;
    __atomic_store_n(&bt.rx_wake, 1u, __ATOMIC_RELEASE);
    wakeWorker(nullptr);
}

void disarmRxWake() {
    volatile uint32_t *r = gpioRegs(TB371_BT_GPIO_RX);
    r[2] &= ~1u;
    r[3] = 0u;
    setPin(TB371_BT_GPIO_RX, TB371_BT_PIN_FUNC(TB371_BT_FUNC_QUP6) | TB371_BT_PIN_PULL_UP);
}

bool waitCbcr(uint32_t reg, bool allowHwCtl) {
    for (unsigned i = 0; i < 2000u; ++i) {
        const uint32_t v = grd(reg);
        if (!(v & TB371_BT_CBCR_CLK_OFF) || (allowHwCtl && (v & TB371_BT_CBCR_HW_CTL))) return true;
        IODelay(2);
    }
    return false;
}

/* Safely update GCC vote register 0x52008 without ever touching PCIe0 Wi-Fi bits 0..5
 * or racing against QUP0 SE3 battery I2C (bit 13). */
bool gccVoteBits(uint32_t bits, bool enable) {
    if (&tb371_gcc_vote1_update) {
        (void)tb371_gcc_vote1_update(bt.gcc.va, enable ? bits : 0u, enable ? 0u : bits);
        return true;
    }
    const uint32_t cur = grd(TB371_BT_GCC_VOTE);
    const uint32_t next = tb371_bt_vote_next(cur, bits, enable ? 1 : 0);
    gwr(TB371_BT_GCC_VOTE, next);
    return true;
}

bool enableWrapperAndS6Clocks() {
    gwr(TB371_BT_GCC_GPLL0_VOTE, grd(TB371_BT_GCC_GPLL0_VOTE) | TB371_BT_GCC_GPLL0_BIT);
    for (unsigned i = 0; i < 1000u && !(grd(TB371_BT_GCC_GPLL0_MODE) & (1u << 31)); ++i) IODelay(2);
    gccVoteBits(TB371_BT_GCC_VOTE_ALL, true);
    if (!waitCbcr(TB371_BT_CBCR_M_AHB, true) ||
        !waitCbcr(TB371_BT_CBCR_S_AHB, true) ||
        !waitCbcr(TB371_BT_CBCR_CORE, false) ||
        !waitCbcr(TB371_BT_CBCR_CORE_2X, false) ||
        !waitCbcr(TB371_BT_CBCR_S6, false)) {
        return false;
    }
    bt.clocked = true;
    return true;
}

bool setSerialClockGate(bool enabled) {
    gccVoteBits(TB371_BT_GCC_VOTE_S6, enabled);
    if (!enabled) {
        bt.clocked = false;
        return true;
    }
    if (!waitCbcr(TB371_BT_CBCR_S6, false)) return false;
    bt.clocked = true;
    return true;
}

int setRcgRate(uint32_t baud, uint32_t *outHz) {
    Tb371BtRcgPlan plan = {};
    int e = tb371_bt_rcg_plan(baud, bt.oversampling, &plan);
    if (e) return e;

    bt.dfs_ctrl = grd(TB371_BT_RCG_S6_DFS_CTRL);
    if (bt.dfs_ctrl & 1u) {
        /* If bootloader left DFS active, check whether level 0 already matches or disable DFS. */
        IOLog("[bluetooth] warning: S6 DFS_CTRL=0x%x active; programming RCG directly\n", bt.dfs_ctrl);
    }

    if (plan.use_mnd) {
        gwr(TB371_BT_RCG_S6_M, plan.m_reg);
        gwr(TB371_BT_RCG_S6_N, plan.n_reg);
        gwr(TB371_BT_RCG_S6_D, plan.d_reg);
    }
    gwr(TB371_BT_RCG_S6_CFG, plan.cfg_rcgr);
    gwr(TB371_BT_RCG_S6_CMD, grd(TB371_BT_RCG_S6_CMD) | TB371_BT_RCG_CMD_UPDATE);
    for (unsigned i = 0; i < 2000u; ++i) {
        if (!(grd(TB371_BT_RCG_S6_CMD) & TB371_BT_RCG_CMD_UPDATE)) {
            bt.rcg_hz = static_cast<uint32_t>(tb371_bt_rcg_rate(
                grd(TB371_BT_RCG_S6_CFG), grd(TB371_BT_RCG_S6_M), grd(TB371_BT_RCG_S6_N)));
            if (outHz) *outHz = plan.target_hz;
            return 0;
        }
        IODelay(2);
    }
    return -ETIMEDOUT;
}

size_t rxBytes(void *, const uint8_t *bytes, size_t n) {
    if (bt.loopback) {
        size_t take = sizeof(bt.loop_rx) - bt.loop_len;
        if (take > n) take = n;
        memcpy(bt.loop_rx + bt.loop_len, bytes, take);
        bt.loop_len += static_cast<unsigned>(take);
        return n;
    }
    if (bt.log_level >= 2u && bt.initializing) {
        const uint32_t at = __atomic_load_n(&tb371_bt_boot_rx_len, __ATOMIC_RELAXED);
        if (at < sizeof(tb371_bt_boot_rx)) {
            size_t take = sizeof(tb371_bt_boot_rx) - at;
            if (take > n) take = n;
            memcpy(tb371_bt_boot_rx + at, bytes, take);
            __atomic_store_n(&tb371_bt_boot_rx_len, at + static_cast<uint32_t>(take), __ATOMIC_RELEASE);
        }
    }
    bt.rx_seq += n;
    return qbt_receive(bt.core, bytes, n);
}

size_t nativeRx(void *, const uint8_t *bytes, size_t n) {
    return qbt_transport_receive(bytes, static_cast<uint32_t>(n));
}

size_t writeUart(void *, const uint8_t *p, size_t n) {
    return qbt_geni_write(&bt.geni, p, n);
}

bool uartDrained(void *) {
    return bt.gated || qbt_geni_drained(&bt.geni);
}

int uartFlow(void *, bool enabled) {
    qbt_geni_set_flow(&bt.geni, enabled);
    return 0;
}

void pump(void *) {
    if (bt.log_level >= 2u && bt.initializing) {
        struct qbt_stats st;
        qbt_get_stats(bt.core, &st);
        tb371_bt_stats[3] = st.tx_bytes;
        tb371_bt_stats[4] = st.rx_bytes;
        tb371_bt_boot_state[10] = static_cast<uint32_t>(st.tlv_acks) | (static_cast<uint32_t>(st.tlv_sent) << 16);
        tb371_bt_boot_state[11] = static_cast<uint32_t>(st.hardware_errors) |
                                  (static_cast<uint32_t>(st.last_hardware_error) << 8) |
                                  (static_cast<uint32_t>(st.tlv_final_status) << 16);
    }
    if (__atomic_exchange_n(&bt.rx_wake, 0u, __ATOMIC_ACQ_REL) && bt.powered) {
        qbt_rx_wake(bt.core);
        const uint8_t wakeByte = 0xfdu;
        bt.rx_seq++;
        (void)qbt_receive(bt.core, &wakeByte, 1u);
    }
    if (!bt.gated) {
        if (qbt_geni_service(&bt.geni)) wakeWorker(nullptr);
        if (bt.geni.state == QBT_GENI_FAILED) qbt_fail(bt.core, bt.geni.error);
    }
}

int quiesceUart() {
    const uint64_t end = nowNs(nullptr) + 40000000ULL;
    for (;;) {
        const int e = qbt_geni_quiesce(&bt.geni);
        if (!e) return 0;
        if (e != -EINPROGRESS && e != -EBUSY) return e;
        pump(nullptr);
        if (bt.geni.state == QBT_GENI_STOPPED) return 0;
        if (nowNs(nullptr) >= end) return -ETIMEDOUT;
        uint64_t next = qbt_geni_deadline(&bt.geni);
        if (next > end) next = end;
        waitUntil(nullptr, next);
    }
}

int clockVote(void *, bool enabled) {
    if (bt.no_ibs) return 0;
    if (enabled) {
        if (!bt.gated) return 0;
        if (!setSerialClockGate(true)) return -EIO;
        disarmRxWake();
        IODelay(10);
        bt.gated = false;
        return qbt_geni_resume(&bt.geni);
    }
    if (bt.gated) return 0;
    const uint64_t seq = bt.rx_seq;
    const int e = quiesceUart();
    if (e) return e;
    if (seq != bt.rx_seq || qbt_transport_tx_pending()) {
        qbt_geni_resume(&bt.geni);
        return -EBUSY;
    }
    volatile uint32_t *r = gpioRegs(TB371_BT_GPIO_RX);
    r[2] = 0u;
    r[3] = 0u;
    setPin(TB371_BT_GPIO_RX, TB371_BT_PIN_PULL_UP);
    /* Arm falling-edge wake interrupt on RX GPIO 19 routed to APPS summary IRQ 240. */
    r[2] = (3u << 5) | (2u << 2) | (1u << 4) | 1u;
    barrier();
    if (!(r[1] & 1u) || (r[3] & 1u)) {
        disarmRxWake();
        qbt_geni_resume(&bt.geni);
        return -EBUSY;
    }
    /* Keep RTS asserted so controller can deliver IBS wake byte (0xfd). */
    uwr(nullptr, 0x2acu, 0x80000001u);
    bt.gated = true;
    if (!setSerialClockGate(false)) {
        bt.gated = false;
        disarmRxWake();
        qbt_geni_resume(&bt.geni);
        return -EIO;
    }
    return 0;
}

int setRate(void *, uint32_t baud) {
    int e = quiesceUart();
    if (e) return e;
    uint32_t hz = 0;
    e = setRcgRate(baud, &hz);
    if (!e) e = qbt_geni_set_rate(&bt.geni, baud, hz, bt.oversampling);
    if (!e) e = qbt_geni_resume(&bt.geni);
    if (!e) bt.baud = baud;
    return e;
}

void *btAlloc(void *, size_t n) { return IOMallocData(n); }
void btFree(void *, void *p, size_t n) { IOFreeData(p, n); }

int btFirmwareGet(void *, const char *name, const uint8_t **data, size_t *size) {
    uint8_t *bytes = nullptr;
    const int e = tb371fc_bt_fw_read(name, &bytes, size);
    *data = bytes;
    return -e;
}

void btFirmwarePut(void *, const uint8_t *data, size_t size) {
    tb371fc_bt_fw_release(const_cast<uint8_t *>(data), size);
}

void btLog(void *, int level, const char *line) {
    if (level <= 3 || bt.log_level) {
        IOLog("[bluetooth] %s\n", line);
    }
}

uint32_t linePins() {
    static const uint8_t pins[] = {
        TB371_BT_GPIO_CTS, TB371_BT_GPIO_RTS, TB371_BT_GPIO_TX,
        TB371_BT_GPIO_RX, TB371_BT_GPIO_BT_EN, TB371_BT_GPIO_SW_CTRL
    };
    uint32_t bits = 0u;
    for (unsigned i = 0; i < sizeof(pins); ++i) {
        bits |= (gpioRegs(pins[i])[1] & 1u) << i;
    }
    return bits;
}

bool deriveAndPublishAddress() {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    uint64_t hash = 0xcbf29ce484222325ULL;
    static const char domain[] = "unixnu-bluetooth";
    for (unsigned i = 0; i < sizeof(domain) - 1u; ++i) {
        hash = (hash ^ static_cast<uint8_t>(domain[i])) * 0x100000001b3ULL;
    }
    bool nonzero = false;
    if (id && id->getLength() >= 8u) {
        const uint8_t *seed = static_cast<const uint8_t *>(id->getBytesNoCopy());
        for (unsigned i = 0; i < id->getLength(); ++i) {
            nonzero |= (seed[i] != 0u);
            hash = (hash ^ seed[i]) * 0x100000001b3ULL;
        }
    }
    if (!nonzero) {
        /* Fallback deterministic board seed if /chosen/unique-chip-id is absent. */
        static const char fallback[] = "tb371fc-qca6390";
        for (unsigned i = 0; i < sizeof(fallback) - 1u; ++i) {
            hash = (hash ^ static_cast<uint8_t>(fallback[i])) * 0x100000001b3ULL;
        }
    }
    for (unsigned i = 0; i < 6u; ++i) bt.address[i] = static_cast<uint8_t>(hash >> (i * 8u));
    bt.address[0] = (bt.address[0] & 0xfeu) | 0x02u; /* unicast, locally administered */

    if (chosen) {
        (void)chosen->setProperty("mac-address-bluetooth0", bt.address, 6u);
    }

    const uint32_t wire = 1u;
    const uint32_t operBaud = TB371_BT_OPER_BAUD;
    IORegistryEntry *node = IORegistryEntry::fromPath("/arm-io/bluetooth", gIODTPlane);
    if (node) {
        (void)node->setProperty("local-mac-address", bt.address, 6u);
        (void)node->setProperty("transport-encoding", const_cast<uint32_t *>(&wire), sizeof(wire));
        (void)node->setProperty("transport-speed", const_cast<uint32_t *>(&operBaud), sizeof(operBaud));
        node->release();
    }

    if (!bt.radio) {
        IOService *radio = new IOService;
        if (radio && radio->init()) {
            radio->setName("bluetooth");
            OSData *encData = OSData::withBytes(&wire, sizeof(wire));
            OSData *spdData = OSData::withBytes(&operBaud, sizeof(operBaud));
            const bool ok = encData && spdData &&
                            radio->setProperty("device_type", "bluetooth") &&
                            radio->setProperty("transport-encoding", encData) &&
                            radio->setProperty("transport-speed", spdData) &&
                            radio->setProperty("local-mac-address", bt.address, 6u);
            if (encData) encData->release();
            if (spdData) spdData->release();
            IOService *provider = IOService::getPlatform();
            if (ok && provider && radio->attach(provider)) {
                bt.radio = radio;
                radio->registerService();
            } else {
                radio->release();
            }
        } else if (radio) {
            radio->release();
        }
    }
    if (chosen) chosen->release();
    return true;
}

int voteQca6390PowerRails() {
    if (!&tb371_rpmh_write) return -ENXIO;
    struct Rail { const char *name; uint32_t mv; };
    /* Shared QCA6390 rails + BT-specific ASD rail (pm8150_l16 = ldoa16 @ 3024 mV). */
    static const Rail kRails[] = {
        {"smpa4", 1800u},
        {"smpa6", 950u},
        {"smpa5", 2040u},
        {"smpc8", 1350u},
        {"ldoc5", 1800u},
        {"ldoa16", 3024u},
    };
    int firstErr = 0;
    for (unsigned i = 0; i < sizeof(kRails) / sizeof(kRails[0]); ++i) {
        const int r0 = tb371_rpmh_write(kRails[i].name, 8u, 7u);
        const int r1 = tb371_rpmh_write(kRails[i].name, 0u, kRails[i].mv);
        const int r2 = tb371_rpmh_write(kRails[i].name, 4u, 1u);
        const int r = r0 ? r0 : (r1 ? r1 : r2);
        if (r && !firstErr) {
            firstErr = r;
            IOLog("[bluetooth] rail %s (%umV) vote rc=%d\n", kRails[i].name, kRails[i].mv, r);
        }
        IOSleep(2);
    }
    static const char *const kClocks[] = {"rfclka1", "rfclka3", "lnbclka2", "lnbclka3"};
    for (unsigned i = 0; i < 4u; ++i) {
        (void)tb371_rpmh_write(kClocks[i], 0u, 1u);
    }
    IOSleep(5);
    return firstErr;
}

int mapResources() {
    if (bt.resources) return 0;
    /* One line per step: on TB371FC the worker stopped in this function (stage 1, no log), so each call is named. */
    IOLog("[bluetooth res] map regions\n");
    if (!mapRegion(bt.gcc, TB371_BT_GCC_BASE, TB371_BT_GCC_SIZE) ||
        !mapRegion(bt.uart, TB371_BT_UART_BASE, TB371_BT_UART_SIZE) ||
        !mapRegion(bt.wrapper, TB371_BT_QUP0_WRAP_BASE, TB371_BT_QUP0_WRAP_SIZE) ||
        !mapRegion(bt.tlmm, TB371_BT_TLMM_NORTH_BASE, TB371_BT_TLMM_NORTH_SIZE) ||
        !mapRegion(bt.smmu, TB371_BT_SMMU_BASE, TB371_BT_SMMU_SIZE)) {
        IOLog("[bluetooth res] region map failed\n");
        return -ENOMEM;
    }

    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous) |
                              static_cast<IOOptionBits>(kIOMemoryMapperNone);
    IOLog("[bluetooth res] dma alloc\n");
    if (!bt.dma) {
        bt.dma = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, opts, kDmaBytes, 4096u);
    }
    if (!bt.dma) {
        IOLog("[bluetooth res] dma alloc failed\n");
        return -ENOMEM;
    }
    IOLog("[bluetooth res] dma prepare\n");
    if (bt.dma->prepare() != kIOReturnSuccess) {
        IOLog("[bluetooth res] dma prepare failed\n");
        return -ENOMEM;
    }
    IOByteCount segLen = 0;
    IOLog("[bluetooth res] dma segment\n");
    const uint64_t pa = bt.dma->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    if (!pa || segLen < kDmaBytes) {
        IOLog("[bluetooth res] dma segment pa=0x%llx len=%llu\n", static_cast<unsigned long long>(pa),
              static_cast<unsigned long long>(segLen));
        return -EIO;
    }

    const struct smmu_io io = {nullptr, srd, swr};
    IOLog("[bluetooth res] smmu plan\n");
    bt.domain = smmu_plan_bypass(&io, TB371_BT_SMMU_SID, pa, kDmaBytes);
    IOLog("[bluetooth res] smmu configure\n");
    const char *err = bt.domain.error ? bt.domain.error
                                      : smmu_configure_bypass(&io, &bt.domain, TB371_BT_SMMU_SID);
    if (err) {
        IOLog("[bluetooth dma] SID 0x%x slot=%u bank=%u err=%s\n",
              TB371_BT_SMMU_SID, bt.domain.slot, bt.domain.bank, err);
        return -EIO;
    }
    bt.dma_pa = pa;
    IOLog("[bluetooth dma] bypass SID=0x%x slot=%u bank=%u reuse=%d pa=0x%llx bytes=%u\n",
          TB371_BT_SMMU_SID, bt.domain.slot, bt.domain.bank, bt.domain.reuse,
          static_cast<unsigned long long>(pa), kDmaBytes);
    bt.resources = true;
    return 0;
}

int stopEngine() {
    irqMask(nullptr, true);
    uwr(nullptr, 0xe1cu, 0u);
    if ((urd(nullptr, 0x40u) & 0x1001u) || (urd(nullptr, 0xe40u) & 3u)) {
        uwr(nullptr, 0x604u, 2u);
        uwr(nullptr, 0x634u, 2u);
        unsigned i = 0;
        for (; i < 1000u && (urd(nullptr, 0x40u) & 0x1001u); ++i) IODelay(2);
        if (i == 1000u) return -ETIMEDOUT;
        uwr(nullptr, 0xc58u, 1u);
        uwr(nullptr, 0xd58u, 1u);
        for (i = 0; i < 1000u && (urd(nullptr, 0xe40u) & 3u); ++i) IODelay(2);
        if (i == 1000u) return -ETIMEDOUT;
    }
    uwr(nullptr, 0x618u, UINT32_MAX);
    uwr(nullptr, 0x648u, UINT32_MAX);
    uwr(nullptr, 0xc44u, UINT32_MAX);
    uwr(nullptr, 0xd44u, UINT32_MAX);
    bt.geni.state = QBT_GENI_OFF;
    bt.geni.rx_busy = false;
    bt.geni.tx_busy = false;
    return 0;
}

int prepareEngine() {
    uint8_t *bytes = static_cast<uint8_t *>(bt.dma->getBytesNoCopy());
    struct qbt_dma_buffer tx = {bytes, bt.dma_pa, QBT_GENI_TX_SIZE};
    struct qbt_dma_buffer rx[QBT_GENI_RX_COUNT];
    for (unsigned i = 0; i < QBT_GENI_RX_COUNT; ++i) {
        rx[i] = {bytes + 4096u + i * QBT_GENI_RX_SIZE,
                 bt.dma_pa + 4096u + i * QBT_GENI_RX_SIZE,
                 QBT_GENI_RX_SIZE};
    }
    const struct qbt_geni_ops ops = {
        nullptr, urd, uwr, dmaBarrier, dmaSync, nowNs, irqMask, wakeWorker, rxBytes
    };
    int e = qbt_geni_prepare(&bt.geni, &ops, &tx, rx);
    if (e) return e;
    tb371_bt_stats[14] = 5u;

    uint32_t hz = 0;
    e = setRcgRate(TB371_BT_INIT_BAUD, &hz);
    if (e) return e;
    e = qbt_geni_set_rate(&bt.geni, TB371_BT_INIT_BAUD, hz, bt.oversampling);
    if (e) return e;
    bt.baud = TB371_BT_INIT_BAUD;
    return 0;
}

/* Internal GENI loopback while BT_EN is LOW: proves DMA, SMMU SID 0x5a3, cache sync,
 * GIC INTID 639, and packing before sending a single byte to QCA6390. */
int loopbackCheck() {
    static const uint8_t pattern[16] = {
        0x01, 0x55, 0xaa, 0x00, 0xff, 0x04, 0x0e, 0x7e,
        0x81, 0x42, 0x24, 0x18, 0x10, 0x20, 0x40, 0x80
    };
    uwr(nullptr, 0x22cu, 3u); /* SE_UART_LOOPBACK_CFG: TX->RX + RTS->CTS */
    bt.loopback = true;
    bt.loop_len = 0u;
    memset(bt.loop_rx, 0, sizeof(bt.loop_rx));

    int e = qbt_geni_start(&bt.geni);
    const size_t sent = e ? 0u : qbt_geni_write(&bt.geni, pattern, sizeof(pattern));
    const uint64_t end = nowNs(nullptr) + 50000000ULL;
    while (sent && bt.loop_len < sizeof(pattern) &&
           bt.geni.state == QBT_GENI_RUN && nowNs(nullptr) < end) {
        if (!qbt_geni_service(&bt.geni)) IOSleep(1);
    }

    uint64_t first = 0;
    memcpy(&first, bt.loop_rx, bt.loop_len < 8u ? bt.loop_len : 8u);
    const bool matched = (bt.loop_len == sizeof(pattern) &&
                          memcmp(bt.loop_rx, pattern, sizeof(pattern)) == 0);
    tb371_bt_stats[31] = first;
    tb371_bt_stats[30] = bt.loop_len | (sent ? (1u << 16) : 0u) | (matched ? (1u << 17) : 0u);
    IOLog("[bluetooth] loopback sent=%u rx=%u match=%u first=0x%016llx\n",
          static_cast<unsigned>(sent), bt.loop_len, matched ? 1u : 0u,
          static_cast<unsigned long long>(first));

    e = (bt.geni.state == QBT_GENI_RUN) ? quiesceUart() : -EIO;
    bt.loopback = false;
    uwr(nullptr, 0x22cu, 0u);
    if (!matched) return -EIO;
    if (!e && bt.geni.state == QBT_GENI_STOPPED) return 0;
    e = stopEngine();
    if (e) return e;
    return prepareEngine();
}

int powerOn() {
    if (bt.powered) return 0;
    tb371_bt_stats[14] = 1u;
    int e = mapResources();
    if (e) return e;
    tb371_bt_stats[14] = 2u;
    e = voteQca6390PowerRails();
    if (e) IOLog("[bluetooth] rail vote warning rc=%d (continuing)\n", e);
    bt.powered = true;
    bt.gated = true;
    tb371_bt_stats[14] = 3u;

    /* Hold BT_EN low for 100 ms with UART lines parked as GPIO before enabling QUP6. */
    setPin(TB371_BT_GPIO_CTS, TB371_BT_PIN_PULL_DOWN);
    setPin(TB371_BT_GPIO_RTS, TB371_BT_PIN_PULL_DOWN);
    setPin(TB371_BT_GPIO_TX,  TB371_BT_PIN_PULL_UP);
    setPin(TB371_BT_GPIO_RX,  TB371_BT_PIN_PULL_UP);
    setPin(TB371_BT_GPIO_SW_CTRL, TB371_BT_PIN_PULL_DOWN);
    setPin(TB371_BT_GPIO_BT_EN, TB371_BT_BT_EN_CFG, 0);
    IOSleep(100);

    IOLog("[bluetooth] enable QUP0 wrapper and SE6 clocks\n");
    if (!enableWrapperAndS6Clocks()) {
        IOLog("[bluetooth] enable QUP0 wrapper and SE6 clocks failed\n");
        return -EIO;
    }
    bt.gated = false;

    bt.hw_ver = bt.wrapper.va[1]; /* QUPV3_HW_VERSION */
    bt.fw_rev = urd(nullptr, 0x68u); /* SE_GENI_FW_REVISION_RO */
    bt.oversampling = tb371_bt_uart_oversampling(bt.hw_ver);
    tb371_bt_stats[11] = bt.fw_rev;
    tb371_bt_stats[12] = bt.hw_ver;
    tb371_bt_stats[13] = grd(TB371_BT_GCC_VOTE);
    tb371_bt_stats[14] = 4u;
    IOLog("[bluetooth] QUP0 hw=0x%08x SE6 fwrev=0x%08x proto=%u oversamp=%u vote=0x%08x\n",
          bt.hw_ver, bt.fw_rev, (bt.fw_rev >> 8) & 0xffu, bt.oversampling, grd(TB371_BT_GCC_VOTE));

    if (((bt.fw_rev >> 8) & 0xffu) != 2u) return -ENXIO;

    e = stopEngine();
    if (e) return e;
    e = prepareEngine();
    if (e) return e;

    if (!bt.serial_irq) {
        if (!&armcpu_spi_attach) return -ENXIO;
        if (armcpu_spi_attach(TB371_BT_UART_INTID, false, serialIrq, nullptr, nullptr, nullptr) != 0) {
            return -EIO;
        }
        bt.serial_irq = true;
        irqMask(nullptr, true);
    }
    if (!bt.wake_irq && &armcpu_spi_share) {
        if (armcpu_spi_share(TB371_BT_TLMM_INTID, rxIrq, nullptr) == 0) {
            bt.wake_irq = true;
        }
    }

    if (bt.log_level >= 2u) {
        e = loopbackCheck();
        if (e) return e;
    }

    /* Release QCA6390 Bluetooth core from reset and wait 60 ms to settle. */
    setPin(TB371_BT_GPIO_BT_EN, TB371_BT_BT_EN_CFG, 1);
    IOSleep(60);

    setPin(TB371_BT_GPIO_CTS, TB371_BT_PIN_FUNC(TB371_BT_FUNC_QUP6) | TB371_BT_PIN_PULL_DOWN);
    setPin(TB371_BT_GPIO_RTS, TB371_BT_PIN_FUNC(TB371_BT_FUNC_QUP6) | TB371_BT_PIN_PULL_DOWN);
    setPin(TB371_BT_GPIO_TX,  TB371_BT_PIN_FUNC(TB371_BT_FUNC_QUP6) | TB371_BT_PIN_PULL_UP);
    disarmRxWake();

    e = qbt_geni_start(&bt.geni);
    if (e) return e;
    tb371_bt_stats[14] = 6u;

    bt.initializing = true;
    __atomic_store_n(&tb371_bt_boot_rx_len, 0u, __ATOMIC_RELEASE);
    if (bt.log_level >= 2u) {
        for (unsigned i = 0; i < 20u; ++i) {
            pump(nullptr);
            IOSleep(1);
        }
        tb371_bt_boot_state[0] = linePins();
        tb371_bt_boot_state[1] = __atomic_load_n(&tb371_bt_boot_rx_len, __ATOMIC_ACQUIRE);
    }

    e = qbt_boot(bt.core, TB371_BT_OPER_BAUD, bt.address);
    bt.initializing = false;

    if (bt.log_level >= 2u) {
        static const uint32_t regs[] = {0x40u, 0x610u, 0x640u, 0xc40u, 0xd40u, 0x800u, 0xd54u};
        tb371_bt_boot_state[2] = linePins();
        for (unsigned i = 0; i < 7u; ++i) {
            tb371_bt_boot_state[3u + i] = bt.clocked ? urd(nullptr, regs[i]) : 0u;
        }
        struct qbt_stats st;
        qbt_get_stats(bt.core, &st);
        tb371_bt_boot_state[10] = static_cast<uint32_t>(st.tlv_acks) | (static_cast<uint32_t>(st.tlv_sent) << 16);
        tb371_bt_boot_state[11] = static_cast<uint32_t>(st.hardware_errors) |
                                  (static_cast<uint32_t>(st.last_hardware_error) << 8) |
                                  (static_cast<uint32_t>(st.tlv_final_status) << 16);
    }
    return e;
}

int powerOff() {
    if (!bt.powered) return 0;
    qbt_set_service(bt.core, false);
    bt.service = false;
    int e = 0;
    if (bt.geni.state != QBT_GENI_OFF) {
        if (bt.gated) {
            const int resumed = clockVote(nullptr, true);
            if (!e) e = resumed;
        }
        if (bt.clocked) {
            const int shut = qbt_shutdown(bt.core);
            if (!e) e = shut;
        }
    }
    if (bt.clocked && bt.geni.state != QBT_GENI_OFF) {
        const int stopped = quiesceUart();
        if (!e) e = stopped;
    }
    irqMask(nullptr, true);
    disarmRxWake();
    setPin(TB371_BT_GPIO_BT_EN, TB371_BT_BT_EN_CFG, 0);
    IOSleep(100);
    const int retired = bt.clocked ? stopEngine() : 0;
    if (!e) e = retired;
    if (!retired) bt.gated = setSerialClockGate(false);
    bt.powered = false;
    __atomic_store_n(&bt.rx_wake, 0u, __ATOMIC_RELEASE);
    /* Never lower shared QCA6390 RPMh rails while Wi-Fi shares the package. */
    return e;
}

int requestPower(void *, bool enabled) {
    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&bt.power_req, &expected, enabled ? 1u : 2u,
                                     false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return EBUSY;
    }
    wakeWorker(nullptr);
    return 0;
}

void publishPowerResult(bool enabled, int error) {
    struct qbt_info info;
    qbt_get_info(bt.core, &info);
    tb371_bt_stats[17] = info.product;
    tb371_bt_stats[18] = info.soc;
    tb371_bt_stats[19] = (static_cast<uint32_t>(info.rom) << 16) | info.patch;
    strlcpy(bt.fw_label, info.firmware, sizeof(bt.fw_label));
    if (enabled && !error) tb371_bt_stats[14] = 7u;

    qbt_transport_power_result(enabled, error < 0 ? -error : error, info.firmware, info.baud);
    tb371_bt_stats[20] = static_cast<unsigned>(bt.powered) |
                         (static_cast<unsigned>(bt.gated) << 1) |
                         (static_cast<unsigned>(bt.clocked) << 2);
    tb371_bt_stats[0] = error ? 3u : (enabled ? 2u : 0u);
    tb371_bt_stats[1] = static_cast<uint64_t>(static_cast<int64_t>(error));
    IOLog("[bluetooth] power=%u result=%d baud=%u soc=0x%08x rom=0x%04x patch=0x%04x fw=%s\n",
          enabled ? 1u : 0u, error, info.baud, info.soc, info.rom, info.patch, info.firmware);
    if (error && bt.geni.error) {
        IOLog("[bluetooth uart] error=%d irq=%x/%x/%x/%x\n",
              bt.geni.error, bt.geni.fault_irq[0], bt.geni.fault_irq[1],
              bt.geni.fault_irq[2], bt.geni.fault_irq[3]);
    }
}

void btWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "tb371-bluetooth");

    const struct qbt_platform ops = {
        nullptr, btAlloc, btFree, nowNs, writeUart, uartDrained,
        setRate, uartFlow, clockVote, pump, waitUntil, nativeRx,
        btFirmwareGet, btFirmwarePut, btLog, nullptr
    };
    bt.core = qbt_create(&ops);
    if (!bt.core) {
        tb371_bt_stats[0] = 3u;
        return;
    }

    const struct qbt_transport_ops transport = {nullptr, wakeWorker, requestPower};
    if (qbt_transport_init(&transport) != 0) {
        tb371_bt_stats[0] = 3u;
        return;
    }

    /* Wait for GPU addon stage if enabled (ensures UFS + early boot settled). */
    unsigned gpuAddon = 0u;
    if (PE_parse_boot_argn("gpu-addon", &gpuAddon, sizeof(gpuAddon)) && gpuAddon && &native_gpu_addon_stage) {
        const uint64_t end = nowNs(nullptr) + 20000000000ULL;
        while (native_gpu_addon_stage < 1 && nowNs(nullptr) < end) {
            waitUntil(nullptr, nowNs(nullptr) + 20000000ULL);
        }
    }

    /* Wait for Wi-Fi probe to finish voting shared QCA6390 rails and GCC 0x52008. */
    unsigned wifi = 0u;
    PE_parse_boot_argn("tb371-wifi", &wifi, sizeof(wifi));
    if (wifi >= 2u && &tb371_wifi_stats) {
        const uint64_t end = nowNs(nullptr) + 35000000000ULL;
        while (nowNs(nullptr) < end) {
            const int32_t stage = static_cast<int32_t>(tb371_wifi_stats[0]);
            if (stage < 0 || stage >= 20) break;
            waitUntil(nullptr, nowNs(nullptr) + 50000000ULL);
        }
    } else {
        IOSleep(2000);
    }

    IOLog("[bluetooth] power on (addon stage %d, tb371-wifi=%u)\n",
          &native_gpu_addon_stage ? native_gpu_addon_stage : -1, wifi);
    int e = powerOn();
    IOLog("[bluetooth] power on returned %d\n", e);
    if (e) (void)powerOff();
    publishPowerResult(true, e);

    uint64_t health = nowNs(nullptr) + 1000000000ULL;
    uint64_t closeAt = 0ULL;
    for (;;) {
        const uint32_t cmd = __atomic_exchange_n(&bt.power_req, 0u, __ATOMIC_ACQ_REL);
        if (cmd) {
            e = (cmd == 1u) ? powerOn() : powerOff();
            if (e && cmd == 1u) (void)powerOff();
            publishPowerResult(cmd == 1u, e);
        }
        if (bt.powered) {
            pump(nullptr);
            const bool active = qbt_transport_active();
            if (active != bt.service) {
                qbt_set_service(bt.core, active);
                bt.service = active;
                closeAt = active ? 0ULL : (nowNs(nullptr) + 500000000ULL);
            }
            uint8_t tx[2048];
            size_t room = qbt_transmit_capacity(bt.core);
            if (room > sizeof(tx)) room = sizeof(tx);
            if (room) {
                const uint32_t n = qbt_transport_tx_take(tx, static_cast<uint32_t>(room));
                if (n && qbt_transmit(bt.core, tx, n)) e = -EIO;
            }
            qbt_step(bt.core);
            struct qbt_info info;
            qbt_get_info(bt.core, &info);
            if (info.state == 3u || bt.geni.state == QBT_GENI_FAILED ||
                (closeAt && nowNs(nullptr) >= closeAt)) {
                const int err = (info.state == 3u) ? info.error : bt.geni.error;
                (void)powerOff();
                publishPowerResult(false, err);
                closeAt = 0ULL;
            }
        }

        const uint64_t t = nowNs(nullptr);
        if (t >= health) {
            struct qbt_stats st;
            qbt_get_stats(bt.core, &st);
            tb371_bt_stats[2] = bt.baud;
            tb371_bt_stats[3] = st.tx_bytes;
            tb371_bt_stats[4] = st.rx_bytes;
            tb371_bt_stats[5] = bt.geni.stats.interrupts;
            tb371_bt_stats[6] = st.timeouts;
            tb371_bt_stats[7] = st.clock_sleeps;
            tb371_bt_stats[8] = bt.domain.slot;
            tb371_bt_stats[9] = bt.domain.bank;
            tb371_bt_stats[15] = bt.geni.stats.line_errors;
            tb371_bt_stats[16] = bt.geni.stats.dma_errors;
            tb371_bt_stats[20] = static_cast<unsigned>(bt.powered) |
                                 (static_cast<unsigned>(bt.gated) << 1) |
                                 (static_cast<unsigned>(bt.clocked) << 2);
            for (unsigned i = 0; i < 4u; ++i) tb371_bt_stats[22u + i] = bt.geni.fault_irq[i];
            tb371_bt_stats[26] = st.malformed;
            tb371_bt_stats[27] = st.unmatched_events;
            tb371_bt_stats[28] = bt.geni.stats.rx_dma;
            tb371_bt_stats[29] = bt.geni.stats.tx_dma;
            tb371_bt_ibs[0] = st.wake_ind;
            tb371_bt_ibs[1] = st.wake_ack;
            tb371_bt_ibs[2] = st.sleep_ind;
            tb371_bt_ibs[3] = st.clock_reverts;
            tb371_bt_ibs[4] = st.tx_refused;
            tb371_bt_ibs[6] = bt.geni.stats.cancel_timeouts;
            tb371_bt_disc[0] = st.discovery.inquiry_results;
            tb371_bt_disc[1] = st.discovery.le_reports;
            tb371_bt_disc[2] = st.discovery.le_extended_reports;
            health = t + 1000000000ULL;
        }

        uint64_t deadline = bt.powered ? qbt_deadline(bt.core) : UINT64_MAX;
        const uint64_t geniDl = (bt.powered && !bt.gated) ? qbt_geni_deadline(&bt.geni) : UINT64_MAX;
        if (geniDl < deadline) deadline = geniDl;
        if (health < deadline) deadline = health;
        if (closeAt && closeAt < deadline) deadline = closeAt;
        if (!deadline) {
            thread_yield_to_preemption();
            continue;
        }
        waitUntil(nullptr, deadline);
    }
}

int btProcessSeen(struct proc *p, void *arg) {
    static const char *const kNames[2] = {"bluetoothd", "BlueTool"};
    const char *name = proc_best_name(p);
    int *found = static_cast<int *>(arg);
    for (unsigned i = 0; name && i < 2u; ++i) {
        if (strcmp(name, kNames[i]) == 0) {
            found[i] = proc_pid(p);
        }
    }
    return 0;
}

void btProcessWatch(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "tb371-bt-procs");
    for (;;) {
        int found[2] = {0, 0};
        proc_iterate(1u | 4u, btProcessSeen, found, nullptr, nullptr);
        for (unsigned i = 0; i < 2u; ++i) {
            const uint32_t pid = found[i] > 0 ? static_cast<uint32_t>(found[i]) : 0u;
            if (pid && pid != tb371_bt_procs[i * 2u]) {
                tb371_bt_procs[i * 2u + 1u] = tb371_bt_procs[i * 2u + 1u] + 1u;
            }
            tb371_bt_procs[i * 2u] = pid;
        }
        IOSleep(2000);
    }
}

} // namespace

extern "C" void tb371fc_bt_probe(void) {
    unsigned enabled = 0u;
    if (!PE_parse_boot_argn("tb371-bt", &enabled, sizeof(enabled)) || !enabled) return;
    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&bt.started, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return;
    }
    tb371_bt_stats[0] = 1u;
    (void)deriveAndPublishAddress();
    PE_parse_boot_argn("tb371-bt-log", &bt.log_level, sizeof(bt.log_level));
    PE_parse_boot_argn("tb371-bt-noibs", &bt.no_ibs, sizeof(bt.no_ibs));

    thread_t thread = nullptr;
    if (kernel_thread_start(btWorker, nullptr, &thread) == KERN_SUCCESS && thread) {
        thread_deallocate(thread);
    } else {
        tb371_bt_stats[0] = 3u;
    }
    if (bt.log_level >= 2u && kernel_thread_start(btProcessWatch, nullptr, &thread) == KERN_SUCCESS && thread) {
        thread_deallocate(thread);
    }
}

extern "C" void tb371fc_bt_snapshot(char *out, size_t cap) {
    if (!out || cap < 64u) return;
    const uint32_t lb = static_cast<uint32_t>(tb371_bt_stats[30]);
    const int n = snprintf(
        out, cap,
        "BT: state=%llu err=%lld stage=%llu pwr=%llu baud=%u rcg=%u oversamp=%u hw=0x%x fwrev=0x%x dfs=0x%x "
        "soc=0x%08llx prod=0x%llx rom=0x%04llx patch=0x%04llx fw=%s "
        "mac=%02x:%02x:%02x:%02x:%02x:%02x "
        "smmu=s%llu/b%llu pa=0x%llx "
        "lb=%u/sent=%u/ok=%u "
        "tx=%llu rx=%llu irq=%llu rxdma=%llu txdma=%llu to=%llu line=%llu dmaerr=%llu "
        "tlv=%u/%u st=0x%x pins=0x%x->0x%x "
        "ibs=w%llu/a%llu/s%llu/slp=%llu/wk=%llu "
        "sk=%u/%u/%u/%u procs=btd:%u/%u,bt:%u/%u disc=%u/%u/%u",
        static_cast<unsigned long long>(tb371_bt_stats[0]),
        static_cast<long long>(static_cast<int64_t>(tb371_bt_stats[1])),
        static_cast<unsigned long long>(tb371_bt_stats[14]),
        static_cast<unsigned long long>(tb371_bt_stats[20]),
        bt.baud, bt.rcg_hz, bt.oversampling, bt.hw_ver, bt.fw_rev, bt.dfs_ctrl,
        static_cast<unsigned long long>(tb371_bt_stats[18]),
        static_cast<unsigned long long>(tb371_bt_stats[17]),
        static_cast<unsigned long long>(tb371_bt_stats[19] >> 16),
        static_cast<unsigned long long>(tb371_bt_stats[19] & 0xffffu),
        bt.fw_label[0] ? bt.fw_label : "(none)",
        bt.address[0], bt.address[1], bt.address[2], bt.address[3], bt.address[4], bt.address[5],
        static_cast<unsigned long long>(tb371_bt_stats[8]),
        static_cast<unsigned long long>(tb371_bt_stats[9]),
        static_cast<unsigned long long>(bt.dma_pa),
        lb & 0xffffu, (lb >> 16) & 1u, (lb >> 17) & 1u,
        static_cast<unsigned long long>(tb371_bt_stats[3]),
        static_cast<unsigned long long>(tb371_bt_stats[4]),
        static_cast<unsigned long long>(tb371_bt_stats[5]),
        static_cast<unsigned long long>(tb371_bt_stats[28]),
        static_cast<unsigned long long>(tb371_bt_stats[29]),
        static_cast<unsigned long long>(tb371_bt_stats[6]),
        static_cast<unsigned long long>(tb371_bt_stats[15]),
        static_cast<unsigned long long>(tb371_bt_stats[16]),
        tb371_bt_boot_state[10] >> 16, tb371_bt_boot_state[10] & 0xffffu,
        tb371_bt_boot_state[11], tb371_bt_boot_state[0], tb371_bt_boot_state[2],
        static_cast<unsigned long long>(tb371_bt_ibs[0]),
        static_cast<unsigned long long>(tb371_bt_ibs[1]),
        static_cast<unsigned long long>(tb371_bt_ibs[2]),
        static_cast<unsigned long long>(tb371_bt_stats[7]),
        static_cast<unsigned long long>(tb371_bt_ibs[7]),
        qbt_transport_activity[0], qbt_transport_activity[1],
        qbt_transport_activity[2], qbt_transport_activity[3],
        tb371_bt_procs[0], tb371_bt_procs[1],
        tb371_bt_procs[2], tb371_bt_procs[3],
        tb371_bt_disc[0], tb371_bt_disc[1], tb371_bt_disc[2]);
    if (n > 0 && static_cast<size_t>(n) + 16u < cap) {
        const uint32_t rxLen = __atomic_load_n(&tb371_bt_boot_rx_len, __ATOMIC_ACQUIRE);
        if (rxLen > 0u) {
            size_t pos = static_cast<size_t>(n);
            const unsigned show = rxLen < 24u ? rxLen : 24u;
            pos += static_cast<size_t>(snprintf(out + pos, cap - pos, " bootrx(%u)=", rxLen));
            for (unsigned i = 0; i < show && pos + 3u < cap; ++i) {
                pos += static_cast<size_t>(snprintf(out + pos, cap - pos, "%02x", tb371_bt_boot_rx[i]));
            }
        }
    }
}
