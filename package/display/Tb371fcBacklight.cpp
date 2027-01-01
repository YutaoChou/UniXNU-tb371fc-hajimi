// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB371FC (SM8250 / NT36532 dual-DSI LCD) CoreBrightness backlight provider for
// iPadOS 17.7.11 (21H461, arm64).
//
// The stock firmware drives this panel's backlight power through four TLMM GPIOs
// (tb371fc-stock.dts pmx_sde_bl: gpio 33, 54, 77, 78, function "gpio",
// drive-strength 2, bias-pull-down; sde_bl_active = output-high, sde_bl_suspend =
// output-low; gpio 54 is the shared HWEN of the two KTZ8866 backlight chips the
// community dts describes). Stage one reproduces exactly that: the service level
// maps 0 to GPIOs low (display really goes dark at lock) and anything above 0 to
// GPIOs high (wake). Per-level brightness over the KTZ8866 I2C (0x11 on i2c5/i2c11)
// needs the vendor clock table for those serial engines and stays a follow-up.
//
// Boot-arg tb371-backlight=<mode> (also accepts backlight=1 for upstream parity):
//   0 (default) disabled
//   1           enabled, GPIO power control
// Optional kill-switch: backlight-control=0 skips AppleARMBacklight impersonation
// (keeps the service diagnostic-only without engaging libEDR).
//
// The AppleARMBacklight impersonation, the IODisplayParameters.brightness shape and
// the non-blocking {brightness, FadePeriod} handoff are ported verbatim from
// upstream TB-J716F's J716fBacklight.cpp (hardware-verified on 21H461); only the
// hardware backend differs.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <kern/clock.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
void j716f_backlight_static_init(void) __asm__("__GLOBAL__sub_I_Tb371fcBacklight.cpp");
int tb371fc_ktz8866_set(unsigned level);

// Telemetry array:
//   [0] stage (1 mapped, 2 pins configured, 3 published diag, 4 published as AppleARMBacklight, <0 failure)
//   [1] CoreBrightness setProperties requests
//   [2] last level applied to hardware (0 or 1024-scale)
//   [3] successful GPIO write count
//   [4] failed GPIO write count
//   [5] last error code
//  [12] last requested goal
//  [13] last requested fade ms
//  [14] live override calls
//  [15] impersonated flag (0/1)
volatile int32_t j716f_backlight_stats[16] = {};
}

namespace {

constexpr uint32_t kMaxLevel = 1024u;
constexpr uint32_t kDefaultLevel = kMaxLevel;

// TLMM (0x0F000000), the register formula the SmartPA driver verified on this
// hardware: ctl = tile + gpio * 0x1000, output state at ctl + 4.
constexpr uint64_t kTlmmBase = 0x0f000000ULL;
constexpr uint32_t kTlmmSize = 0x01000000u;
constexpr uint32_t kTileSouth = 0x00500000u;
constexpr uint32_t kTileNorth = 0x00900000u;
constexpr uint32_t kGpioStride = 0x00001000u;

constexpr uint32_t kPinPullBits = 0x003u;
constexpr uint32_t kPinMuxBits = 0x03cu;
constexpr uint32_t kPinDriveBits = 0x1c0u;
constexpr uint32_t kPinOutputEnable = 1u << 9;
constexpr uint32_t kPinOutBit = 1u << 1;
constexpr uint32_t kPinPullDown = 1u;  // bias-pull-down per pmx_sde_bl

struct BacklightPin {
    uint32_t tile;
    uint32_t gpio;
};
// pmx_sde_bl "gpio33", "gpio54" (SOUTH tile per pinctrl-sm8250.c) and "gpio77",
// "gpio78" (NORTH tile); gpio 54 is the KTZ8866 shared HWEN.
constexpr BacklightPin kPins[4] = {
    {kTileSouth, 33u}, {kTileSouth, 54u}, {kTileNorth, 77u}, {kTileNorth, 78u},
};

IOMemoryMap *gTlmmMap = nullptr;
volatile uint32_t *gTlmmVa = nullptr;
volatile uint64_t gRequest = 0ULL;
IOTimerEventSource *volatile gRequestTimer = nullptr;
char gBlTrace[16][128] = {};
volatile uint32_t gBlTraceCount = 0u;

uint32_t pinCtl(const BacklightPin &pin) { return pin.tile + pin.gpio * kGpioStride; }

void failStage(int stage, int err) {
    j716f_backlight_stats[5] = err;
    j716f_backlight_stats[0] = -stage;
}

// The four power GPIOs as outputs at the stock active level (high): no visible
// change while the bootloader's backlight is already on, and the pins are ours
// from here on. Mux stays "gpio" (function 0), drive 2 mA, pull-down as stock.
bool configurePowerPins() {
    if (!gTlmmVa) return false;
    for (const BacklightPin &pin : kPins) {
        const uint32_t ctl = pinCtl(pin);
        gTlmmVa[ctl / 4u] = (gTlmmVa[ctl / 4u] & ~(kPinMuxBits | kPinDriveBits | kPinPullBits)) |
                             kPinPullDown | kPinOutputEnable;
        __asm__ volatile("dsb sy" ::: "memory");
        gTlmmVa[(ctl + 4u) / 4u] = kPinOutBit;
        __asm__ volatile("dsb sy" ::: "memory");
    }
    return true;
}

}  // namespace

class Tb371fcBacklight : public IOService {
    OSDeclareDefaultStructors(Tb371fcBacklight)

    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *requestTimer = nullptr;
    uint32_t level = kDefaultLevel;

    static inline const OSMetaClass *gAppleClass = nullptr;
    static const OSMetaClass *appleMetaClass(const OSMetaClassBase *) { return gAppleClass; }

    bool applyHardware(uint32_t value) {
        if (!gTlmmVa) return false;
        // Keep the four power pins high (HWEN on) and drive brightness through the dual KTZ8866 chips: level 0 maps to
        // brightness 0 and clears BL_EN bit 6 (the panel goes dark at lock), >0 restores it. The GPIO low path from
        // stage one would cut HWEN and leave the KTZ8866 I2C unreachable.
        const uint32_t ktzLevel = (value * 1023u) / kMaxLevel;
        const int rc = tb371fc_ktz8866_set(ktzLevel);
        j716f_backlight_stats[2] = static_cast<int32_t>(value);
        if (rc == 0) {
            j716f_backlight_stats[3] = j716f_backlight_stats[3] + 1;
            j716f_backlight_stats[5] = 0;
            return true;
        }
        j716f_backlight_stats[4] = j716f_backlight_stats[4] + 1;
        j716f_backlight_stats[5] = rc;
        return false;
    }

    void publishLevel(uint32_t value) {
        // iPadOS 17.7.11 CoreBrightness reads IODisplayParameters.brightness {min, max, value}
        // and sends {brightness, FadePeriod (16.16 s)} via setProperties. Do NOT publish
        // iPadOS 27 nits/calibration tables on iPadOS 17 (port verbatim from upstream
        // TB-J716F, which verified this shape against CoreBrightness on 21H461).
        OSDictionary *brightness = OSDictionary::withCapacity(3);
        OSDictionary *parameters = OSDictionary::withCapacity(1);
        OSNumber *min = OSNumber::withNumber(0ULL, 32);
        OSNumber *max = OSNumber::withNumber(kMaxLevel, 32);
        OSNumber *current = OSNumber::withNumber(value, 32);
        if (brightness && parameters && min && max && current) {
            brightness->setObject("min", min);
            brightness->setObject("max", max);
            brightness->setObject("value", current);
            parameters->setObject("brightness", brightness);
            setProperty("IODisplayParameters", parameters);
        }
        OSSafeReleaseNULL(min);
        OSSafeReleaseNULL(max);
        OSSafeReleaseNULL(current);
        OSSafeReleaseNULL(brightness);
        OSSafeReleaseNULL(parameters);
    }

    // Impersonate AppleARMBacklight (slot 7 getMetaClass on arm64 iPadOS 17.7.11)
    // so CoreBrightness's CBDisplayContaineriOS recognizes the built-in display
    // backlight and starts com.apple.libEDR.Notification cleanly.
    // IOService has 168 vtable slots on arm64; Tb371fcBacklight adds no new
    // virtual methods, so copying 176 slots covers the full vtable safely.
    bool impersonate() {
        enum { kSlots = 176, kGetMetaClass = 7 };
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleClass) return false;
        uintptr_t *copy = static_cast<uintptr_t *>(IOMalloc(kSlots * sizeof(uintptr_t)));
        if (!copy) return false;
        memcpy(copy, *reinterpret_cast<uintptr_t **>(this), kSlots * sizeof(uintptr_t));
        copy[kGetMetaClass] = reinterpret_cast<uintptr_t>(&appleMetaClass);
        __asm__ volatile("dmb ish" ::: "memory");
        *reinterpret_cast<uintptr_t **>(this) = copy;
        return true;
    }

    static void requestFired(OSObject *owner, IOTimerEventSource *) {
        Tb371fcBacklight *self = static_cast<Tb371fcBacklight *>(owner);
        if (!self) return;
        const uint64_t req = __atomic_exchange_n(&gRequest, 0ULL, __ATOMIC_ACQUIRE);
        if (req >> 63) {
            const uint32_t goal = static_cast<uint32_t>((req >> 16) & 0xFFFFu);
            (void)self->applyHardware(goal);
            self->level = goal;
        }
    }

public:
    bool startBacklight() {
        loop = IOWorkLoop::workLoop();
        requestTimer = IOTimerEventSource::timerEventSource(this, &Tb371fcBacklight::requestFired);
        if (!loop || !requestTimer) return false;
        if (loop->addEventSource(requestTimer)) return false;

        __atomic_store_n(&gRequestTimer, requestTimer, __ATOMIC_RELEASE);

        uint32_t control = 1u;
        PE_parse_boot_argn("backlight-control", &control, sizeof(control));
        const bool impersonated = (control == 1u) && impersonate();
        if (impersonated) {
            // Only publish backlight-control=true when AppleARMBacklight conformance holds;
            // publishing it without conformance blocks IOMFBServer on libEDR (sheng int-236).
            setProperty("NativeSandboxGrantProcess", "backboardd");
            setProperty("backlight-control", true);
        }
        j716f_backlight_stats[15] = impersonated ? 1 : 0;

        publishLevel(level);
        (void)applyHardware(level);
        registerService();
        j716f_backlight_stats[0] = impersonated ? 4 : 3;
        return true;
    }

    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (!dict) return kIOReturnBadArgument;

        const uint32_t seq = __atomic_fetch_add(&gBlTraceCount, 1u, __ATOMIC_RELAXED);
        if (seq < 16u) {
            uint64_t ns = 0;
            absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
            char *line = gBlTrace[seq];
            size_t pos = 0;
            int n = snprintf(line, sizeof(gBlTrace[seq]), "t=%llums",
                             static_cast<unsigned long long>(ns / 1000000ULL));
            if (n > 0) pos = static_cast<size_t>(n);
            OSCollectionIterator *it = OSCollectionIterator::withCollection(dict);
            if (it) {
                while (const OSSymbol *k = OSDynamicCast(OSSymbol, it->getNextObject())) {
                    const OSObject *v = dict->getObject(k);
                    if (const OSNumber *num = OSDynamicCast(OSNumber, v)) {
                        n = snprintf(line + pos, sizeof(gBlTrace[seq]) - pos, " %s=%llu",
                                     k->getCStringNoCopy(),
                                     static_cast<unsigned long long>(num->unsigned64BitValue()));
                    } else if (const OSBoolean *b = OSDynamicCast(OSBoolean, v)) {
                        n = snprintf(line + pos, sizeof(gBlTrace[seq]) - pos, " %s=%s",
                                     k->getCStringNoCopy(), b->isTrue() ? "true" : "false");
                    } else {
                        n = snprintf(line + pos, sizeof(gBlTrace[seq]) - pos, " %s=<%s>",
                                     k->getCStringNoCopy(),
                                     v && v->getMetaClass() ? v->getMetaClass()->getClassName() : "?");
                    }
                    if (n > 0) pos = (pos + static_cast<size_t>(n) < sizeof(gBlTrace[seq]))
                                         ? (pos + static_cast<size_t>(n))
                                         : (sizeof(gBlTrace[seq]) - 1u);
                }
                it->release();
            }
            IOLog("[TB371FC bl] prop#%u %s\n", seq, line);
        }

        // CoreBrightness drives brightness exclusively via {brightness, FadePeriod}; it also
        // emits a dummy brightness-nits=0 sidecar write at startup (upstream int-236 analysis):
        // ignore anything without a "brightness" key so the panel never blanks at boot.
        if (OSNumber *brightness = OSDynamicCast(OSNumber, dict->getObject("brightness"))) {
            uint32_t goal = brightness->unsigned32BitValue();
            if (goal > kMaxLevel) goal = kMaxLevel;
            j716f_backlight_stats[1] = j716f_backlight_stats[1] + 1;
            j716f_backlight_stats[12] = static_cast<int32_t>(goal);

            // Non-blocking handoff to the work loop (never runAction here: backboardd
            // calls setProperties and must not wait on its own queue).
            __atomic_store_n(&gRequest, (1ULL << 63) | (static_cast<uint64_t>(goal) << 16),
                             __ATOMIC_RELEASE);
            requestTimer->setTimeoutUS(1);
            publishLevel(goal);
        }
        return kIOReturnSuccess;
    }
};

OSDefineMetaClassAndStructors(Tb371fcBacklight, IOService)

extern "C" int j716f_backlight_set_override(uint32_t level, int /*unused on this panel*/) {
    if (!gTlmmVa || j716f_backlight_stats[0] < 3) return -1;
    const uint32_t clamped = level > kMaxLevel ? kMaxLevel : level;
    j716f_backlight_stats[12] = static_cast<int32_t>(clamped);
    j716f_backlight_stats[14] = j716f_backlight_stats[14] + 1;
    __atomic_store_n(&gRequest, (1ULL << 63) | (1ULL << 62) | (static_cast<uint64_t>(clamped) << 16),
                     __ATOMIC_RELEASE);
    IOTimerEventSource *timer = __atomic_load_n(&gRequestTimer, __ATOMIC_ACQUIRE);
    if (!timer) return -2;
    timer->setTimeoutUS(1);
    return 0;
}

extern "C" void j716f_backlight_snapshot(char *out, size_t cap) {
    if (!out || cap == 0u) return;
    int n = snprintf(out, cap,
             "[usb] BACKLIGHT: stg=%d imp=%d lvl=%d goal=%d req=%d ok=%d err=%d last=%d ovr=%d\r\n",
             j716f_backlight_stats[0], j716f_backlight_stats[15], j716f_backlight_stats[2],
             j716f_backlight_stats[12], j716f_backlight_stats[1], j716f_backlight_stats[3],
             j716f_backlight_stats[4], j716f_backlight_stats[5], j716f_backlight_stats[14]);
    size_t pos = (n > 0 && static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : 0;
    const uint32_t total = __atomic_load_n(&gBlTraceCount, __ATOMIC_ACQUIRE);
    const uint32_t shown = total < 16u ? total : 16u;
    for (uint32_t i = 0; i < shown && pos + 4u < cap; ++i) {
        n = snprintf(out + pos, cap - pos, "[usb] BL_PROP[%u]: %s\r\n", i, gBlTrace[i]);
        if (n > 0) pos = (pos + static_cast<size_t>(n) < cap) ? (pos + static_cast<size_t>(n)) : (cap - 1u);
    }
}

extern "C" void j716f_backlight_probe(void) {
    static int started = 0;
    unsigned mode = 0u;
    if (!PE_parse_boot_argn("tb371-backlight", &mode, sizeof(mode)) || mode == 0u) {
        unsigned compat = 0u;
        if (!PE_parse_boot_argn("backlight", &compat, sizeof(compat)) || compat == 0u) {
            return;
        }
        mode = compat;
    }
    if (mode > 1u) return;
    if (__atomic_exchange_n(&started, 1, __ATOMIC_ACQ_REL)) return;

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        failStage(5, -12);
        return;
    }
    j716f_backlight_static_init();
    const OSReturn metaRc = OSMetaClass::postModLoad(handle);
    if (metaRc != kOSReturnSuccess) {
        failStage(5, static_cast<int>(metaRc));
        return;
    }

    IODeviceMemory *mem = IODeviceMemory::withRange(kTlmmBase, kTlmmSize);
    gTlmmMap = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    gTlmmVa = gTlmmMap ? reinterpret_cast<volatile uint32_t *>(gTlmmMap->getVirtualAddress()) : nullptr;
    if (!gTlmmVa) {
        failStage(1, -12);
        return;
    }
    j716f_backlight_stats[0] = 1;

    if (!configurePowerPins()) {
        failStage(2, -5);
        return;
    }
    j716f_backlight_stats[0] = 2;

    Tb371fcBacklight *bl = OSTypeAlloc(Tb371fcBacklight);
    if (!bl || !bl->init() || !bl->attach(IOService::getPlatform()) || !bl->startBacklight()) {
        if (bl) bl->release();
        failStage(3, -19);
        IOLog("[TB371FC bl] service start failed\n");
        return;
    }
    bl->release();
    IOLog("[TB371FC bl] published stg=%d imp=%d pins=%u,%u,%u,%u\n",
          j716f_backlight_stats[0], j716f_backlight_stats[15],
          kPins[0].gpio, kPins[1].gpio, kPins[2].gpio, kPins[3].gpio);
}
