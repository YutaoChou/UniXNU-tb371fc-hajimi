// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB371FC SM8250 APR audio playback ladder, PRI_TDM_RX_0 (0x9000) 4-slot 32-bit 48 kHz backend,
// LPASS SMMU (0x1801) bypass, CoreAudio HAL shared ring service (ShengAudio), and on-demand test tone.
// Opt-in via tb371-audio=1 (passive) or tb371-audio=2 (initiator), requiring tb371-adsp=2.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <libkern/OSKextLib.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <kern/clock.h>
extern "C" {
#include "ShengAdsp.h"
#include "ShengApr.h"
#include "J716fSmmuBypass.h"
}
#include "ShengAudioAbi.h"

extern "C" void native_audio_service_static_init(void) __asm__("__GLOBAL__sub_I_ShengAudioService.cpp");
extern "C" void sheng_audio_service_start(void);
extern "C" {
extern volatile int32_t native_audio_service[8];
extern volatile uint64_t native_audio_clock[4];
extern volatile int32_t native_adsp_stats[16];
extern volatile int32_t native_adsp_audio[14];
extern volatile int32_t native_adsp_glink[32];
}

extern "C" ShengAdspChannel *sheng_adsp_channel(const char *, uint32_t, uint32_t, int, const ShengAdspClient *, void *) __attribute__((weak_import));
extern "C" int sheng_adsp_send(ShengAdspChannel *, const void *, uint32_t) __attribute__((weak_import));
extern "C" uint32_t tb371fc_smartpa_play(void);
extern kmod_info_t g_kernel_kmod_info;

extern "C" {
volatile int32_t native_audio_stats[16];
volatile int32_t native_audio_detail[8];
volatile uint64_t native_audio_requests[17];
}

namespace {
constexpr uint64_t kAppsSmmuBase = 0x15000000ULL;
constexpr uint32_t kAppsSmmuSize = 0x00100000u;
constexpr uint64_t kTlmmBase     = 0x0f000000ULL;
constexpr uint32_t kPinHigh      = 1u << 1;

constexpr uint32_t kAnswerMs = 1000u, kRetryMs = 100u, kTries = 3u;
constexpr uint32_t kRing = 8u, kMessage = APR_MAX_PACKET;
constexpr uint32_t kIntentSize = 0x200u, kIntentCount = 20u;

// TB371FC speaker backend: PRI_TDM_RX_0 (0x9000), 4 slots x 32-bit at 6144000 Hz (48 kHz),
// feeding 4x TFA9894 amps (slot 0 pri_l, slot 1 pri_r, slot 2 sec_l, slot 3 sec_r).
constexpr uint16_t kTdmPort = AFE_PORT_ID_PRIMARY_TDM_RX;
constexpr uint32_t kRate = 48000u, kBits = 16u, kChannels = 4u;
constexpr uint32_t kClockHz = AFE_TDM_CLK_HZ;
constexpr uint32_t kPeriodFrames = 1024u;
constexpr uint32_t kRegionBytes = kPeriodFrames * kChannels * (kBits / 8u);  // 8192 B
constexpr uint32_t kRegions = 4u;
constexpr uint8_t kSession = 1u, kStream = ASM_STREAM_ID_1;

// LPASS audio ION SMMU stream id (tb371fc-stock.dts: iommus = <&apps_smmu 0x1801 0x0>, smmu-sid-mask = 0xf).
constexpr uint16_t kLpassSid = 0x1801u;
constexpr uint64_t kSidTag = (uint64_t)(kLpassSid & 0xfu) << 32;

constexpr uint32_t kRingFrames = SHENG_AUDIO_RING_FRAMES;
constexpr uint32_t kAbiOutChannels = SHENG_AUDIO_OUT_CHANNELS;
constexpr uint64_t kRingLagFrames = 30ULL * SHENG_AUDIO_PERIOD_FRAMES;

enum {
    StStarted = 1, StChannel = 2, StUp = 3, StVersion = 4, StCore = 5, StPads = 6, StClock = 7,
    StTdm = 8, StSlots = 9, StPort = 10, StCopp = 11, StMatrix = 12, StOpen = 13, StMapped = 14,
    StFormat = 15, StRun = 16, StPlaying = 17, StVolume = 18,
};

// 109-sample quarter-precision ~440.37 Hz sine wave lookup table at 48 kHz (amplitude ~6000/32767, crisp & safe).
constexpr unsigned kToneTableLen = 109u;
static const int16_t kSine440[kToneTableLen] = {
       0,   346,   690,  1033,  1372,  1706,  2035,  2357,  2671,  2976,
    3271,  3556,  3829,  4089,  4335,  4567,  4784,  4985,  5169,  5336,
    5486,  5617,  5729,  5823,  5897,  5952,  5987,  6000,  5996,  5971,
    5926,  5862,  5778,  5675,  5553,  5413,  5255,  5079,  4886,  4677,
    4453,  4214,  3961,  3694,  3415,  3125,  2825,  2515,  2197,  1872,
    1540,  1203,   862,   519,   173,  -173,  -519,  -862, -1203, -1540,
   -1872, -2197, -2515, -2825, -3125, -3415, -3694, -3961, -4214, -4453,
   -4677, -4886, -5079, -5255, -5413, -5553, -5675, -5778, -5862, -5926,
   -5971, -5996, -6000, -5987, -5952, -5897, -5823, -5729, -5617, -5486,
   -5336, -5169, -4985, -4784, -4567, -4335, -4089, -3829, -3556, -3271,
   -2976, -2671, -2357, -2035, -1706, -1372, -1033,  -690,  -346,
};

struct Audio {
    IOWorkLoop *loop;
    IOTimerEventSource *answer, *retry, *pace;
    IOInterruptEventSource *inbox;
    IOSimpleLock *ringLock;
    struct {
        uint32_t length;
        uint8_t data[kMessage];
    } ring[kRing];
    uint32_t ringHead, ringCount;
    volatile uint32_t up, changed;
    bool wasUp;
    uint64_t upAt;
    unsigned level;
    AprPending pending;
    ShengAdspChannel *channel;
    int step;
    uint32_t token;
    uint32_t tries;
    IOBufferMemoryDescriptor *pcm;
    uint8_t *pcmVa;
    uint64_t pcmPa;
    uint32_t memHandle;
    uint64_t playAt;
    uint32_t doneErr;
    uint16_t coppId;
    uint32_t busyMask;
    uint32_t filled, completed;
    uint32_t afeApi, admApi, asmApi;
    uint16_t volumeQ13;
    IOBufferMemoryDescriptor *control, *outRing, *inRing;
    ShengAudioControl *ctl;
    int16_t *out;
    volatile uint32_t serving;
    volatile uint32_t want;
    uint64_t issued;
    int64_t ringBase;
    uint64_t ringGap;
    uint32_t resync, resyncRow;
    uint32_t volumeMilli, volumeSets;
    uint32_t late, holes;
    uint32_t lastRow;
    uint32_t unknownSeen;
    uint32_t traceSeen;
    uint32_t badTally[4];
    uint32_t badSeen;
    volatile uint32_t toneFramesLeft;
    uint32_t tonePhase;
};
Audio gAudio;

// Safe zero-fill for kIOMapWriteCombineCache PCM DMA buffer (never emits `dc zva` on Kryo 585).
void wcZeroBytes(volatile uint8_t *dst, size_t bytes) {
    while (bytes && (reinterpret_cast<uintptr_t>(dst) & 7u)) {
        *dst++ = 0u;
        --bytes;
    }
    volatile uint64_t *p = reinterpret_cast<volatile uint64_t *>(dst);
    while (bytes >= 8u) {
        *p++ = 0ULL;
        bytes -= 8u;
    }
    dst = reinterpret_cast<volatile uint8_t *>(p);
    while (bytes--) *dst++ = 0u;
}

void cleanToPoc(const void *start, size_t length) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4) << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1);
         a < reinterpret_cast<uintptr_t>(start) + length; a += line)
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

void bump(int index) { native_audio_stats[index] = native_audio_stats[index] + 1; }
void bumpDetail(int index) { native_audio_detail[index] = native_audio_detail[index] + 1; }

uint32_t headWord(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
void noteBad(int code, const uint8_t *data, uint32_t length) {
    if (code > AprShort || code < AprBadSize) return;
    const unsigned i = (unsigned)(-code - 1);
    gAudio.badTally[i] = gAudio.badTally[i] + 1u;
    if (gAudio.badSeen & (1u << i)) return;
    gAudio.badSeen |= 1u << i;
    IOLog("[apr] bad=%d len=%u n=%u h=%x:%x:%x:%x:%x\n", code, length, gAudio.badTally[i],
            length >= 4u ? headWord(data) : 0u, length >= 8u ? headWord(data + 4) : 0u,
            length >= 12u ? headWord(data + 8) : 0u, length >= 16u ? headWord(data + 12) : 0u,
            length >= 20u ? headWord(data + 16) : 0u);
}

uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

void record() {
    native_audio_stats[1] = (int32_t)gAudio.pending.sent;
    native_audio_stats[2] = (int32_t)gAudio.pending.answers;
    native_audio_stats[3] = (int32_t)gAudio.pending.last_status;
    native_audio_stats[4] = (int32_t)gAudio.pending.errors;
    native_audio_stats[5] = (int32_t)gAudio.pending.timeouts;
    native_audio_stats[6] = (int32_t)gAudio.pending.unmatched;
    native_audio_stats[10] = (int32_t)gAudio.pending.last_opcode;
    native_audio_stats[14] = (int32_t)gAudio.completed;
    native_audio_stats[15] = (int32_t)gAudio.memHandle;
    if (gAudio.ctl) gAudio.ctl->out_frames = gAudio.completed * kPeriodFrames;
}

void reached(int step) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - gAudio.upAt, &ns);
    native_audio_stats[7] = (int32_t)(ns / 1000000ULL);
    if (native_audio_stats[0] != step)
        IOLog("[apr] step=%d ms=%d status=%d op=%x\n", step, native_audio_stats[7],
                native_audio_stats[3], native_audio_stats[10]);
    native_audio_stats[0] = step;
}

void linkRow() {
    IOLog("[apr] link data=%d drop=%d unmatch=%d feat=%x intents=%d/%d remote=%d/%d "
            "hist=%d,%d,%d,%d,%d,%d,%d,%d raw=%x:%x:%x:%x/%d\n",
            native_adsp_glink[0], native_adsp_glink[1], native_adsp_glink[28], native_adsp_glink[2],
            native_adsp_glink[3], native_adsp_glink[4], native_adsp_glink[5], native_adsp_glink[6],
            native_adsp_glink[9], native_adsp_glink[11], native_adsp_glink[12], native_adsp_glink[13],
            native_adsp_glink[14], native_adsp_glink[16], native_adsp_glink[19], native_adsp_glink[20],
            native_adsp_glink[23], native_adsp_glink[24], native_adsp_glink[25], native_adsp_glink[26],
            native_adsp_glink[27]);
}

void failed(int step) {
    native_audio_stats[0] = -step;
    record();
    IOLog("[apr] fail step=%d status=%d op=%x tries=%d tx=%d rx=%d link=%x opens=%d sent=%d ans=%d none=%d ref=%d bad=%d "
            "glink=%d:%d:%d cid=%d ack=%d rop=%d unmatch=%d/%x,%d\n", step,
            native_audio_stats[3], native_audio_stats[10], gAudio.tries, native_adsp_stats[10], native_adsp_stats[9],
            native_adsp_stats[11], native_adsp_stats[12], native_audio_stats[1], native_audio_stats[2],
            native_audio_stats[6], native_audio_stats[12], native_audio_detail[0],
            native_adsp_audio[0], native_adsp_audio[1], native_adsp_audio[2],
            native_adsp_audio[9], native_adsp_audio[10], native_adsp_audio[11],
            native_adsp_audio[12], native_adsp_audio[13] >> 16, native_adsp_audio[13] & 0xffff);
    linkRow();
}

// TB371FC PRI TDM pads (stock DTS pri_tdm_*_active): GPIO 138..141 in WEST tile (0x100000), func 1, 8 mA, bias-disable.
constexpr uint32_t kMuxBit = 2u, kPullBit = 0u, kDrvBit = 6u, kDrive8mA = 3u;
constexpr uint32_t kWestBase = 0x00100000u;
uint32_t padCtl(unsigned gpio) { return kWestBase + 0x1000u * gpio; }

bool mapRegion(uint64_t base, uint32_t size, IOMemoryMap *&out, volatile uint8_t *&va,
               IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    out = memory ? memory->map(kIOMapAnywhere | cache) : nullptr;
    if (memory) memory->release();
    va = out ? reinterpret_cast<volatile uint8_t *>(out->getVirtualAddress()) : nullptr;
    return va != nullptr;
}

volatile uint8_t *gTlmm;
IOMemoryMap *gTlmmMap;

bool muxPads() {
    static const uint32_t kPads[] = {138u, 139u, 140u, 141u};
    const uint32_t muxMask = 0xfu << kMuxBit;
    if (!gTlmm) return false;
    uint32_t rb[4] = {};
    for (unsigned i = 0; i < 4u; ++i) {
        const uint32_t ctl = padCtl(kPads[i]);
        uint32_t value = *reinterpret_cast<volatile uint32_t *>(gTlmm + ctl);
        value = (value & ~muxMask) | (1u << kMuxBit);
        *reinterpret_cast<volatile uint32_t *>(gTlmm + ctl) = value;
        value &= ~((3u << kPullBit) | (7u << kDrvBit));
        value |= kDrive8mA << kDrvBit;
        *reinterpret_cast<volatile uint32_t *>(gTlmm + ctl) = value;
        *reinterpret_cast<volatile uint32_t *>(gTlmm + ctl + 4u) |= kPinHigh;
        rb[i] = *reinterpret_cast<volatile uint32_t *>(gTlmm + ctl);
        if ((rb[i] & muxMask) != (1u << kMuxBit)) return false;
    }
    IOLog("[apr] pads 138..141=0x%04x,0x%04x,0x%04x,0x%04x\n", rb[0], rb[1], rb[2], rb[3]);
    return true;
}

struct Step {
    int step;
    uint32_t request, response;
    uint32_t (*encode)(uint8_t *out, uint32_t capacity, uint32_t token);
    int level;
};

uint32_t encVersion(uint8_t *out, uint32_t capacity, uint32_t) { return apr_avcs_get_fwk_version(out, capacity); }
uint32_t encCore(uint8_t *out, uint32_t capacity, uint32_t token) { return apr_core_get_state(out, capacity, token); }
uint32_t encClock(uint8_t *out, uint32_t capacity, uint32_t) {
    const AprClkSet clk = {AFE_CLK_ID_PRI_TDM_IBIT, kClockHz, 1u, AFE_CLK_ATTR_INVERT_COUPLE_NO, AFE_CLK_ROOT_DEFAULT};
    return apr_afe_clock_set(out, capacity, &clk);
}
uint32_t encTdm(uint8_t *out, uint32_t capacity, uint32_t token) {
    // TB371FC stock DTS (qcom,msm-dai-tdm-pri-rx): sync-mode=0 (SHORT_SYNC_BIT_MODE), sync-src=1,
    // data-out=0, invert-sync=1, data-delay=1.
    unsigned syncMode = AFE_PORT_TDM_SHORT_SYNC_BIT_MODE;
    (void)PE_parse_boot_argn("tb371-tdm-sync", &syncMode, sizeof(syncMode));
    const AprTdmCfg cfg = {kChannels, kRate, kBits, AFE_LINEAR_PCM_DATA, (uint16_t)syncMode,
                           AFE_PORT_TDM_SYNC_SRC_INTERNAL, 4u, 0u, 1u, 1u, 32u, 0xfu};
    return apr_afe_tdm_config(out, capacity, token, kTdmPort, &cfg);
}
uint32_t encSlots(uint8_t *out, uint32_t capacity, uint32_t token) {
    static const uint16_t kOff[] = {0u, 4u, 8u, 12u};
    const AprSlotMap map = {kChannels, kBits, 0u, gAudio.afeApi >= AFE_API_VERSION_V3, kOff};
    return apr_afe_slot_mapping(out, capacity, token, kTdmPort, &map);
}
uint32_t encPort(uint8_t *out, uint32_t capacity, uint32_t token) { return apr_afe_port_start(out, capacity, token, kTdmPort); }
uint32_t encCopp(uint8_t *out, uint32_t capacity, uint32_t token) {
    const AprAdmOpen o = {kTdmPort, ADM_PATH_PLAYBACK, kChannels, kBits, ADM_TOPOLOGY_NULL, kRate};
    return apr_adm_device_open(out, capacity, token, &o);
}
uint32_t encMatrix(uint8_t *out, uint32_t capacity, uint32_t token) {
    if (gAudio.coppId == ADM_INVALID_COPP_ID) return 0u;
    return apr_adm_matrix_map(out, capacity, token, kSession, &gAudio.coppId, 1u);
}
uint32_t encOpen(uint8_t *out, uint32_t capacity, uint32_t token) {
    return apr_asm_open_write(out, capacity, token, kSession, kStream, kBits, ASM_POPP_TOPOLOGY_DEFAULT);
}
uint32_t encMap(uint8_t *out, uint32_t capacity, uint32_t token) {
    uint64_t addr[kRegions];
    uint32_t size[kRegions];
    for (uint32_t i = 0; i < kRegions; ++i) {
        addr[i] = (gAudio.pcmPa + (uint64_t)i * kRegionBytes) | kSidTag;
        size[i] = kRegionBytes;
    }
    return apr_asm_memory_map(out, capacity, token, addr, size, kRegions);
}
uint32_t encFormat(uint8_t *out, uint32_t capacity, uint32_t token) {
    const AprPcmFormat f = {kChannels, kBits, kBits, ASM_Q_FORMAT_DEFAULT, kRate};
    return apr_asm_media_format(out, capacity, token, kSession, kStream, &f);
}
uint32_t encVolume(uint8_t *out, uint32_t capacity, uint32_t token) {
    return apr_asm_set_volume(out, capacity, token, kSession, kStream, gAudio.volumeQ13);
}
uint32_t encRun(uint8_t *out, uint32_t capacity, uint32_t token) {
    return apr_asm_run(out, capacity, token, kSession, kStream, 0u, 0ULL);
}

const Step kLadder[] = {
    {StCore,    APR_OP_CORE_GET_STATE,        APR_OP_CORE_STATE_RSP,            encCore,    1},
    {StVersion, APR_OP_AVCSS_GET_FWK_VERSION, APR_OP_AVCSS_GET_FWK_VERSION_RSP, encVersion, 1},
    {StClock,   APR_OP_AFE_SVC_SET_PARAM,     APR_OP_BASIC_RESULT,              encClock,   2},
    {StTdm,     APR_OP_AFE_PORT_SET_PARAM_V2, APR_OP_BASIC_RESULT,              encTdm,     2},
    {StSlots,   APR_OP_AFE_PORT_SET_PARAM_V2, APR_OP_BASIC_RESULT,              encSlots,   2},
    {StPort,    APR_OP_AFE_PORT_START,        APR_OP_BASIC_RESULT,              encPort,    2},
    {StMapped,  APR_OP_ASM_MEM_MAP,           APR_OP_ASM_MEM_MAP_RSP,           encMap,     3},
    {StOpen,    APR_OP_ASM_OPEN_WRITE_V3,     APR_OP_BASIC_RESULT,              encOpen,    3},
    {StCopp,    APR_OP_ADM_DEVICE_OPEN_V8,    APR_OP_ADM_DEVICE_OPEN_RSP_V8,    encCopp,    3},
    {StMatrix,  APR_OP_ADM_MATRIX_MAP_V5,     APR_OP_BASIC_RESULT,              encMatrix,  3},
    {StFormat,  APR_OP_ASM_MEDIA_FMT_V2,      APR_OP_BASIC_RESULT,              encFormat,  3},
    {StVolume,  APR_OP_ASM_SET_PP_PARAMS_V2,  APR_OP_BASIC_RESULT,              encVolume,  3},
    {StRun,     APR_OP_ASM_RUN_V2,            APR_OP_BASIC_RESULT,              encRun,     3},
};
constexpr uint32_t kSteps = sizeof(kLadder) / sizeof(kLadder[0]);

bool setupShared() {
    const IOOptionBits shared = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    gAudio.control = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, 4096, 4096);
    gAudio.outRing = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, kRingFrames * kAbiOutChannels * 2u, 4096);
    gAudio.inRing = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, kRingFrames * SHENG_AUDIO_IN_CHANNELS * 2u, 4096);
    if (!gAudio.control || !gAudio.outRing || !gAudio.inRing) return false;
    gAudio.ctl = static_cast<ShengAudioControl *>(gAudio.control->getBytesNoCopy());
    gAudio.out = static_cast<int16_t *>(gAudio.outRing->getBytesNoCopy());
    memset(gAudio.ctl, 0, 4096);
    memset(gAudio.out, 0, kRingFrames * kAbiOutChannels * 2u);
    memset(gAudio.inRing->getBytesNoCopy(), 0, kRingFrames * SHENG_AUDIO_IN_CHANNELS * 2u);
    mach_timebase_info_data_t tb;
    clock_timebase_info(&tb);
    ShengAudioControl *c = gAudio.ctl;
    c->rate = kRate;
    c->out_channels = SHENG_AUDIO_OUT_CHANNELS;
    c->in_channels = SHENG_AUDIO_IN_CHANNELS;
    c->period_frames = SHENG_AUDIO_PERIOD_FRAMES;
    c->ring_frames = kRingFrames;
    c->lead_frames = 30u * SHENG_AUDIO_PERIOD_FRAMES;
    const uint64_t num = 1000000000ULL * tb.denom, den = (uint64_t)kRate * tb.numer;
    if (!den || num / den > 0xffffffffu) return false;
    const uint64_t whole = num / den, rem = num - whole * den;
    c->ticks_per_frame_q32 = (whole << 32) + ((rem << 32) / den);
    c->out_anchor_host = mach_absolute_time();
    c->in_anchor_host = c->out_anchor_host;
    c->version = SHENG_AUDIO_VERSION;
    __atomic_store_n(&c->magic, SHENG_AUDIO_MAGIC, __ATOMIC_RELEASE);
    return true;
}

const ShengAudioDiag *diag() {
    return gAudio.ctl ? reinterpret_cast<const ShengAudioDiag *>(reinterpret_cast<const uint8_t *>(gAudio.ctl) +
                                                                   SHENG_AUDIO_DIAG_OFFSET)
                      : nullptr;
}

void unknownRow() {
    const ShengAudioDiag *d = diag();
    if (!d) return;
    const uint32_t n = d->count;
    for (uint32_t i = gAudio.unknownSeen; i < n && i < SHENG_AUDIO_DIAG_SLOTS; ++i) {
        const uint32_t s = d->selector[i], w = d->where[i];
        const char sel[5] = {(char)(s >> 24), (char)(s >> 16), (char)(s >> 8), (char)s, 0};
        const char scope[2] = {(char)(w & 0xff), 0};
        IOLog("[apr] unk=%u %s obj=%u sc=%s\n", i, sel, (unsigned)(w >> 24), scope);
    }
    if (n > gAudio.unknownSeen) gAudio.unknownSeen = n < SHENG_AUDIO_DIAG_SLOTS ? n : SHENG_AUDIO_DIAG_SLOTS;
}

void traceRow() {
    if (!gAudio.ctl) return;
    const ShengAudioTrace *t = reinterpret_cast<const ShengAudioTrace *>(reinterpret_cast<const uint8_t *>(gAudio.ctl) +
                                                                        SHENG_AUDIO_TRACE_OFFSET);
    const uint32_t n = t->count;
    for (uint32_t i = gAudio.traceSeen; i < n && i < SHENG_AUDIO_TRACE_SLOTS; ++i) {
        const uint32_t s = t->entry[i][0], w = t->entry[i][1];
        const uint32_t kind = w & 0xfffeu;
        char text[5] = {'?', '?', '?', '?', 0};
        for (unsigned b = 0; b < 4u; ++b) {
            const uint32_t c = s >> (24u - 8u * b);
            if (c >= 0x20u && c < 0x7fu) text[b] = (char)c;
        }
        const uint32_t sc = (w >> 16) & 0xffu;
        const char *act = kind == 0 ? "get" : kind == 1 ? "set" : kind == 4 ? "call" : kind == 8 ? "throw" : "other";
        IOLog("[apr] tr=%u %s:%08x obj=%u sc=%c %s%s\n", i, text, s, (unsigned)(w >> 24) & 0xffu,
                sc >= 0x20u && sc < 0x7fu ? (char)sc : '-', act, (w & 2u) ? " failed" : "");
    }
    if (n > gAudio.traceSeen) gAudio.traceSeen = n < SHENG_AUDIO_TRACE_SLOTS ? n : SHENG_AUDIO_TRACE_SLOTS;
}

void notePeak(int32_t peak) {
    if (peak > 0x7fff) peak = 0x7fff;
    const uint32_t now = (uint32_t)native_audio_service[7], mine = now & 0xffffu;
    if ((uint32_t)peak > mine) native_audio_service[7] = (int32_t)((now & ~0xffffu) | (uint32_t)peak);
}

void takeRing(int16_t *dst, uint64_t start) {
    uint32_t at = (uint32_t)(start % kRingFrames);
    int32_t peak = 0;
    for (uint32_t i = 0; i < kPeriodFrames; ++i) {
        const int16_t left = gAudio.out[at * kAbiOutChannels];
        const int16_t right = gAudio.out[at * kAbiOutChannels + 1u];
        dst[i * kChannels + 0u] = left;   // slot 0: pri_l (0x34)
        dst[i * kChannels + 1u] = right;  // slot 1: pri_r (0x37)
        dst[i * kChannels + 2u] = left;   // slot 2: sec_l (0x36)
        dst[i * kChannels + 3u] = right;  // slot 3: sec_r (0x35)
        gAudio.out[at * kAbiOutChannels] = 0;
        gAudio.out[at * kAbiOutChannels + 1u] = 0;
        const int32_t a = left < 0 ? -left : left, b = right < 0 ? -right : right;
        if (a > peak) peak = a;
        if (b > peak) peak = b;
        at = (at + 1u == kRingFrames) ? 0u : (at + 1u);
    }
    notePeak(peak);
}

void fillTone(int16_t *dst, uint32_t frames) {
    for (uint32_t i = 0; i < frames; ++i) {
        const int16_t s = kSine440[gAudio.tonePhase];
        if (++gAudio.tonePhase >= kToneTableLen) gAudio.tonePhase = 0u;
        dst[i * kChannels + 0u] = s;
        dst[i * kChannels + 1u] = s;
        dst[i * kChannels + 2u] = s;
        dst[i * kChannels + 3u] = s;
    }
}

void watchRing(uint64_t start, const int16_t *dst) {
    ShengAudioControl *c = gAudio.ctl;
    uint64_t recent = 0;
    nanoseconds_to_absolutetime(100000000ULL, &recent);
    if (c->out_written < start + kPeriodFrames && mach_absolute_time() - c->out_written_host < recent) {
        gAudio.late++;
        return;
    }
    if (c->out_written < start + kPeriodFrames) return;
    uint32_t run = 0, longest = 0, loud = 0;
    for (uint32_t i = 0; i < kPeriodFrames; ++i) {
        const int16_t *f = dst + (uint64_t)i * kChannels;
        const bool quiet = !f[0] && !f[1] && !f[2] && !f[3];
        run = quiet ? run + 1u : 0u;
        if (run > longest) longest = run;
        if (!quiet) loud++;
    }
    if (longest >= 64u && loud) gAudio.holes++;
}

bool publishService() {
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return false;
    native_audio_service_static_init();
    if (OSMetaClass::postModLoad(handle)) return false;
    sheng_audio_service_start();
    return true;
}

void serviceRow() {
    const ShengAudioDiag *d = diag();
    if (!d || !gAudio.serving) return;
    gAudio.volumeMilli = d->volume_milli;
    gAudio.volumeSets = d->volume_sets;
    const uint32_t key = (gAudio.volumeMilli << 4) | (gAudio.want & 15u);
    if (key == gAudio.lastRow && gAudio.resync == gAudio.resyncRow) return;
    gAudio.lastRow = key;
    gAudio.resyncRow = gAudio.resync;
    IOLog("[apr] os=%u want=%u sets=%u opens=%d maps=%d played=%u late=%u holes=%u peak=%u wrot=%u resync=%u gap=%u derr=%u clk=%u/%d\n",
            gAudio.volumeMilli, gAudio.want, gAudio.volumeSets, native_audio_service[1], native_audio_service[5],
            (unsigned)(gAudio.completed * kPeriodFrames), gAudio.late, gAudio.holes,
            (unsigned)native_audio_service[7] & 0xffffu,
            gAudio.ctl ? (unsigned)gAudio.ctl->out_written : 0u,
            gAudio.resync, (unsigned)gAudio.ringGap, gAudio.doneErr,
            d->host_clock, d->host_clock_result);
}

void issueWrite() {
    uint8_t packet[APR_HEADER_BYTES + 40];
    uint32_t region = 0;
    for (;; ++region) {
        if (region >= kRegions) return;
        if (!(gAudio.busyMask & (1u << region))) break;
    }
    if (gAudio.playAt) {
        const uint64_t per = gAudio.ctl ? (gAudio.ctl->ticks_per_frame_q32 >> 32) : 0ULL;
        if (per) {
            const uint64_t due = (mach_absolute_time() - gAudio.playAt) / per;
            if ((uint64_t)gAudio.issued * kPeriodFrames > due + (uint64_t)kRegions * kPeriodFrames) return;
        }
    }
    int16_t *samples = reinterpret_cast<int16_t *>(gAudio.pcmVa + (uint64_t)region * kRegionBytes);
    const bool fromRing = gAudio.serving && (gAudio.want & ShengAudioOutputRunning);
    const uint32_t toneLeft = __atomic_load_n(&gAudio.toneFramesLeft, __ATOMIC_ACQUIRE);
    if (toneLeft > 0u) {
        const uint32_t take = toneLeft < kPeriodFrames ? toneLeft : kPeriodFrames;
        fillTone(samples, take);
        if (take < kPeriodFrames)
            wcZeroBytes(reinterpret_cast<volatile uint8_t *>(samples + take * kChannels),
                        (kPeriodFrames - take) * kChannels * sizeof(int16_t));
        __atomic_sub_fetch(&gAudio.toneFramesLeft, take, __ATOMIC_RELEASE);
    } else if (fromRing) {
        const uint64_t own = gAudio.issued * kPeriodFrames;
        const uint64_t written = gAudio.ctl ? gAudio.ctl->out_written : 0ULL;
        const uint64_t target = written > kRingLagFrames ? written - kRingLagFrames : 0ULL;
        const int64_t skew = (int64_t)(target - (own + (uint64_t)gAudio.ringBase));
        if (skew > (int64_t)kRingFrames / 2 || skew < -(int64_t)kRingFrames / 2) {
            gAudio.ringBase += skew;
            gAudio.resync++;
        }
        const uint64_t start = own + (uint64_t)gAudio.ringBase;
        gAudio.ringGap = (uint64_t)((int64_t)written - (int64_t)start);
        takeRing(samples, start);
        watchRing(start, samples);
    } else {
        wcZeroBytes(reinterpret_cast<volatile uint8_t *>(samples), kRegionBytes);
    }
    gAudio.issued++;
    cleanToPoc(gAudio.pcmVa + (uint64_t)region * kRegionBytes, kRegionBytes);
    const uint32_t token = apr_asm_token(kSession, kStream, (uint8_t)region, ASM_TOKEN_NO_WAIT);
    const uint64_t bufAddr = (gAudio.pcmPa + (uint64_t)region * kRegionBytes) | kSidTag;
    if (gAudio.issued == 1u) {
        IOLog("[apr] first write addr=0x%llx hdl=0x%x bytes=%u tone=%u\n",
              (unsigned long long)bufAddr, gAudio.memHandle, kRegionBytes,
              __atomic_load_n(&gAudio.toneFramesLeft, __ATOMIC_RELAXED));
    }
    const uint32_t n = apr_asm_write(packet, sizeof(packet), token, kSession, kStream,
                                     bufAddr,
                                     gAudio.memHandle, kRegionBytes, region, 0ULL, APR_ASM_NO_TIMESTAMP);
    if (!n) {
        failed(StPlaying);
        gAudio.pace->cancelTimeout();
        return;
    }
    if (sheng_adsp_send(gAudio.channel, packet, n)) bump(12);
    gAudio.busyMask |= 1u << region;
    gAudio.filled++;
    record();
}

void endRung(int cause);
void sendStep() {
    const Step &s = kLadder[gAudio.step];
    uint8_t packet[APR_MAX_PACKET];
    gAudio.token = apr_pending_add(&gAudio.pending, s.request, s.response);
    if (!gAudio.token) {
        endRung(0);
        return;
    }
    const uint32_t n = s.encode(packet, sizeof(packet), gAudio.token);
    if (!n) {
        endRung(0);
        return;
    }
    if (sheng_adsp_send(gAudio.channel, packet, n)) bump(12);
    gAudio.answer->setTimeoutMS(kAnswerMs);
    record();
}

void advance() {
    for (gAudio.step++; gAudio.step < (int)kSteps; ++gAudio.step)
        if (kLadder[gAudio.step].level <= (int)gAudio.level) break;
    if (gAudio.step >= (int)kSteps) {
        native_audio_stats[0] = StPlaying;
        gAudio.playAt = mach_absolute_time();
        IOLog("[apr] pa=%u\n", tb371fc_smartpa_play());
        if (gAudio.serving) __atomic_or_fetch(&gAudio.ctl->state, ShengAudioOutputReady, __ATOMIC_ACQ_REL);
        unsigned bootTone = 0u;
        if (PE_parse_boot_argn("tb371-audio-tone", &bootTone, sizeof(bootTone)) && bootTone) {
            const uint32_t ms = bootTone > 10u ? bootTone : 1200u;
            __atomic_store_n(&gAudio.toneFramesLeft, (ms * kRate) / 1000u, __ATOMIC_RELEASE);
            IOLog("[apr] boot tone armed (%u ms @ 440 Hz)\n", ms);
        }
        IOLog("[apr] os=stream ticks=%u per frame\n",
                (unsigned)(gAudio.ctl ? (gAudio.ctl->ticks_per_frame_q32 >> 32) : 0ULL));
        gAudio.pace->setTimeoutMS(kRetryMs);
        return;
    }
    sendStep();
}

void endRung(int cause) {
    const Step &s = kLadder[gAudio.step];
    gAudio.answer->cancelTimeout();
    if (s.level > 1) {
        failed(s.step);
        return;
    }
    bumpDetail(2);
    native_audio_detail[3] = s.step;
    native_audio_detail[4] = cause;
    const uint32_t tries = gAudio.tries;
    gAudio.tries = 0;
    record();
    IOLog("[apr] skip step=%d cause=%d tries=%u tx=%d rx=%d ans=%d status=%d op=%x\n", s.step, cause,
            tries, native_adsp_stats[10], native_adsp_stats[9], native_audio_stats[2],
            native_audio_stats[3], native_audio_stats[10]);
    linkRow();
    advance();
}

void nextStep() {
    gAudio.answer->cancelTimeout();
    gAudio.tries = 0;
    reached(kLadder[gAudio.step].step);
    advance();
}

void outcome(int result, uint32_t request, uint32_t status) {
    if (result == AprPUnknown) return;
    if (gAudio.step < 0 || gAudio.step >= (int)kSteps) return;
    if (result != AprPResult && request != kLadder[gAudio.step].request) return;
    if (result == AprPAck || (result == AprPResult && status == 0u)) {
        nextStep();
        return;
    }
    gAudio.answer->cancelTimeout();
    if (++gAudio.tries >= kTries) {
        endRung(0);
        return;
    }
    gAudio.retry->setTimeoutMS(kRetryMs);
}

void dspState(void *, int up) {
    __atomic_store_n(&gAudio.up, up ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudio.changed, 1u, __ATOMIC_RELEASE);
    gAudio.inbox->interruptOccurred(nullptr, nullptr, 0);
}

void dspReceive(void *, const uint8_t *data, uint32_t length) {
    IOSimpleLockLock(gAudio.ringLock);
    if (gAudio.ringCount < kRing) {
        auto &slot = gAudio.ring[(gAudio.ringHead + gAudio.ringCount) % kRing];
        slot.length = length < kMessage ? length : kMessage;
        memcpy(slot.data, data, slot.length);
        gAudio.ringCount++;
    } else {
        bump(11);
    }
    IOSimpleLockUnlock(gAudio.ringLock);
    gAudio.inbox->interruptOccurred(nullptr, nullptr, 0);
}

void inboxFired(OSObject *, IOInterruptEventSource *, int) {
    if (__atomic_exchange_n(&gAudio.changed, 0u, __ATOMIC_ACQUIRE)) {
        const bool up = __atomic_load_n(&gAudio.up, __ATOMIC_ACQUIRE) != 0;
        if (up && !gAudio.wasUp) {
            bump(8);
            gAudio.upAt = mach_absolute_time();
            apr_pending_init(&gAudio.pending);
            gAudio.step = 0;
            if (gAudio.level >= 3u && !gAudio.serving) {
                if (!setupShared()) IOLog("[apr] os=page fail\n");
                else if (!publishService()) IOLog("[apr] os=publish fail\n");
                else {
                    __atomic_store_n(&gAudio.serving, 1u, __ATOMIC_RELEASE);
                    IOLog("[apr] os=service ticks=%u per frame\n",
                            (unsigned)(gAudio.ctl->ticks_per_frame_q32 >> 32));
                    gAudio.pace->setTimeoutMS(kRetryMs);
                }
            }
            if (gAudio.level >= 2u && !muxPads()) {
                failed(StPads);
                return;
            }
            if (gAudio.level >= 2u) reached(StPads);
            native_audio_stats[0] = StUp;
            sendStep();
        } else if (!up && gAudio.wasUp) {
            bump(9);
            gAudio.answer->cancelTimeout();
            gAudio.retry->cancelTimeout();
            gAudio.pace->cancelTimeout();
            native_audio_stats[0] = StChannel;
        }
        gAudio.wasUp = up;
    }
    for (;;) {
        uint8_t data[kMessage];
        uint32_t length = 0;
        IOSimpleLockLock(gAudio.ringLock);
        if (gAudio.ringCount) {
            auto &slot = gAudio.ring[gAudio.ringHead];
            length = slot.length;
            memcpy(data, slot.data, length);
            gAudio.ringHead = (gAudio.ringHead + 1u) % kRing;
            gAudio.ringCount--;
        }
        IOSimpleLockUnlock(gAudio.ringLock);
        if (!length) break;
        AprMessage m;
        if (const int bad = apr_decode(data, length, &m)) {
            bumpDetail(0);
            noteBad(bad, data, length);
            continue;
        }
        bumpDetail(1);
        uint32_t request = 0, status = 0;
        if (m.opcode == APR_OP_AVCSS_GET_FWK_VERSION_RSP) {
            uint32_t services = 0;
            apr_avcs_service_api(&m, APRV2_IDS_SERVICE_ID_ADSP_AFE_V, &gAudio.afeApi, &services);
            apr_avcs_service_api(&m, APRV2_IDS_SERVICE_ID_ADSP_ADM_V, &gAudio.admApi, &services);
            apr_avcs_service_api(&m, APRV2_IDS_SERVICE_ID_ADSP_ASM_V, &gAudio.asmApi, &services);
        }
        if (m.opcode == APR_OP_ADM_DEVICE_OPEN_RSP_V8) {
            uint32_t openStatus = 0;
            if (!apr_adm_device_open_rsp(&m, &openStatus, &gAudio.coppId))
                IOLog("[apr] copp=%d status=%d\n", gAudio.coppId, openStatus);
        }
        if (m.opcode == APR_OP_ASM_MEM_MAP_RSP) {
            uint32_t handle = 0;
            if (!apr_asm_mem_map_rsp(&m, &handle)) gAudio.memHandle = handle;
        }
        uint8_t doneRegion = 0;
        uint32_t doneStatus = 0;
        if (!apr_asm_write_done(&m, &doneRegion, &doneStatus)) {
            if (doneRegion < kRegions && (gAudio.busyMask & (1u << doneRegion))) {
                gAudio.busyMask &= ~(1u << doneRegion);
                gAudio.completed++;
                if (gAudio.completed == 1u) {
                    IOLog("[apr] first write_done region=%u status=%u\n", doneRegion, doneStatus);
                }
                if (doneStatus) gAudio.doneErr++;
                if (gAudio.step >= (int)kSteps && gAudio.pcmVa) issueWrite();
            }
            record();
            continue;
        }
        outcome(apr_pending_reply(&gAudio.pending, &m, &request, &status), request, status);
    }
}

void answerFired(OSObject *, IOTimerEventSource *) {
    if (gAudio.step < 0 || gAudio.step >= (int)kSteps) return;
    apr_pending_timeout(&gAudio.pending, gAudio.token);
    record();
    if (++gAudio.tries >= kTries) {
        endRung(1);
        return;
    }
    gAudio.retry->setTimeoutMS(kRetryMs);
}

void retryFired(OSObject *, IOTimerEventSource *) {
    if (gAudio.wasUp && gAudio.step >= 0 && gAudio.step < (int)kSteps) sendStep();
}

void paceFired(OSObject *, IOTimerEventSource *) {
    if (gAudio.wasUp && gAudio.pcmVa && gAudio.step >= (int)kSteps)
        for (unsigned n = 0; n < kRegions; ++n) issueWrite();
    serviceRow();
    unknownRow();
    traceRow();
    gAudio.pace->setTimeoutMS(kRetryMs);
}

IOMemoryMap *gPcmLowMap;

bool setupPcm() {
    // SM8250 LPASS audio ION SMMU (SID 0x1801) encodes the 4-bit stream tag (kSidTag = 1ULL << 32)
    // in bits [35:32], so the PCM DMA physical address MUST stay strictly below 4 GiB!
    // On TB371FC XNU's 3.5 GiB window sits at 0xFFE00000..0x1DFE00000 (almost all > 4 GiB), while
    // 0xC0000000..0xCE000000 is verified UEFI DXE Heap conventional DRAM untouched after ExitBootServices.
    uint64_t chosen = 0xC8000000ULL;
    (void)PE_parse_boot_argn("tb371-audio-pa", &chosen, sizeof(chosen));
    if (chosen && chosen < 0x100000000ULL) {
        volatile uint8_t *va = nullptr;
        if (mapRegion(chosen, kRegions * kRegionBytes, gPcmLowMap, va, kIOMapWriteCombineCache)) {
            wcZeroBytes(va, kRegions * kRegionBytes);
            __asm__ volatile("dsb sy" ::: "memory");
            gAudio.pcmVa = const_cast<uint8_t *>(va);
            gAudio.pcmPa = chosen;
            IOLog("[apr] pcm low-ddr pa=0x%llx va=%p bytes=%u (WC)\n",
                  (unsigned long long)gAudio.pcmPa, gAudio.pcmVa, kRegions * kRegionBytes);
            return true;
        }
    }
    gAudio.pcm = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
        kRegions * kRegionBytes, 0x00000000fffff000ull);
    if (!gAudio.pcm || gAudio.pcm->prepare() != kIOReturnSuccess) {
        IOLog("[apr] setupPcm alloc/prepare failed\n");
        return false;
    }
    gAudio.pcmVa = static_cast<uint8_t *>(gAudio.pcm->getBytesNoCopy());
    gAudio.pcmPa = gAudio.pcm->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
    IOLog("[apr] pcm pa=0x%llx va=%p bytes=%u\n",
          (unsigned long long)gAudio.pcmPa, gAudio.pcmVa, kRegions * kRegionBytes);
    if (!gAudio.pcmVa || !gAudio.pcmPa || (gAudio.pcmPa + kRegions * kRegionBytes) > 0x100000000ULL) {
        IOLog("[apr] pcm pa out of 32-bit LPASS window: 0x%llx\n", (unsigned long long)gAudio.pcmPa);
        return false;
    }
    return true;
}

struct SmmuWindow {
    volatile uint8_t *va;
};
IOMemoryMap *gSmmuMap;
uint32_t smmuRd(void *ctx, unsigned at) {
    return *reinterpret_cast<volatile uint32_t *>(static_cast<SmmuWindow *>(ctx)->va + at);
}
void smmuWr(void *ctx, unsigned at, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(static_cast<SmmuWindow *>(ctx)->va + at) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

bool setupSmmu() {
    volatile uint8_t *va = nullptr;
    SmmuWindow window;
    if (!mapRegion(kAppsSmmuBase, kAppsSmmuSize, gSmmuMap, va)) return false;
    window.va = va;
    const struct smmu_io io = {&window, smmuRd, smmuWr};
    struct smmu_plan plan = smmu_plan_bypass(&io, kLpassSid, gAudio.pcmPa, kRegions * kRegionBytes);
    const char *error = plan.error ? plan.error : smmu_configure_bypass(&io, &plan, kLpassSid);
    if (plan.slot > 127u)
        IOLog("[apr] smmu %s slot=none bank=%u\n", error ? error : "ok", plan.bank);
    else
        IOLog("[apr] smmu %s slot=%u bank=%u smr=0x%08x s2cr=0x%08x\n",
                error ? error : "ok", plan.slot, plan.bank,
                io.rd(io.ctx, 0x800u + 4u * plan.slot), io.rd(io.ctx, 0xc00u + 4u * plan.slot));
    return error == nullptr;
}
}  // namespace

extern "C" IOBufferMemoryDescriptor *sheng_audio_memory(uint32_t type) {
    if (!__atomic_load_n(&gAudio.serving, __ATOMIC_ACQUIRE)) return nullptr;
    IOBufferMemoryDescriptor *m = (type == ShengAudioMemoryControl)  ? gAudio.control
                                : (type == ShengAudioMemoryOutput)   ? gAudio.outRing
                                : (type == ShengAudioMemoryInput)    ? gAudio.inRing
                                                                     : nullptr;
    if (m) m->retain();
    return m;
}

extern "C" int sheng_audio_request(uint32_t selector) {
    if (!__atomic_load_n(&gAudio.serving, __ATOMIC_ACQUIRE)) return -1;
    const uint64_t slot = __atomic_fetch_add(&native_audio_requests[16], 1ULL, __ATOMIC_RELAXED) % 16ULL;
    native_audio_requests[slot] = (nowMs() << 4) | (selector & 15u);
    switch (selector) {
    case ShengAudioStartOutput: __atomic_or_fetch(&gAudio.want, ShengAudioOutputRunning, __ATOMIC_ACQ_REL); break;
    case ShengAudioStopOutput:  __atomic_and_fetch(&gAudio.want, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL); break;
    case ShengAudioStartInput:  __atomic_or_fetch(&gAudio.want, ShengAudioInputRunning, __ATOMIC_ACQ_REL); break;
    case ShengAudioStopInput:   __atomic_and_fetch(&gAudio.want, ~ShengAudioInputRunning, __ATOMIC_ACQ_REL); break;
    default: return -1;
    }
    if (gAudio.ctl) {
        uint32_t state = ShengAudioOutputReady;
        if (gAudio.want & ShengAudioOutputRunning) state |= ShengAudioOutputRunning;
        __atomic_store_n(&gAudio.ctl->state, state, __ATOMIC_RELEASE);
    }
    return 0;
}

extern "C" void tb371fc_audio_probe(void) {
    unsigned mode = 0;
    if (!sheng_adsp_channel || !sheng_adsp_send) return;
    if ((!PE_parse_boot_argn("tb371-audio", &mode, sizeof(mode)) &&
         !PE_parse_boot_argn("dby-audio", &mode, sizeof(mode))) ||
        (mode != 1u && mode != 2u) || native_audio_stats[0])
        return;
    unsigned level = 3u;
    if (!PE_parse_boot_argn("tb371-apr", &level, sizeof(level)))
        PE_parse_boot_argn("dby-apr", &level, sizeof(level));
    if (level < 1u || level > 3u) level = 3u;
    native_audio_stats[13] = (int32_t)level;
    native_audio_stats[0] = StStarted;
    unsigned nosmmu = 0u;
    PE_parse_boot_argn("tb371-apr-nosmmu", &nosmmu, sizeof(nosmmu));

    gAudio.level = level;
    gAudio.volumeQ13 = ASM_Q13_UNITY;
    gAudio.loop = IOWorkLoop::workLoop();
    gAudio.ringLock = IOSimpleLockAlloc();
    if (!gAudio.loop || !gAudio.ringLock) {
        native_audio_stats[0] = -StStarted;
        return;
    }
    gAudio.answer = IOTimerEventSource::timerEventSource(gAudio.loop, answerFired);
    gAudio.retry = IOTimerEventSource::timerEventSource(gAudio.loop, retryFired);
    gAudio.pace = IOTimerEventSource::timerEventSource(gAudio.loop, paceFired);
    gAudio.inbox = IOInterruptEventSource::interruptEventSource(gAudio.loop, inboxFired);
    if (!gAudio.answer || !gAudio.retry || !gAudio.pace || !gAudio.inbox ||
        gAudio.loop->addEventSource(gAudio.answer) || gAudio.loop->addEventSource(gAudio.retry) ||
        gAudio.loop->addEventSource(gAudio.pace) || gAudio.loop->addEventSource(gAudio.inbox)) {
        native_audio_stats[0] = -StStarted;
        return;
    }
    if (level >= 2u) {
        if (!mapRegion(kTlmmBase, 0x1000000u, gTlmmMap, gTlmm)) {
            native_audio_stats[0] = -StPads;
            return;
        }
    }
    if (level >= 3u && !setupPcm()) {
        native_audio_stats[0] = -StMapped;
        return;
    }
    if (level >= 3u && !nosmmu) (void)setupSmmu();
    static const ShengAdspClient client = {dspState, dspReceive};
    gAudio.channel = sheng_adsp_channel("apr_audio_svc", kIntentSize, kIntentCount, mode == 2u, &client, nullptr);
    if (!gAudio.channel) {
        native_audio_stats[0] = -StChannel;
        return;
    }
    native_audio_stats[0] = StChannel;
}

extern "C" void tb371fc_audio_trigger_tone(unsigned ms) {
    if (ms < 100u) ms = 100u;
    if (ms > 5000u) ms = 5000u;
    __atomic_store_n(&gAudio.toneFramesLeft, (ms * kRate) / 1000u, __ATOMIC_RELEASE);
}

extern "C" void tb371fc_audio_snapshot(char *out, size_t cap) {
    if (!out || !cap) return;
    const ShengAudioDiag *d = diag();
    snprintf(out, cap,
             "audio: step=%d sent=%d ans=%d err=%d copp=%u hdl=0x%x done=%u derr=%u "
             "svc=%d opens=%d maps=%d want=%u vol=%u sets=%u wrot=%u peak=%u clk=%u/%d late=%u holes=%u",
             native_audio_stats[0], native_audio_stats[1], native_audio_stats[2], native_audio_stats[4],
             (unsigned)gAudio.coppId, gAudio.memHandle, gAudio.completed, gAudio.doneErr,
             native_audio_service[0], native_audio_service[1], native_audio_service[5],
             gAudio.want, d ? d->volume_milli : 0u, d ? d->volume_sets : 0u,
             gAudio.ctl ? (unsigned)gAudio.ctl->out_written : 0u,
             (unsigned)native_audio_service[7] & 0xffffu,
             d ? d->host_clock : 0u, d ? d->host_clock_result : -99,
             gAudio.late, gAudio.holes);
}
