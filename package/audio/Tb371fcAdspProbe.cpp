// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB371FC (SM8250 / kona) ADSP PIL-TZ bring-up, SMP2P, AOSS QMP, RPMh proxy votes, and GLINK transport.
// Opt-in via boot-arg tb371-adsp=1 (read-only survey) or tb371-adsp=2 (full PIL boot + GLINK + QRTR);
// also accepts sheng-adsp=1/2 for compatibility.
//
// SM8250 hardware constants verified directly from TB371FC stock DTB:
//   - pil_adsp_region@8a100000 + 0x1d00000, PAS id 1, firmware "modem:adsp" (LUN 4 modem_a)
//   - smem_region@80900000 + 0x200000, TCSR mutex 3 (0x1f43000)
//   - SMP2P items 443 (in) / 429 (out), crash item 423, remote pid 2
//   - GLINK items 478 (desc) / 479 (TX) / 480 (RX)
//   - IPCC 0x408000 (SPI 229), AOSS QMP 0xc300000, RSC DRV 2 0x18220000 (TCS +0xd00, SPI 5, active TCS 1)
//   - cmd-db 0x80860000 + 0x20000 (lcx.lvl / lmx.lvl)
//
// Kryo 585 safety note: kIOMapWriteCombineCache (MAIR 0x44 Normal Non-Cacheable) faults with DFSC=0x21
// if XNU bzero() emits `dc zva`. loadSegments() uses wcZero() with plain 64-bit/byte stores instead.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <sys/errno.h>
#include <pexpert/pexpert.h>
extern "C" {
#include "QcomGlink.h"
#include "QcomMdt.h"
#include "QcomQmp.h"
#include "J716fQcomRpmh.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#include "ShengAdsp.h"
int tb371fc_adsp_fw_open(const char *path, void **handle, uint64_t *size);
void sheng_qrtr_start(void);
int tb371fc_adsp_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void tb371fc_adsp_fw_close(void *handle);
}

extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" int tb371_rpmh_send_active(const uint32_t *addrs, const uint32_t *vals, unsigned count) __attribute__((weak_import));
extern "C" {
volatile int32_t native_adsp_stats[16];
char native_adsp_text[96];
volatile int32_t native_adsp_audio[14];
volatile int32_t native_adsp_glink[32];
extern volatile int32_t native_qrtr_stats[16];
}

namespace {
enum Stage {
    StMapped = 1, StSurveyed = 2, StFirmware = 3, StSmp2p = 4, StDoorbells = 5, StLoadState = 6,
    StRails = 7, StDtb = 8, StLoaded = 9, StStarted = 10, StReady = 11, StGlink = 12, StChannel = 13,
};
constexpr uint64_t kSmem = 0x80900000ULL, kSmemSize = 0x200000ULL;
constexpr uint64_t kMutex = 0x1f40000ULL + 3ULL * 0x1000ULL;
constexpr uint64_t kIpcc = 0x408000ULL, kAoss = 0xc300000ULL;
constexpr uint64_t kRscDrv = 0x18220000ULL, kRscTcs = 0xd00ULL;
constexpr uint64_t kCmdDb = 0x80860000ULL, kCmdDbSize = 0x20000ULL;
constexpr uint64_t kAdspBase = 0x8a100000ULL, kAdspSize = 0x1d00000ULL;
constexpr uint32_t kPasAdsp = 1u, kRemotePid = 2u;
constexpr uint32_t kItemIn = 443u, kItemOut = 429u, kItemCrash = 423u;
constexpr uint32_t kItemGlinkDesc = 478u, kItemGlinkTx = 479u, kItemGlinkRx = 480u, kGlinkFifo = 0x4000u;
constexpr uint32_t kSpiIpcc = 229u;
constexpr uint32_t kFatal = 1u << 0, kReady = 1u << 1, kHandover = 1u << 2;
constexpr uint32_t kEvSmp2p = 1u, kEvGlink = 2u, kEvAop = 4u, kEvSend = 16u;
constexpr unsigned kClients = 4u, kQueue = 8u;

struct Window {
    IOMemoryMap *map;
    volatile uint8_t *va;
};

bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | cache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
void unmap(Window &w) {
    if (w.map) w.map->release();
    w = {};
}
uint32_t rd(const Window &w, uint64_t at) { return *reinterpret_cast<volatile uint32_t *>(w.va + at); }
void wr(const Window &w, uint64_t at, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(w.va + at) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

// Safe zero-fill for kIOMapWriteCombineCache mappings (never emits `dc zva` which faults on Kryo 585).
void wcZero(volatile uint8_t *dst, size_t bytes) {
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

void wcCopy(volatile uint8_t *dst, const uint8_t *src, size_t bytes) {
    while (bytes && ((reinterpret_cast<uintptr_t>(dst) | reinterpret_cast<uintptr_t>(src)) & 7u)) {
        *dst++ = *src++;
        --bytes;
    }
    volatile uint64_t *d64 = reinterpret_cast<volatile uint64_t *>(dst);
    const uint64_t *s64 = reinterpret_cast<const uint64_t *>(src);
    while (bytes >= 8u) {
        *d64++ = *s64++;
        bytes -= 8u;
    }
    dst = reinterpret_cast<volatile uint8_t *>(d64);
    src = reinterpret_cast<const uint8_t *>(s64);
    while (bytes--) *dst++ = *src++;
}

void fail(int step, int error) {
    native_adsp_stats[1] = error;
    native_adsp_stats[0] = -step;
    IOLog("[adsp] fail stage=%d err=%d scm=%d/%d\n", step, error, native_adsp_stats[13], native_adsp_stats[14]);
}
void stage(int value) {
    if (native_adsp_stats[0] != value) IOLog("[adsp] stage=%d\n", value);
    native_adsp_stats[0] = value;
}
void note(const char *prefix, const char *text) {
    size_t at = 0;
    for (; prefix[at] && at < sizeof(native_adsp_text) - 1; ++at) native_adsp_text[at] = prefix[at];
    for (size_t i = 0; text[i] && at < sizeof(native_adsp_text) - 1; ++i) native_adsp_text[at++] = text[i];
    native_adsp_text[at] = 0;
}

unsigned parseAdspMode() {
    unsigned mode = 0;
    if (PE_parse_boot_argn("tb371-adsp", &mode, sizeof(mode)) && mode) return mode;
    if (PE_parse_boot_argn("sheng-adsp", &mode, sizeof(mode)) && mode) return mode;
    return 0u;
}

Window gSmemW, gMutex, gIpcc, gAoss, gRsc;
QcomSmem gSmem;
QcomSmemPartition gPart;
QcomSmp2p gP2p;
int gStopEntry = -1;
QcomQmp gQmp;
QcomGlink gGlink;
bool gGlinkStarted;
QcomRscLayout gLayout;
volatile uint32_t gPending;
volatile uint32_t gStartRequested;
volatile uint32_t gStartBegun;
bool gTracePauses;

struct Message {
    uint32_t length;
    uint8_t data[SHENG_ADSP_MAX_MESSAGE];
};
}  // namespace

struct ShengAdspChannel {
    char name[QCOM_GLINK_NAME];
    uint32_t intent_size, intent_count;
    int initiator;
    ShengAdspClient client;
    void *context;
    uint8_t *storage;
    QcomGlinkChannel *glink;
    Message *queue;
    uint32_t head, count;
};

namespace {
ShengAdspChannel gClients[kClients];
uint32_t gClientCount;
IOLock *gClientLock;

void wake(uint32_t bits) {
    __atomic_fetch_or(&gPending, bits, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gPending);
}

void ipccIrq(void *) {
    uint32_t bits = 0;
    for (unsigned n = 0; n < 32u; ++n) {
        const uint32_t id = rd(gIpcc, QCOM_IPCC_RECV_ID);
        if (id == QCOM_IPCC_NONE) break;
        wr(gIpcc, QCOM_IPCC_RECV_CLEAR, id);
        if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P)) bits |= kEvSmp2p;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvGlink;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvAop;
    }
    native_adsp_stats[2] = native_adsp_stats[2] + 1;
    if (bits) wake(bits);
}

uint32_t waitEvents(uint32_t ms) {
    uint32_t bits = __atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL);
    if (bits) return bits;
    assert_wait_timeout((event_t)&gPending, THREAD_UNINT, ms, kMillisecondScale);
    bits = __atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL);
    if (bits) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return bits;
    }
    thread_block(THREAD_CONTINUE_NULL);
    return __atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL);
}

void ring(uint32_t client, uint32_t signal) { wr(gIpcc, QCOM_IPCC_SEND, qcom_ipcc_id(client, signal)); }
void kickAop(void *) { ring(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP); }
void kickGlink(void *) { ring(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP); }
void kickSmp2p() { ring(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P); }

bool lockSmem() {
    for (unsigned i = 0; i < 1000u; ++i) {
        wr(gMutex, 0u, 1u);
        if (rd(gMutex, 0u) == 1u) return true;
        IODelay(10);
    }
    return false;
}
void unlockSmem() { wr(gMutex, 0u, 0u); }
int allocItem(uint16_t id, uint32_t size) {
    if (!lockSmem()) return -16;
    const int rc = qcom_smem_alloc(&gSmem, &gPart, id, size);
    unlockSmem();
    return rc == QcomSmemExists ? 0 : rc;
}
volatile uint8_t *item(uint16_t id, uint32_t *size) {
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_find(&gSmem, &gPart, id, &at, &bytes)) return nullptr;
    if (size) *size = bytes;
    return gSmemW.va + at;
}

void readCrashReason() {
    QcomSmemPartition global;
    uint32_t at = 0, size = 0;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
        qcom_smem_find(&gSmem, &global, kItemCrash, &at, &size) || !size)
        return;
    char text[80];
    size_t n = 0;
    for (; n < sizeof(text) - 1 && n < size; ++n) {
        const char c = (char)gSmemW.va[at + n];
        if (!c) break;
        text[n] = (c >= 32 && c < 127) ? c : '.';
    }
    text[n] = 0;
    if (n) {
        note("crash: ", text);
        IOLog("[adsp] crash: %s\n", text);
    }
}

void survey() {
    int32_t bits = 0;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, kRemotePid, &gPart)) {
        bits |= 1 << 8;
        const uint16_t ids[5] = {kItemIn, kItemOut, kItemGlinkDesc, kItemGlinkTx, kItemGlinkRx};
        for (unsigned i = 0; i < 5u; ++i)
            if (item(ids[i], nullptr)) bits |= 1 << i;
    }
    QcomSmemPartition global;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) bits |= 1 << 9;
    native_adsp_stats[4] = bits;
    native_adsp_stats[3] = -1;
    if (volatile uint8_t *in = item(kItemIn, nullptr)) {
        QcomSmp2p view = {};
        view.in = reinterpret_cast<volatile uint32_t *>(in);
        view.local_pid = 0;
        view.remote_pid = kRemotePid;
        const int index = qcom_smp2p_check_in(view.in, 0, kRemotePid) ? -1 : qcom_smp2p_find_in(&view, "slave-kernel");
        if (index >= 0) native_adsp_stats[3] = (int32_t)qcom_smp2p_in_value(&view, index);
    }
    const uint32_t up = 0xffffu;
    native_adsp_stats[5] = (rd(gAoss, 0) == 0x4d41494cu ? 1 : 0) << 12 | (rd(gAoss, 0xc) == up) << 8 |
                           (rd(gAoss, 0x24) == up) << 9 | (rd(gAoss, 0x14) == up) << 10 |
                           (rd(gAoss, 0x2c) == up) << 11;
    native_adsp_stats[6] = (int32_t)rd(gRsc, 0);
    readCrashReason();
    IOLog("[adsp] survey items=0x%x slave=%d aoss=0x%x rsc=0x%x\n",
            native_adsp_stats[4], native_adsp_stats[3], native_adsp_stats[5], native_adsp_stats[6]);
}

void service(uint32_t bits);

bool readCmdDb(uint8_t *copy) {
    Window db = {};
    if (!mapWindow(db, kCmdDb, kCmdDbSize)) return false;
    for (uint64_t i = 0; i < kCmdDbSize; i += 4) {
        const uint32_t w = rd(db, i);
        memcpy(copy + i, &w, 4);
    }
    unmap(db);
    return true;
}

QcomRpmhResource gLcx, gLmx;

// Serialize RPMh active TCS 1 votes with Wi-Fi (J716fWifiRpmh.cpp) using pure polling — NEVER
// attach GIC SPI 5 here, because Wi-Fi/USB/Touch poll TCS 0/1 and an unhandled level-triggered
// SPI 5 bit causes an immediate IRQ storm on CPU0!
int vote(uint32_t lcx, uint32_t lmx) {
    const uint32_t addresses[2] = {gLcx.address, gLmx.address}, values[2] = {lcx, lmx};
    bool done = false;
    if (&tb371_rpmh_send_active) {
        done = (tb371_rpmh_send_active(addresses, values, 2u) == 0);
    } else {
        constexpr unsigned kTcs = 1u;
        const uint32_t bit = 1u << kTcs;
        QcomRpmhWrite writes[16], fin[8];
        wr(gRsc, kRscTcs + 0u, rd(gRsc, kRscTcs + 0u) | bit);
        const unsigned preFn = qcom_rpmh_finish(&gLayout, kTcs, fin, 8u);
        for (unsigned i = 0; i < preFn; ++i) wr(gRsc, kRscTcs + fin[i].offset, fin[i].value);
        const unsigned n = qcom_rpmh_active_request(&gLayout, kTcs, addresses, values, 2u, writes, 16u);
        if (!n) return -22;
        for (unsigned i = 0; i < n; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
        for (unsigned i = 0; i < 10000u; ++i) {
            if (rd(gRsc, kRscTcs + gLayout.irq_status) & bit) {
                done = true;
                break;
            }
            IODelay(5);
        }
        const unsigned m = qcom_rpmh_finish(&gLayout, kTcs, fin, 8u);
        for (unsigned i = 0; i < m; ++i) wr(gRsc, kRscTcs + fin[i].offset, fin[i].value);
    }
    native_adsp_stats[15] = (native_adsp_stats[15] & ~0xffff) | (int32_t)(lcx | (lmx << 8) | (done ? 0u : (1u << 15)));
    return 0;
}

struct ScmResult {
    int64_t x0;
    uint64_t x1;
};

ScmResult scm(uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
    ScmResult result = {-1, 0};
    for (unsigned busy = 0; busy < 20u; ++busy) {
        uint64_t function = qcom_scm_fn(QCOM_SCM_SVC_PIL, command), session = 0;
        unsigned resumes = 0;
        for (;;) {
            register uint64_t x0 __asm__("x0") = function, x1 __asm__("x1") = arginfo, x2 __asm__("x2") = a,
                              x3 __asm__("x3") = b, x4 __asm__("x4") = c, x5 __asm__("x5") = 0,
                              x6 __asm__("x6") = session, x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0"
                             : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :
                             : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            result = {(int64_t)x0, x1};
            if ((int64_t)x0 != QCOM_SCM_INTERRUPTED || ++resumes > 100000u) break;
            function = QCOM_SCM_INTERRUPTED;
            session = x6;
        }
        if (result.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    native_adsp_stats[13] = (int32_t)result.x0;
    native_adsp_stats[14] = (int32_t)result.x1;
    return result;
}
bool scmOk(const ScmResult &r) { return r.x0 == 0 && r.x1 == 0; }

void cleanToPoc(const void *start, size_t length) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4) << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1);
         a < reinterpret_cast<uintptr_t>(start) + length; a += line)
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

struct Image {
    void *file;
    uint64_t size;
    QcomMdtImage mdt;
    IOBufferMemoryDescriptor *meta;
};
Image gAdspImage;

int fileRead(void *context, uint64_t offset, void *to, size_t length) {
    return tb371fc_adsp_fw_read(context, offset, to, length);
}
void release(Image &image) {
    if (image.file) tb371fc_adsp_fw_close(image.file);
    if (image.meta) image.meta->release();
    image.file = nullptr;
    image.meta = nullptr;
}
int openImage(Image &image, const char *path) {
    int rc = tb371fc_adsp_fw_open(path, &image.file, &image.size);
    if (rc) {
        image.file = nullptr;
        return rc;
    }
    rc = qcom_mdt_parse(&image.mdt, image.size, fileRead, image.file);
    return rc ? 1000 - rc : 0;
}

int authenticateHeader(Image &image, uint32_t pas, uint64_t base) {
    const uint64_t bytes = qcom_mdt_metadata_size(&image.mdt);
    image.meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
        bytes, 0xfffffffffffff000ull);
    if (!image.meta || image.meta->prepare() != kIOReturnSuccess) return -12;
    uint8_t *va = static_cast<uint8_t *>(image.meta->getBytesNoCopy());
    if (qcom_mdt_metadata(&image.mdt, fileRead, image.file, va, bytes)) return -5;
    cleanToPoc(va, bytes);
    const uint64_t phys = image.meta->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
    IOLog("[adsp] auth meta bytes=%llu pa=0x%llx reloc=%d span=0x%llx\n",
          (unsigned long long)bytes, (unsigned long long)phys, image.mdt.relocatable,
          (unsigned long long)qcom_mdt_span(&image.mdt));
    if (gTracePauses) IOSleep(200);
    if (!scmOk(scm(QCOM_SCM_PAS_INIT_IMAGE, qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), pas, phys, 0)))
        return -1;
    IOLog("[adsp] init_image ok\n");
    if (gTracePauses) IOSleep(200);
    if (image.mdt.relocatable &&
        !scmOk(scm(QCOM_SCM_PAS_MEM_SETUP, qcom_scm_args(3, 0, 0, 0), pas, base, qcom_mdt_span(&image.mdt))))
        return -2;
    IOLog("[adsp] mem_setup ok\n");
    if (gTracePauses) IOSleep(200);
    return 0;
}

int loadSegments(Image &image, uint64_t base, uint64_t size) {
    Window region = {};
    if (!mapWindow(region, base, size, kIOMapWriteCombineCache)) return -12;
    constexpr size_t kChunk = 256u * 1024u;
    uint8_t *bounce = static_cast<uint8_t *>(IOMallocData(kChunk));
    int rc = bounce ? 0 : -12;
    for (unsigned i = 0; !rc && i < image.mdt.count; ++i) {
        const QcomMdtSegment &s = image.mdt.segment[i];
        uint64_t at = 0;
        if (!s.load) continue;
        if (qcom_mdt_place(&image.mdt, i, base, size, &at)) {
            rc = -7;
            break;
        }
        volatile uint8_t *to = region.va + at;
        for (uint64_t done = 0; !rc && done < s.file_size;) {
            const size_t n = s.file_size - done < kChunk ? (size_t)(s.file_size - done) : kChunk;
            if (tb371fc_adsp_fw_read(image.file, s.file_offset + done, bounce, n)) {
                rc = -5;
                break;
            }
            wcCopy(to + done, bounce, n);
            done += n;
        }
        if (!rc && s.memory_size > s.file_size)
            wcZero(to + s.file_size, (size_t)(s.memory_size - s.file_size));
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (bounce) IOFreeData(bounce, kChunk);
    unmap(region);
    return rc;
}

uint32_t gSlave;
bool gHandedOver;
void serviceSmp2p() {
    if (!gP2p.in) {
        if (volatile uint8_t *in = item(kItemIn, nullptr))
            gP2p.in = reinterpret_cast<volatile uint32_t *>(in);
        else
            return;
    }
    uint32_t value = 0, changed = 0;
    if (qcom_smp2p_service(&gP2p, "slave-kernel", &value, &changed)) kickSmp2p();
    gSlave = value;
    native_adsp_stats[3] = (int32_t)value;
    if ((changed & value & kFatal)) readCrashReason();
    if ((value & kHandover) && !gHandedOver) {
        gHandedOver = true;
        vote(0, 0);
    }
}

void applyClients();
void pumpSends();

uint32_t localIntents(const QcomGlinkChannel *c, int busy) {
    const uint32_t count = c->intent_count < QCOM_GLINK_MAX_LOCAL_INTENTS ? c->intent_count : QCOM_GLINK_MAX_LOCAL_INTENTS;
    uint32_t n = 0;
    for (uint32_t k = 0; k < count; ++k)
        if (busy ? c->local[k].busy : c->local[k].advertised) n++;
    return n;
}
uint32_t remoteIntents(const QcomGlinkChannel *c, int busy) {
    uint32_t n = 0;
    for (unsigned k = 0; k < QCOM_GLINK_MAX_REMOTE_INTENTS; ++k)
        if (busy ? c->remote[k].busy : c->remote[k].valid) n++;
    return n;
}
QcomGlinkChannel *channelByName(const char *name) {
    for (unsigned i = 0; i < QCOM_GLINK_MAX_CHANNELS; ++i)
        if (gGlink.channel[i].used && !strncmp(gGlink.channel[i].name, name, QCOM_GLINK_NAME))
            return &gGlink.channel[i];
    return nullptr;
}

void serviceGlink() {
    if (!gGlinkStarted) return;
    if (!gGlink.rx.data) {
        uint32_t size = 0;
        if (volatile uint8_t *rx = item(kItemGlinkRx, &size)) qcom_glink_set_rx(&gGlink, rx, size);
    }
    qcom_glink_poll(&gGlink);
    pumpSends();
    uint32_t up = 0;
    for (unsigned i = 0; i < gClientCount; ++i)
        if (gClients[i].glink && gClients[i].glink->up) up |= 1u << i;
    native_adsp_stats[9] = (int32_t)gGlink.rx_messages;
    native_adsp_stats[10] = (int32_t)gGlink.tx_messages;
    native_adsp_stats[11] = (int32_t)(up | ((uint32_t)gGlink.version_agreed << 14) | ((uint32_t)gGlink.broken << 15));
    native_adsp_stats[12] = (int32_t)gGlink.unknown_opens;
    QcomGlinkChannel *apr = channelByName("apr_audio_svc");
    QcomGlinkChannel *spf = channelByName("adsp_apps");
    native_adsp_glink[0] = (int32_t)gGlink.rx_data;
    native_adsp_glink[1] = (int32_t)gGlink.dropped;
    native_adsp_glink[2] = (int32_t)gGlink.features;
    native_adsp_glink[3] = apr ? (int32_t)localIntents(apr, 0) : -1;
    native_adsp_glink[4] = apr ? (int32_t)localIntents(apr, 1) : -1;
    native_adsp_glink[5] = apr ? (int32_t)remoteIntents(apr, 0) : -1;
    native_adsp_glink[6] = apr ? (int32_t)remoteIntents(apr, 1) : -1;
    for (unsigned k = 0; k < 16u; ++k) native_adsp_glink[7 + k] = (int32_t)gGlink.cmd_hist[k];
    for (unsigned k = 0; k < 4u; ++k) native_adsp_glink[23 + k] = (int32_t)gGlink.rx_first[k];
    native_adsp_glink[27] = (int32_t)gGlink.rx_first_bytes;
    native_adsp_glink[28] = (int32_t)gGlink.unmatched;
    native_adsp_glink[29] = spf ? (int32_t)remoteIntents(spf, 0) : -1;
    native_adsp_glink[30] = spf ? (int32_t)localIntents(spf, 0) : -1;
    native_adsp_glink[31] = spf ? (int32_t)spf->up : -1;
    if (gGlink.unknown_opens && strncmp(native_adsp_text, "crash: ", 7)) {
        note("open: ", gGlink.unknown_names);
        static char shown[sizeof(gGlink.unknown_names)];
        if (strcmp(shown, gGlink.unknown_names)) {
            strlcpy(shown, gGlink.unknown_names, sizeof(shown));
            IOLog("[adsp] open %s\n", shown);
        }
    }
    if (gGlink.version_agreed && native_adsp_stats[0] >= StReady && native_adsp_stats[0] < StGlink) stage(StGlink);
    if (up && native_adsp_stats[0] >= StGlink) stage(StChannel);
}

void service(uint32_t bits) {
    if (bits & kEvAop) qcom_qmp_step(&gQmp);
    if (bits & (kEvSmp2p | kEvGlink)) serviceSmp2p();
    if (bits & (kEvGlink | kEvSend)) {
        applyClients();
        serviceGlink();
    }
}

template <typename F> bool waitUntil(uint32_t ms, F done) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!done()) {
        const uint64_t now = mach_absolute_time();
        if (now >= deadline) return done();
        uint64_t left = 0;
        absolutetime_to_nanoseconds(deadline - now, &left);
        service(waitEvents((uint32_t)(left / 1000000ULL) + 1u));
    }
    return true;
}

void clientState(void *context, QcomGlinkChannel *, int up) {
    ShengAdspChannel *c = static_cast<ShengAdspChannel *>(context);
    if (c->client.state) c->client.state(c->context, up);
}
void clientReceive(void *context, QcomGlinkChannel *, const uint8_t *data, uint32_t length) {
    ShengAdspChannel *c = static_cast<ShengAdspChannel *>(context);
    if (c->client.receive) c->client.receive(c->context, data, length);
}

void applyClients() {
    if (!gGlinkStarted) return;
    const QcomGlinkClient glue = {clientState, clientReceive};
    IOLockLock(gClientLock);
    for (unsigned i = 0; i < gClientCount; ++i) {
        ShengAdspChannel &c = gClients[i];
        if (!c.glink)
            c.glink = qcom_glink_channel(&gGlink, c.name, c.intent_size, c.intent_count, c.storage, &glue, &c, c.initiator);
    }
    IOLockUnlock(gClientLock);
}

void noteChannel(const ShengAdspChannel &c, int rc, uint32_t length) {
    if (strcmp(c.name, "apr_audio_svc")) return;
    if (rc == QcomGlinkOk) native_adsp_audio[0] = native_adsp_audio[0] + 1;
    else if (rc == QcomGlinkAgain) {
        native_adsp_audio[1] = native_adsp_audio[1] + 1;
        native_adsp_audio[7] = (int32_t)length;
    } else native_adsp_audio[2] = native_adsp_audio[2] + 1;
    native_adsp_audio[3] = (int32_t)c.count;
    native_adsp_audio[4] = c.glink->intent_asked;
    int32_t valid = 0, largest = 0;
    for (unsigned k = 0; k < QCOM_GLINK_MAX_REMOTE_INTENTS; ++k) {
        if (c.glink->remote[k].valid) {
            ++valid;
            if ((int32_t)c.glink->remote[k].size > largest) largest = (int32_t)c.glink->remote[k].size;
        }
    }
    native_adsp_audio[5] = valid;
    native_adsp_audio[6] = largest;
    native_adsp_audio[8] = c.glink->lcid;
    native_adsp_audio[9] = c.glink->rcid;
    native_adsp_audio[10] = c.glink->open_acked;
    native_adsp_audio[11] = c.glink->remote_open;
    native_adsp_audio[12] = (int32_t)gGlink.unmatched;
    native_adsp_audio[13] = (int32_t)(gGlink.last_unmatched_cid | ((uint32_t)gGlink.last_unmatched_cmd << 16));
}

void pumpSends() {
    for (unsigned i = 0; i < gClientCount; ++i) {
        ShengAdspChannel &c = gClients[i];
        if (!c.glink || !c.glink->up) {
            if (c.glink && c.count) noteChannel(c, QcomGlinkNotOpen, 0);
            continue;
        }
        for (;;) {
            IOLockLock(gClientLock);
            if (!c.count) {
                IOLockUnlock(gClientLock);
                break;
            }
            Message *m = &c.queue[c.head];
            IOLockUnlock(gClientLock);
            const int rc = qcom_glink_send(&gGlink, c.glink, m->data, m->length);
            noteChannel(c, rc, m->length);
            if (rc != QcomGlinkOk) break;
            IOLockLock(gClientLock);
            c.head = (c.head + 1u) % kQueue;
            c.count--;
            IOLockUnlock(gClientLock);
        }
    }
}

bool attachIrqs() {
    if (!armcpu_spi_attach) return false;
    // Drain any stale IPCC signals before enabling GIC SPI 229.
    for (unsigned n = 0; n < 32u; ++n) {
        const uint32_t id = rd(gIpcc, QCOM_IPCC_RECV_ID);
        if (id == QCOM_IPCC_NONE) break;
        wr(gIpcc, QCOM_IPCC_RECV_CLEAR, id);
    }
    int rc = 0;
    for (unsigned tries = 0;; ++tries) {
        rc = armcpu_spi_attach(32u + kSpiIpcc, false, ipccIrq, nullptr, nullptr, nullptr);
        if (rc != kIOReturnNotReady || tries == 240u) break;
        IOSleep(250);
    }
    if (rc) {
        fail(StDoorbells, rc);
        return false;
    }
    const uint32_t enable[3] = {
        qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P),
        qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP),
        qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP),
    };
    for (uint32_t id : enable) wr(gIpcc, QCOM_IPCC_RECV_ENABLE, id);
    return true;
}

int openPair(Image &adsp, const char *source, char *path, size_t size) {
    snprintf(path, size, !strcmp(source, "modem:") ? "%sadsp" : "%s/adsp.mbn", source);
    return openImage(adsp, path);
}

int openFirmware(Image &adsp, char *path, size_t size, const char *chosen) {
    static const uint32_t pauses[] = {1, 2, 4, 8, 16, 30, 30, 30};
    const char *sources[3] = {"modem:", "/private/var/firmware/qcom/sm8250/tb371fc", "/private/var/ngpu/fw"};
    const unsigned count = chosen ? 1u : 3u;
    if (chosen) sources[0] = chosen;
    int rc = 0;
    for (unsigned i = 0;; ++i) {
        int first = 0;
        for (unsigned s = 0; s < count; ++s) {
            rc = openPair(adsp, sources[s], path, size);
            if (!rc) return 0;
            if (!s) first = rc;
            if (rc != ENOENT && rc != ENXIO && rc != EIO) return rc;
        }
        rc = first;
        if (i == sizeof(pauses) / sizeof(pauses[0])) return rc;
        IOSleep(pauses[i] * 1000u);
    }
}

void shutdownDsp() { (void)scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), kPasAdsp, 0, 0); }

void traceStep(const char *what) {
    IOLog("[adsp] -> %s\n", what);
    if (gTracePauses) IOSleep(200);
}

bool start() {
    char dir[80] = "";
    const bool chosen = (PE_parse_boot_argn("tb371-adsp-fw", dir, sizeof(dir)) && dir[0]) ||
                        (PE_parse_boot_argn("sheng-adsp-fw", dir, sizeof(dir)) && dir[0]);
    char path[112];
    Image &adsp = gAdspImage;
    traceStep("openFirmware");
    int rc = openFirmware(adsp, path, sizeof(path), chosen ? dir : nullptr);
    if (rc) {
        note("fw: ", path);
        fail(StFirmware, rc);
        return false;
    }
    native_adsp_stats[7] = (int32_t)(adsp.size >> 10);
    IOLog("[adsp] fw %s size=%dK\n", path, native_adsp_stats[7]);
    stage(StFirmware);
    if (native_adsp_stats[3] > 0) {
        fail(StFirmware, -114);
        release(adsp);
        return false;
    }

    traceStep("allocSmp2p");
    if ((rc = allocItem(kItemOut, QCOM_SMP2P_ITEM_BYTES))) {
        fail(StSmp2p, rc);
        release(adsp);
        return false;
    }
    qcom_smp2p_init_out(&gP2p, reinterpret_cast<volatile uint32_t *>(item(kItemOut, nullptr)), 0, kRemotePid);
    gStopEntry = qcom_smp2p_add_entry(&gP2p, "master-kernel");
    stage(StSmp2p);
    traceStep("attachIrqs");
    if (!attachIrqs()) {
        release(adsp);
        return false;
    }
    kickSmp2p();
    stage(StDoorbells);

    traceStep("qmpHandshake");
    qcom_qmp_init(&gQmp, reinterpret_cast<volatile uint32_t *>(gAoss.va), 0x400, kickAop, nullptr);
    for (int phase = 0; phase < 4 && qcom_qmp_step(&gQmp) > 0 && gQmp.state != QcomQmpOpen; ++phase)
        (void)waitUntil(1000, [] { return qcom_qmp_step(&gQmp) == QcomQmpOpen || gQmp.state < 0; });
    native_adsp_stats[5] = (native_adsp_stats[5] & ~0xff) | (gQmp.state & 0xff);
    if (gQmp.state != QcomQmpOpen) {
        fail(StLoadState, gQmp.state);
        release(adsp);
        return false;
    }
    traceStep("qmpLoadState");
    qcom_qmp_send(&gQmp, "{class: image, res: load_state, name: adsp, val: on}");
    if (!waitUntil(1000, [] { return qcom_qmp_step(&gQmp) == QcomQmpOpen; })) {
        qcom_qmp_abandon(&gQmp);
        fail(StLoadState, -60);
        release(adsp);
        return false;
    }
    stage(StLoadState);

    traceStep("rpmhVote");
    struct CmdDbCopy {
        uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
        ~CmdDbCopy() {
            if (bytes) IOFreeData(bytes, kCmdDbSize);
        }
    } copy;
    uint8_t *const db = copy.bytes;
    uint32_t lcx = 0, lmx = 0;
    if (!db || !readCmdDb(db) || qcom_cmd_db_find(db, kCmdDbSize, "lcx.lvl", &gLcx) ||
        qcom_cmd_db_find(db, kCmdDbSize, "lmx.lvl", &gLmx) ||
        qcom_rpmh_level_index(&gLcx, 0xffffffffu, &lcx) || qcom_rpmh_level_index(&gLmx, 0xffffffffu, &lmx)) {
        fail(StRails, -2);
        release(adsp);
        return false;
    }
    if ((rc = vote(lcx, lmx))) {
        fail(StRails, rc);
        release(adsp);
        return false;
    }
    stage(StRails);

    traceStep("authHeader");
    if ((rc = authenticateHeader(adsp, kPasAdsp, kAdspBase))) {
        fail(StLoaded, rc);
        vote(0, 0);
        release(adsp);
        return false;
    }
    traceStep("loadSegments");
    if ((rc = loadSegments(adsp, kAdspBase, kAdspSize))) {
        fail(StLoaded, rc);
        vote(0, 0);
        release(adsp);
        return false;
    }
    stage(StLoaded);
    traceStep("authAndReset");
    const uint64_t began = mach_absolute_time();
    if (!scmOk(scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasAdsp, 0, 0))) {
        fail(StStarted, -3);
        vote(0, 0);
        release(adsp);
        return false;
    }
    stage(StStarted);
    traceStep("waitReady");
    const bool ready = waitUntil(5000, [] { return (gSlave & (kReady | kFatal)) != 0; });
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
    native_adsp_stats[8] = (int32_t)(ns / 1000000ULL);
    release(adsp);
    if (!ready || (gSlave & kFatal)) {
        readCrashReason();
        fail(StReady, ready ? -5 : -60);
        shutdownDsp();
        if (!gHandedOver) vote(0, 0);
        return false;
    }
    IOLog("[adsp] ready in %d ms (slave=0x%x)\n", native_adsp_stats[8], gSlave);
    stage(StReady);
    return true;
}

bool startGlink() {
    int rc = allocItem(kItemGlinkDesc, 32);
    if (!rc) rc = allocItem(kItemGlinkTx, kGlinkFifo);
    uint32_t size = 0;
    volatile uint8_t *desc = item(kItemGlinkDesc, nullptr), *txf = item(kItemGlinkTx, &size);
    if (rc || !desc || !txf) {
        fail(StGlink, rc ? rc : -2);
        return false;
    }
    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    const QcomGlinkFifo tx = {&d[1], &d[0], txf, size}, rx = {&d[3], &d[2], nullptr, 0};
    qcom_glink_init(&gGlink, tx, rx, kickGlink, nullptr);
    gGlinkStarted = true;
    applyClients();
    serviceGlink();
    return true;
}

void adspThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "tb371-adsp");
    const unsigned mode = parseAdspMode();
    if (!mapWindow(gSmemW, kSmem, kSmemSize) || !mapWindow(gMutex, kMutex, 0x1000) ||
        !mapWindow(gIpcc, kIpcc, 0x1000) || !mapWindow(gAoss, kAoss, 0x1000) ||
        !mapWindow(gRsc, kRscDrv, 0x10000)) {
        fail(StMapped, -12);
        return;
    }
    gSmem = {gSmemW.va, (uint32_t)kSmemSize};
    gLayout = qcom_rsc_layout(rd(gRsc, 0));
    stage(StMapped);
    survey();
    stage(StSurveyed);
    if (mode < 2u) {
        gTracePauses = true;
        while (!__atomic_load_n(&gStartRequested, __ATOMIC_ACQUIRE)) {
            IOSleep(50);
        }
        sheng_qrtr_start();
    } else if (mode >= 3u) {
        gTracePauses = true;
    }
    __atomic_store_n(&gStartBegun, 1u, __ATOMIC_RELEASE);
    if (!start()) return;
    traceStep("startGlink");
    if (!startGlink()) return;
    for (;;) {
        bool pending = false;
        for (unsigned i = 0; i < gClientCount; ++i) pending |= gClients[i].count != 0;
        service(waitEvents(pending ? 1000u : 3600u * 1000u) | (pending ? kEvSend : 0u));
    }
}
}  // namespace

extern "C" bool tb371fc_adsp_trigger_start(void) {
    if (native_adsp_stats[0] != StSurveyed) return false;
    if (__atomic_exchange_n(&gStartRequested, 1u, __ATOMIC_ACQ_REL)) return false;
    return true;
}

extern "C" ShengAdspChannel *sheng_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count,
                                                int initiator, const ShengAdspClient *client, void *context) {
    if (!gClientLock || !name || !client || !intent_size || !intent_count ||
        intent_count > QCOM_GLINK_MAX_LOCAL_INTENTS)
        return nullptr;
    uint8_t *storage = static_cast<uint8_t *>(IOMallocData((vm_size_t)intent_size * intent_count));
    Message *queue = static_cast<Message *>(IOMallocData(sizeof(Message) * kQueue));
    IOLockLock(gClientLock);
    ShengAdspChannel *c = (gClientCount < kClients && storage && queue) ? &gClients[gClientCount] : nullptr;
    if (c) {
        *c = {};
        strlcpy(c->name, name, sizeof(c->name));
        c->intent_size = intent_size;
        c->intent_count = intent_count;
        c->initiator = initiator;
        c->client = *client;
        c->context = context;
        c->storage = storage;
        c->queue = queue;
        __atomic_store_n(&gClientCount, gClientCount + 1u, __ATOMIC_RELEASE);
    }
    IOLockUnlock(gClientLock);
    if (!c) {
        if (storage) IOFreeData(storage, (vm_size_t)intent_size * intent_count);
        if (queue) IOFreeData(queue, sizeof(Message) * kQueue);
        return nullptr;
    }
    wake(kEvSend);
    return c;
}

extern "C" int sheng_adsp_send(ShengAdspChannel *c, const void *data, uint32_t length) {
    if (!c || !data || !length) return -2;
    if (length > SHENG_ADSP_MAX_MESSAGE) return -1;
    IOLockLock(gClientLock);
    if (c->count == kQueue) {
        IOLockUnlock(gClientLock);
        return -1;
    }
    Message &m = c->queue[(c->head + c->count) % kQueue];
    memcpy(m.data, data, length);
    m.length = length;
    c->count++;
    IOLockUnlock(gClientLock);
    wake(kEvSend);
    return 0;
}

extern "C" void tb371fc_adsp_probe(void) {
    const unsigned mode = parseAdspMode();
    if (!mode || native_adsp_stats[0]) return;
    gClientLock = IOLockAlloc();
    if (gClientLock && mode >= 2u) sheng_qrtr_start();
    thread_t thread = nullptr;
    if (!gClientLock || kernel_thread_start(adspThread, nullptr, &thread) != KERN_SUCCESS) {
        fail(StMapped, -7);
        return;
    }
    thread_deallocate(thread);
}

extern "C" void tb371fc_adsp_snapshot(char *out, size_t cap) {
    if (!out || !cap) return;
    snprintf(out, cap,
             "adsp: stage=%d err=%d irq=%d slave=0x%x items=0x%x qmp=0x%x fw=%dK ready=%dms "
             "glink_rx=%d tx=%d link=0x%x scm=%d/%d qrtr=%d/%d/%d note=[%s]",
             native_adsp_stats[0], native_adsp_stats[1], native_adsp_stats[2], native_adsp_stats[3],
             native_adsp_stats[4], native_adsp_stats[5], native_adsp_stats[7], native_adsp_stats[8],
             native_adsp_stats[9], native_adsp_stats[10], native_adsp_stats[11],
             native_adsp_stats[13], native_adsp_stats[14],
             native_qrtr_stats[0], native_qrtr_stats[6], native_qrtr_stats[7],
             native_adsp_text[0] ? native_adsp_text : "-");
}
