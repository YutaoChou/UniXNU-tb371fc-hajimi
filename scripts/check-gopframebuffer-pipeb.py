#!/usr/bin/env python3
"""Run the fb-pipe pipeline's code in a model of the display's swap flow, and fail on the first broken invariant.

Usage: check-gopframebuffer-pipeb.py <NativeLegacyDisplay.cpp patched by patch-gopframebuffer-pipeb.py> [--seed N]

The pipeline's state, methods, latch poll, kick loop, completion, retirement and cancel lines are taken verbatim from the
patched file; everything around them (the family's swap queue, the compositor, the GPU client, the display engine's latch,
the timers) is a single-threaded discrete-event model with the same call shapes as the real ones. Each scenario submits
frames until it has shown `frames` of them or the model's clock runs out, and after every event these hold:

  - one copy in flight at a time, and the bookkeeping names exactly the frames being copied, ready, pending;
  - a copy never starts into the frame the engine scans, the one it is about to scan, or one that is not free;
  - the frame the engine scans is held (pending or shown) from its latch to the next one;
  - frames reach the panel in the order the compositor submitted them, and none twice;
  - the gate (`transferred`) is closed only while something of a swap the family still holds is in flight, and no
    full frame is drawn into the boot memory by the CPU (the 150-300 ms path) while the pipeline is mapped;
  - no frame stays unresolved: every submitted frame is shown, superseded by a newer one before its latch, or lost
    through a counted failure, timeout or cancel.

Scenarios: steady state (and the same without fb-pipe, to see the gain), the family refusing the completion at the take
(the pipeline must then turn itself off and give the gate's pace back), random refusals, lost copies, a client that hangs
until the watchdog turns the pipeline off, a client that comes late or never, no presenter, half-float frames in between,
the family cancelling its swaps, slow and long copies, a slow and a fast compositor, blank swaps in between, and a display
engine that cannot scan the private frames (the frames must then still reach the panel, by the copy to the boot memory, and
nothing may be offered to the client). Needs clang++.
"""
import subprocess
import sys
import tempfile
from pathlib import Path

src = Path(sys.argv[1]).read_text(encoding='utf-8')
seed = sys.argv[sys.argv.index('--seed') + 1] if '--seed' in sys.argv else '1'


def between(start: str, end: str) -> str:
    """The text from `start` (inclusive) to the end of the first `end` after it; both must be there exactly once."""
    if src.count(start) != 1 or src.count(end) != 1:
        raise SystemExit(f'check-pipeb: anchor found {src.count(start)}/{src.count(end)} times: {start[:60]!r} / {end[:60]!r}')
    at = src.index(start)
    return src[at:src.index(end, at) + len(end)]


blocks = {
    'STATE': between('    // fb-pipe=1: the GPU client copies', 'pipeTimeouts=0,pipeUnretired=0,pipeTakes=0,pipeTimeoutRun=0;\n'),
    'METHODS': between('    // ---- fb-pipe: the frame pipeline', '    // Back to the boot loader\'s memory'),
    'LATCH': between('    void latchTick() {\n', '        if(pipeReady>=0){pipeFlip(pipeReady);kickSwapQueue();}\n    }\n'),
    'KICK': between('    bool kicking=false,rekick=false;\n', '        kicking=false;\n    }\n').replace(' override', ''),
    'FINISH': between('    void finishGpuSwap(int status) {\n',
                      '        native_legacy_gpu_fallback_observed(status);\n        transferred=false;gpuBypass=true;kickSwapQueue();\n    }\n'),
    'RETIRE': between('    bool retireSwap(const OriginalLegacySwapRequest *request,bool force) {\n',
                      '        transferred=false;\n        kickSwapQueue();\n    }\n'),
    'TOBOOT': between('    void directToBoot() {\n', 'native_legacy_direct[8]=native_legacy_direct[8]+1;\n    }\n'),
    'CANCEL': between('        heldRequest=nullptr;heldSurface=nullptr;heldMemory=nullptr;pipeBypassRequest=nullptr;\n',
                      'if(pipeFill<0 && pipeTimer)pipeTimer->cancelTimeout();if(pipeFill>=0)gpuRequest=pipeSwap[pipeFill];\n'),
    'WAIT_LINE': between('        // fb-pipe: a copy in flight or a pipeline flip latching ends with a kick of the queue;',
                         '        if(pipeFill>=0 || pipeLatching) {pipeWaits=pipeWaits+1;stat(2);return;}\n'),
    'OFFER_LINE': between('        if(!half && offerPipe(request,', 'video.v_rowBytes))return;\n'),
    'OWN_OFFER_LINE': between('        if(!gpuBypass && !pipeMemory && !native_legacy_pipe_slots() && native_legacy_gpu_offer(this,memory,',
                              'NGP_BGRX8888)) {\n'),
}

MODEL = r'''
// The model everything verbatim runs in.
#include <algorithm>
#include <deque>
#include <functional>
#include <memory>
#include <random>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

typedef int IOReturn;
enum {kIOReturnSuccess=0,kIOReturnError=1,kIOReturnNotReady=2,kIOReturnTimeout=3,kIOReturnBadArgument=4,kIOReturnNoMemory=5,
      kIOReturnAborted=6};
typedef unsigned long IOByteCount;
typedef unsigned int IOOptionBits;
typedef unsigned long long addr64_t;
#define kIOMemoryMapperNone 0x400u
#define kIOMapAnywhere 1u
#define kIOMapReadOnly 0x10u
#define kIOMapCopybackCache 0x40u
#define kIODirectionInOut 3
#define OSSafeReleaseNULL(x) do{if(x){(x)->release();x=nullptr;}}while(0)
enum {NGP_BGRX8888=1,GpuTraceDisplayLatch=1};
struct PE_Video {uint64_t v_baseAddr;uint32_t v_rowBytes,v_width,v_height,v_depth,v_rotate;};
template<typename... A> void gpuTraceEvent(A...){}
inline void flush_dcache64(addr64_t,unsigned,bool) {}

// ---- the clock and the event queue (one thread, as the display's work loop)
static uint64_t g_now=0,g_order=0;
struct Ev {uint64_t at,order;std::function<void()> run;bool cancelled=false,ran=false;};
static std::vector<std::shared_ptr<Ev>> g_events;
static std::shared_ptr<Ev> after(uint64_t delay,const std::function<void()> &run) {
    auto e=std::make_shared<Ev>(Ev{g_now+delay,g_order++,run,false,false});g_events.push_back(e);return e;
}
static bool fireOne() {
    std::shared_ptr<Ev> best;
    for(auto &e:g_events)if(!e->cancelled && !e->ran && (!best || e->at<best->at))best=e;
    if(!best)return false;
    best->ran=true;g_now=best->at;best->run();
    for(size_t i=0;i<g_events.size();)if(g_events[i]->ran || g_events[i]->cancelled)g_events.erase(g_events.begin()+i);else ++i;
    return true;
}
static uint64_t mach_absolute_time() {return g_now;}
static void absolutetime_to_nanoseconds(uint64_t a,uint64_t *ns) {*ns=a;}

// ---- what the run is told to do
struct Scenario {
    const char *name;
    bool fbPipe=true,direct=true,presenter=true;
    unsigned clientStart=1;       // the GPU client serves from this submitted frame on
    double retireFail=0;          // share of the completions asked at the take that the family refuses at random
    bool refuseAtTake=false;      // the family refuses every completion asked at the take and accepts the one at the latch
    double copyFail=0;            // share of copies the client loses
    uint64_t copyMinNs=1000000,copyMaxNs=4000000,renderNs=11000000;
    unsigned halfEvery=0;         // every n-th frame is half float
    unsigned hangAt=0;            // from this submitted frame on the client takes every offer and completes it 600 ms later
    unsigned cancelEvery=0;       // the family cancels its swaps every n shown frames
    unsigned blankEvery=0;        // every n-th submitted frame is a blank swap (the lock screen's black: no surface)
    bool unmappable=false;        // the display engine's window cannot take the private frames (no direct scanout either)
    unsigned frames=1200;
};
static Scenario S;
static std::mt19937_64 g_rng;

// ---- the last steps, printed when an invariant breaks
static std::vector<std::string> g_trace;
#define TRACE(...) do{char line_[160];snprintf(line_,sizeof(line_),"%8.3f ",g_now/1e6);size_t used_=strlen(line_); \
    snprintf(line_+used_,sizeof(line_)-used_,__VA_ARGS__);size_t end_=strlen(line_);if(end_<sizeof(line_)-1){line_[end_]='\n';line_[end_+1]=0;} \
    g_trace.push_back(line_);if(g_trace.size()>90)g_trace.erase(g_trace.begin());}while(0)

// ---- the boot log, kept to be printed when an invariant breaks
static char g_log[1<<16];
static void IOLog(const char *format,...) {
    va_list ap;va_start(ap,format);const size_t used=strlen(g_log);
    vsnprintf(g_log+used,sizeof(g_log)-used-1,format,ap);va_end(ap);
}
static void fail(const char *why) {
    fprintf(stderr,"FAIL %s at %.3f ms: %s\n",S.name,g_now/1e6,why);
    for(auto &line:g_trace)fputs(line.c_str(),stderr);
    fputs(g_log,stderr);exit(1);
}

// ---- stand-ins with the real call shapes
static const uint64_t kFrameBytes=11776ull*1840;
struct OSObject {int refs=1;void release(){if(!--refs)delete this;}void retain(){++refs;}};   // libkern OSObject.h: both return void
struct IOMemoryMap : OSObject {uint64_t getPhysicalAddress()const{return 0x9c000000ull;}void *getVirtualAddress()const{return (void *)0x9c000000ull;}unsigned getLength()const{return unsigned(kFrameBytes);}};
struct IOMemoryDescriptor : OSObject {
    explicit IOMemoryDescriptor(uint64_t frames):frames(frames){}
    uint64_t frames;   // 1: the firmware scanout; 2: the pipeline's private frames
    unsigned getLength()const{return unsigned(kFrameBytes*frames);}
    addr64_t getPhysicalSegment(IOByteCount offset,IOByteCount *length,unsigned) {
        if(offset>=getLength())return 0;
        *length=4096-(offset&4095);return 0x40000000ull+offset;   // one page at a time
    }
    IOReturn prepare(int) {return 0;}
    IOReturn complete(int=0) {return 0;}
    IOMemoryMap *map(IOOptionBits) {return new IOMemoryMap;}
    uint64_t getPhysicalAddress()const{return 0x9c000000ull;}
    void *getVirtualAddress()const{return (void *)0x9c000000ull;}
};
struct IOTimerEventSource : OSObject {
    using Action=void(*)(OSObject *,IOTimerEventSource *);
    OSObject *owner=nullptr;Action action=nullptr;std::shared_ptr<Ev> armed;
    static IOTimerEventSource *timerEventSource(OSObject *o,Action a) {auto t=new IOTimerEventSource;t->owner=o;t->action=a;return t;}
    IOReturn setTimeoutUS(unsigned us) {
        if(armed)armed->cancelled=true;
        armed=after(uint64_t(us)*1000,[this]{armed=nullptr;action(owner,this);});return 0;
    }
    void cancelTimeout() {if(armed){armed->cancelled=true;armed=nullptr;}}
};
struct IOWorkLoop : OSObject {IOReturn addEventSource(OSObject*){return 0;}IOReturn removeEventSource(OSObject*){return 0;}};

// ---- the family's queue, the compositor, the GPU client, the engine
enum End {Stuck,Shown,Superseded,Cancelled};   // a completed frame that was neither shown nor superseded is lost
struct Req {uint32_t seq;bool half,blank;End end=Stuck;bool completed=false;};
typedef Req OriginalLegacySwapRequest;
static std::deque<Req *> g_family;        // pending swaps, head first
static Req *g_current=nullptr;            // from activateOnlyPendingSwap to completeCurrentSwap
static std::vector<Req *> g_all;
static uint32_t g_submitted=0;
static bool g_offerOutstanding=false;     // the presenter takes one offer at a time
static uint64_t g_scannedIova=0x9c000000ull;
static std::vector<uint32_t> g_shown;     // the frames the engine latched, in order
static uint32_t g_fallbacks=0,g_cpuFrames=0;   // frames the display drew into the boot memory with the CPU (150-300 ms each on the device)
static volatile uint32_t native_legacy_direct[14],native_legacy_swapstat[16],native_legacy_formats[12];
static volatile uint32_t native_legacy_early_retires=0,native_legacy_early_failures=0;
static void native_legacy_gpu_fallback_observed(int) {g_fallbacks++;}
static void native_legacy_transfer_observed(IOReturn,const void *,uint64_t) {}
static void native_legacy_swap_stage(unsigned) {}
static void native_legacy_retirement_observed(void *) {}
static uint32_t halfOfferFormat() {return 2;}
static bool PE_parse_boot_argn(const char *name,void *out,unsigned size) {
    unsigned value=0;
    if(!strcmp(name,"fb-pipe"))value=S.fbPipe?1u:0u;
    // board.toml's kernel arguments: the direct scanout, the transfer and its CPU completion (offline-legacy-cpu-present=1 is
    // what lets the copy to the boot memory complete a swap), and the default early retirement of the display's own GPU copy.
    else if(!strcmp(name,"dpu-scanout") || !strcmp(name,"offline-legacy-transfer") || !strcmp(name,"offline-legacy-cpu-present") ||
            !strcmp(name,"early-retire"))value=1;
    else return false;
    if(size==sizeof(value))*(unsigned *)out=value;
    return true;
}
class NativeLegacyDisplay;
static NativeLegacyDisplay *g_display=nullptr;
static void engineLatched(uint64_t iova,Req *frame);
static Req *g_bootFrame=nullptr;         // the frame the CPU copy drew into the boot memory
static void submitFrame();
bool native_legacy_gpu_offer(void *display,IOMemoryDescriptor *memory,uint64_t stride,uint32_t width,uint32_t height,uint32_t format);
IOMemoryDescriptor *native_legacy_pipe_memory(void);
unsigned native_legacy_pipe_slots(void);
uint32_t native_ufs_dpu_map(unsigned slot,const uint64_t *pages,unsigned count);

struct IOMobileFramebufferLegacy {static void completeCurrentSwap();};

// ---- the display: the patched code verbatim, in the real call shapes
class NativeLegacyDisplay : public OSObject {
    static constexpr uint32_t kVig[2]={0x4000,0x6000},kCtlFlush=0x1018,kBootIova=0x9c000000U,kBootStride=0x2e00;
    volatile uint32_t mdpWords[0x2000/4]={};
    volatile uint32_t *mdp=mdpWords;
    IOMemoryDescriptor *bootMapping=nullptr;
    IOMemoryMap *mdpMap=nullptr;
    IOTimerEventSource *latchTimer=nullptr,*fenceTimer=nullptr;
    const OriginalLegacySwapRequest *latchRequest=nullptr;
    int shownSlot=-1,pendingSlot=-1,shownStride=0;
    uint32_t lastLatchUs=0;
    uint64_t latchStart=0;
    bool directOn=false,directBoot=true,shadowValid=false,transferred=false,gpuBypass=false,gpuRetired=false;
    const OriginalLegacySwapRequest *validated[8]={};
    const OriginalLegacySwapRequest *gpuRequest=nullptr;
    uint64_t gpuTraceRequest=0,gpuLength=0,traceRequestIds[8]={},traceNextRequest=0,validatedAt[8]={};
    bool flipRetired=false;
    const OriginalLegacySwapRequest *heldRequest=nullptr;OSObject *heldSurface=nullptr;IOMemoryDescriptor *heldMemory=nullptr;
    unsigned flipRetireOff=0;
    uint64_t directPagesStore[8192],*directPages=directPagesStore;
    std::shared_ptr<Ev> engineLatching;
    Req *g_flipping=nullptr;   // the frame of the last flip, until the engine latched or replaced it
    static void latchFired(OSObject *owner,IOTimerEventSource *) {g_display->traceLatch();static_cast<NativeLegacyDisplay *>(owner)->latchTick();}
    static void fenceFired(OSObject *,IOTimerEventSource *) {}
    void traceLatch() {TRACE("poll flush=%u latching=%d pending=%d",mdp[kCtlFlush/4],pipeLatching,pipePending);}
    static uint64_t nowUs() {return g_now/1000;}
    bool isValidated(const OriginalLegacySwapRequest *r) const {return r && std::find(validated,validated+8,r)!=validated+8;}
    void removeValidated(const OriginalLegacySwapRequest *r) {for(unsigned i=0;i<8;++i)if(validated[i]==r){validated[i]=nullptr;validatedAt[i]=0;traceRequestIds[i]=0;}}
    uint64_t traceId(const OriginalLegacySwapRequest *r) {for(unsigned i=0;i<8;++i)if(validated[i]==r){if(!traceRequestIds[i])traceRequestIds[i]=++traceNextRequest;return traceRequestIds[i];}return 0;}
    unsigned validatedCount() const {unsigned n=0;for(auto e:validated)if(e)++n;return n;}
    void stat(unsigned i) {native_legacy_swapstat[i]=native_legacy_swapstat[i]+1;}
    void note(unsigned,int,const OriginalLegacySwapRequest *) {}
    static void countFormat(unsigned i) {native_legacy_formats[i]=native_legacy_formats[i]+1;}
    void armVsync() {}
    const OriginalLegacySwapRequest *pendingSwapRequest() const {return g_family.empty()?nullptr:g_family.front();}
    // The family's answer: the head becomes the current swap, unless the scenario has it refuse.
    bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *r) {
        if(!r || g_current || g_family.empty() || g_family.front()!=r)return false;
        // The family completes a swap at the latch (every baseline frame goes that way); what it may refuse is the early one,
        // asked while the frame is being copied.
        if(pipeFill>=0 && (S.refuseAtTake || (S.retireFail && std::uniform_real_distribution<double>(0,1)(g_rng)<S.retireFail)))return false;
        g_current=const_cast<Req *>(r);return true;
    }
    void tripBreaker(unsigned) {}
    void flipHeld() {}
    void getDisplayDimensions(uint32_t *w,uint32_t *h) {*w=2944;*h=1840;}
    IOWorkLoop *getWorkLoop() {return nullptr;}
    void flip(uint32_t iova,uint32_t stride) {
        shownStride=stride;
        for(uint32_t vig:kVig){mdp[(vig+0x14)/4]=iova;mdp[(vig+0x24)/4]=stride&0xffff;}
        mdp[kCtlFlush/4]=0x3;
        TRACE("flip iova=%#x latchRequest=%d",iova,latchRequest!=nullptr);
        // The engine latches what was written at its next refresh, within one 120 Hz period; a later write replaces it.
        Req *frame=nullptr;
        for(unsigned k=0;k<kPipeSlots;++k)if(pipeIova[k] && pipeIova[k]==iova)frame=const_cast<Req *>(pipeSwap[k]);
        if(iova>=0x10000000u && iova<0x18000000u)frame=const_cast<Req *>(directReq[(iova-0x10000000u)/0x2000000u]);
        // The boot memory is flipped to before the CPU draws the frame into it, so it shows whichever frame was drawn last.
        const bool boot=iova==kBootIova;
        if(g_flipping && g_flipping->end==Stuck)g_flipping->end=Superseded;   // a newer frame was written over its flip
        g_flipping=boot?g_bootFrame:frame;
        if(engineLatching)engineLatching->cancelled=true;
        const uint64_t wait=std::uniform_int_distribution<uint64_t>(0,8333333)(g_rng);
        engineLatching=after(wait,[this,iova,frame,boot]{mdp[kCtlFlush/4]&=~0x3u;engineLatched(iova,boot?g_bootFrame:frame);});
    }
public:
    const OriginalLegacySwapRequest *directReq[4]={};   // the direct slots' frames (the model's directSlot)
    void addValidated(const OriginalLegacySwapRequest *r) {
        if(isValidated(r))return;
        for(unsigned i=0;i<8;++i)if(!validated[i]){validated[i]=r;validatedAt[i]=nowUs();return;}
    }
    bool flipFrame(const OriginalLegacySwapRequest *request,OSObject *,IOMemoryDescriptor *,uint64_t sourceStride,bool) {
        int slot=-1;
        for(int k=0;k<4;++k)if(k!=shownSlot && k!=pendingSlot){slot=k;break;}
        if(slot<0)return false;
        directReq[slot]=request;
        native_legacy_swap_stage(1);pipeScanning=false;
        flip(0x10000000u+uint32_t(slot)*0x2000000u,uint32_t(sourceStride));directBoot=false;
        native_legacy_direct[0]=native_legacy_direct[0]+1;countFormat(5);stat(9);
        shadowValid=false;pendingSlot=slot;latchRequest=request;transferred=true;
        latchStart=mach_absolute_time();latchTimer->setTimeoutUS(500);
        return true;
    }
__STATE__
__METHODS__
__LATCH__
__KICK__
__FINISH__
__RETIRE__
__TOBOOT__
    // The kick, in the real order: the wait for what the pipeline has in flight, the blank frame, the pipeline, the direct
    // flip, then the boot memory with the display's own GPU copy or the CPU copy. The half-float diagnostics are left out; a
    // half frame never goes to the pipeline.
    void kickOnce() {
        stat(1);
        if(transferred){stat(2);TRACE("kick: gate closed, head=%u",g_family.empty()?0:g_family.front()->seq);return;}
        const OriginalLegacySwapRequest *request=pendingSwapRequest();
        if(!request || !isValidated(request)){stat(4);return;}
__WAIT_LINE__
        TRACE("kick frame %u half=%d blank=%d fill=%d ready=%d pending=%d shown=%d slots=%u/%u latchRequest=%d boot=%d",
              const_cast<Req *>(request)->seq,const_cast<Req *>(request)->half,const_cast<Req *>(request)->blank,pipeFill,pipeReady,pipePending,pipeShown,
              pipeState[0],pipeState[1],latchRequest!=nullptr,directBoot);
        const bool half=const_cast<Req *>(request)->half;
        if(const_cast<Req *>(request)->blank) {
            // Validated blank swap (all layers disabled over black): the boot memory is scanned and filled black, and the swap completes at once.
            g_bootFrame=const_cast<Req *>(request);
            directToBoot();
            shadowValid=false;transferred=true;
            native_legacy_transfer_observed(kIOReturnSuccess,request,0);
            TRACE("blank frame %u to the boot memory",const_cast<Req *>(request)->seq);
            finishTransfer(request);
            return;
        }
        OSObject *surface=nullptr;IOMemoryDescriptor *memory=nullptr;
        PE_Video video={};video.v_rowBytes=11776;
        const uint64_t sourceStride=11776,length=kFrameBytes;const uint32_t width=2944,height=1840;
__OFFER_LINE__
        if(directOn && !half && !gpuBypass && latchRequest)stat(5);
        if(directOn && !half && !gpuBypass && !latchRequest) {
            if(flipFrame(request,surface,memory,sourceStride,false))return;
            native_legacy_direct[7]=native_legacy_direct[7]+1;
        }
        directToBoot();
        stat(7);
        TRACE("frame %u to the boot memory",const_cast<Req *>(request)->seq);
__OWN_OFFER_LINE__
            shadowValid=false;gpuRequest=request;gpuTraceRequest=traceId(request);gpuLength=length;transferred=true;
            unsigned early=1;PE_parse_boot_argn("early-retire",&early,sizeof(early));
            if(early==1 && retireSwap(request,true)) {gpuRetired=true;native_legacy_early_retires=native_legacy_early_retires+1;}
            return;
        }
        shadowValid=false;transferred=true;countFormat(8);
        if(!half)++g_cpuFrames;   // a full frame takes this path only when the display cannot do better: never with the pipeline mapped
        g_bootFrame=const_cast<Req *>(request);
        // Without direct scanout the engine simply keeps scanning the boot memory (directToBoot is a no-op): the frame drawn there is
        // on the panel at the engine's next refresh, as after a flip to it.
        if(!directOn)flip(kBootIova,kBootStride);
        native_legacy_transfer_observed(kIOReturnSuccess,request,length);
        TRACE("frame %u by the CPU copy",const_cast<Req *>(request)->seq);
        finishTransfer(request);
        TRACE("frame %u after finishTransfer: transferred=%d completed=%d",const_cast<Req *>(request)->seq,transferred,const_cast<Req *>(request)->completed);
    }
    // The GPU client's completion (on the work loop here, as gpuComplete's runAction has it).
    void gpuComplete(int status,Req *copied) {
        // The client completes the copy it was given: the display must still hold that frame's request, or take none.
        if(copied && copied->end==Cancelled && gpuRequest && gpuRequest!=copied)fail("a copy's completion is taken for another frame's offer");
        finishGpuSwap(status);
    }
    // The family cancels its swaps: the original lines, then the pipeline's.
    void cancelSwapsAfterTimeout() {
        for(auto &entry:validated)entry=nullptr;
        gpuRequest=nullptr;gpuRetired=false;transferred=false;
        heldRequest=nullptr;heldSurface=nullptr;heldMemory=nullptr;
__CANCEL__
    }
    void start() {
        latchTimer=IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::latchFired);
        fenceTimer=IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::fenceFired);
        pipeTimer=IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::pipeFired);
        bootMapping=new IOMemoryDescriptor(1);mdpMap=bootMapping->map(0);
        directOn=S.direct;
    }
    // ---- what must hold after every event
    void audit() {
        unsigned filling=0,ready=0;
        for(unsigned k=0;k<kPipeSlots;++k) {
            if(pipeState[k]==PipeFilling)++filling;
            if(pipeState[k]==PipeReady)++ready;
            if(pipeIova[k] && pipeIova[k]==g_scannedIova && pipeState[k]!=PipePending && pipeState[k]!=PipeShown)
                fail("the engine scans a frame that is not held for it");
            if(pipeState[k]==PipeFree && pipeIova[k] && (int(k)==pipePending || int(k)==pipeShown))
                fail("a free frame is named as pending or shown");
        }
        if(filling>1)fail("two copies in flight");
        if((filling==1)!=(pipeFill>=0))fail("pipeFill does not name the frame being copied");
        if((ready>0)!=(pipeReady>=0))fail("pipeReady does not name the copied frame");
        if(ready>1)fail("two frames ready");
        if(pipeLatching && (!latchRequest || pipePending<0 || pipeState[pipePending]!=PipePending))fail("a pipeline latch is not polled");
        if(!pipeLatching && pipePending>=0 && !latchRequest)fail("a pipeline flip is not polled");
        if(transferred && pipeFill<0 && !latchRequest && !gpuRequest && !(ready && !pipeRetired[pipeReady])) {
            fprintf(stderr,"state: kicks=%u gated=%u noreq=%u head=%u/%d submitted=%u fill=%d ready=%d pending=%d shown=%d latching=%d scanning=%d on=%d bypass=%d request=%s transferred=%d gpu=%s "
                    "directBoot=%d slots=%u/%u retired=%u/%u pendingSlot=%d shownSlot=%d family=%zu current=%s offered=%d\n",native_legacy_swapstat[1],native_legacy_swapstat[2],
                    native_legacy_swapstat[4],g_family.empty()?0:g_family.front()->seq,g_family.empty()?-1:g_family.front()->half,g_submitted,pipeFill,pipeReady,pipePending,
                    pipeShown,pipeLatching,pipeScanning,pipeOn,pipeBypassRequest!=nullptr,latchRequest!=nullptr,transferred,gpuRequest!=nullptr,directBoot,
                    pipeState[0],pipeState[1],pipeRetired[0],pipeRetired[1],pendingSlot,shownSlot,g_family.size(),g_current?"yes":"no",g_offerOutstanding);
            fail("the gate is closed with nothing in flight");
        }
        if(g_shown.size()>1 && g_shown.back()<=g_shown[g_shown.size()-2])fail("frames reached the panel out of order");
    }
};

void IOMobileFramebufferLegacy::completeCurrentSwap() {
    if(!g_current)fail("completeCurrentSwap without a current swap");
    Req *r=g_current;g_current=nullptr;
    if(g_family.empty() || g_family.front()!=r)fail("the current swap is not the pending head");
    g_family.pop_front();r->completed=true;
    TRACE("completed frame %u",r->seq);
    // The compositor renders the next frame now and submits it.
    if(g_submitted<S.frames)
        after(uint64_t(std::max<int64_t>(1000000,int64_t(std::normal_distribution<double>(double(S.renderNs),double(S.renderNs)/6)(g_rng)))),submitFrame);
}

// ---- the GPU client (the presenter takes one offer at a time and completes it when its copy is done)
bool native_legacy_gpu_offer(void *display,IOMemoryDescriptor *,uint64_t,uint32_t,uint32_t,uint32_t format) {
    NativeLegacyDisplay *d=static_cast<NativeLegacyDisplay *>(display);
    const unsigned slot=format>>16;
    if(d->pipeMemory) {   // the pipeline's offer, into a free private frame
        if(slot>=NativeLegacyDisplay::kPipeSlots || !d->pipeIova[slot])fail("an offer names a frame outside the private ones");
        if(d->pipeState[slot]!=NativeLegacyDisplay::PipeFree)fail("a copy starts into a frame that is not free");
        if(d->pipeIova[slot]==g_scannedIova)fail("a copy starts into the frame the engine scans");
        if(int(slot)==d->pipePending)fail("a copy starts into the frame about to be scanned");
    } else if(slot)fail("the display's own GPU copy names a slot");
    if(g_offerOutstanding || g_submitted<S.clientStart)return false;
    g_offerOutstanding=true;
    TRACE("offer taken slot=%u frame %u",slot,g_family.empty()?0:g_family.front()->seq);
    NativeLegacyDisplay *display_=d;
    Req *copied=g_family.empty()?nullptr:g_family.front();   // the frame whose swap is being offered (the family's head until it retires)
    if(S.hangAt && g_submitted>=S.hangAt) {   // the client hangs on this one
        after(600000000,[display_,copied]{g_offerOutstanding=false;display_->gpuComplete(kIOReturnAborted,copied);});   // past the 400 ms watchdog
        return true;
    }
    const uint64_t ns=std::uniform_int_distribution<uint64_t>(S.copyMinNs,S.copyMaxNs)(g_rng);
    after(ns,[display_,copied]{
        g_offerOutstanding=false;
        const int status=S.copyFail && std::uniform_real_distribution<double>(0,1)(g_rng)<S.copyFail?kIOReturnError:0;
        TRACE("copy done status=%d fill=%d for frame %u",status,display_->pipeFill,copied?copied->seq:0);
        display_->gpuComplete(status,copied);
    });
    return true;
}
IOMemoryDescriptor *native_legacy_pipe_memory(void) {
    static IOMemoryDescriptor *frames=new IOMemoryDescriptor(2);frames->retain();return frames;
}
unsigned native_legacy_pipe_slots(void) {return S.presenter && S.fbPipe?2u:0u;}
uint32_t native_ufs_dpu_map(unsigned slot,const uint64_t *,unsigned count) {
    return !S.unmappable && slot<6 && count<=8192?0x10000000u+slot*0x2000000u:0u;
}

// ---- the compositor
static void submitFrame() {
    Req *r=new Req{++g_submitted,S.halfEvery && g_submitted%S.halfEvery==0,S.blankEvery && g_submitted%S.blankEvery==0,Stuck};
    g_all.push_back(r);g_family.push_back(r);g_display->addValidated(r);
    TRACE("submit frame %u half=%d blank=%d",r->seq,r->half,r->blank);
    g_display->kickSwapQueue();
}

// ---- the engine latched what was last written
static void engineLatched(uint64_t iova,Req *r) {
    g_scannedIova=iova;
    TRACE("engine latched iova=%#x frame=%u",iova,r?r->seq:0);
    if(!r)return;
    if(r->end==Shown || r->end==Superseded)fail("a frame reached the panel twice");
    r->end=Shown;g_shown.push_back(r->seq);   // a frame the family cancelled may still be shown: the pipeline's copy in flight then
    if(S.cancelEvery && g_shown.size()%S.cancelEvery==0) {
        // the family gives up on its swaps: the display forgets them, the compositor submits again later
        for(Req *p:g_family)p->end=Cancelled;
        g_family.clear();g_current=nullptr;g_display->cancelSwapsAfterTimeout();
        if(g_submitted<S.frames)after(1000000,submitFrame);   // the compositor submits again at once: its stuck swap is gone
    }
}

static bool resolved() {
    if(g_submitted<S.frames || !g_family.empty() || g_offerOutstanding)return false;
    for(Req *r:g_all)if(r->end==Stuck)return false;
    return true;
}

static double fps=0;
static unsigned g_seedBase=1000;
static int run(const Scenario &s,unsigned index) {
    S=s;g_rng.seed(g_seedBase+index);g_now=0;g_order=0;g_events.clear();g_log[0]=0;g_trace.clear();
    for(Req *r:g_all)delete r;
    g_all.clear();g_family.clear();g_current=nullptr;g_submitted=0;g_offerOutstanding=false;g_scannedIova=0x9c000000ull;g_bootFrame=nullptr;
    g_shown.clear();g_fallbacks=0;g_cpuFrames=0;memset((void *)native_legacy_direct,0,sizeof(native_legacy_direct));
    memset((void *)native_legacy_swapstat,0,sizeof(native_legacy_swapstat));memset((void *)native_legacy_formats,0,sizeof(native_legacy_formats));
    native_legacy_early_retires=0;native_legacy_early_failures=0;
    delete g_display;g_display=new NativeLegacyDisplay;g_display->start();
    std::vector<uint64_t> shownAt;
    const uint64_t limit=uint64_t(S.frames)*150000000ull;
    submitFrame();
    unsigned steps=0;
    while(!resolved() && g_now<limit) {
        const size_t before=g_shown.size();
        if(!fireOne())break;
        g_display->audit();
        if(g_shown.size()>before)shownAt.push_back(g_now);
        if(++steps>20000000)fail("the model does not converge");
    }
    // ---- the verdict
    unsigned lost=0,stuck=0,cancelled=0,superseded=0;
    for(Req *r:g_all){
        if(r->end==Superseded){++superseded;continue;}
        if(r->end==Shown)continue;
        if(r->end==Cancelled){++cancelled;continue;}
        if(r->completed)++lost;else ++stuck;
    }
    const uint32_t pipeFrames=g_display->pipeFrames;
    fps=shownAt.size()>300?double(shownAt.size()-300)*1e9/double(shownAt.back()-shownAt[300]):0;
    printf("%-36s shown=%llu lost=%u superseded=%u cancelled=%u pipe=%u waits=%u refused=%u fails=%u timeouts=%u unretired=%u copy_us=%llu latch_us=%u fps=%.1f\n",
           S.name,(unsigned long long)g_shown.size(),lost,superseded,cancelled,pipeFrames,g_display->pipeWaits,g_display->pipeRefused,g_display->pipeFails,
           g_display->pipeTimeouts,g_display->pipeUnretired,pipeFrames?(unsigned long long)(g_display->pipeCopyNs/1000/pipeFrames):0,
           pipeFrames?unsigned(g_display->pipeLatchNs/1000/pipeFrames):0,fps);
    int bad=0;
    if(stuck){fprintf(stderr,"FAIL %s: %u frames never completed\n",S.name,stuck);bad=1;}
    // Only a half-float frame (which never goes to the pipeline) is drawn by the CPU; a full frame that lands there was
    // taken by the boot memory's path while a latch was in flight (the wait offerPipe starts with) or with no frame to wait
    // for. The exception is a display engine that cannot scan the private frames at all: then that copy is the frame's only way.
    if(g_cpuFrames && !S.unmappable){fprintf(stderr,"FAIL %s: %u full frames went through the CPU copy into the boot memory\n",S.name,g_cpuFrames);bad=1;}
    if(S.unmappable && (g_fallbacks || g_display->pipeFrames || g_display->pipeOn))
        {fprintf(stderr,"FAIL %s: the pipeline ran without scannable frames\n",S.name);bad=1;}
    if(g_submitted<S.frames && !S.cancelEvery){fprintf(stderr,"FAIL %s: only %u frames submitted\n",S.name,g_submitted);bad=1;}
    // a frame is lost only through a counted failure (a lost copy, the watchdog)
    if(lost>g_fallbacks){fprintf(stderr,"FAIL %s: %u frames lost without a counted failure (%u)\n",S.name,lost,g_fallbacks);bad=1;}
    return bad;
}

int main(int argc,char **argv) {
    if(argc>1)g_seedBase=1000u*unsigned(atoi(argv[1]));
    Scenario steady{"fb-pipe, steady state"};
    Scenario baseline{"no fb-pipe (direct scanout)"};
    baseline.fbPipe=false;
    Scenario take{"family refuses the take's completion"};
    take.refuseAtTake=true;
    Scenario randomRefuse{"family refuses 30% of the take's"};
    randomRefuse.retireFail=0.3;
    Scenario lostCopies{"5% of copies lost"};
    lostCopies.copyFail=0.05;
    Scenario hang{"client hangs from frame 400 (watchdog)"};
    hang.hangAt=400;
    Scenario late{"client serves from frame 300"};
    late.clientStart=300;
    Scenario never{"client never serves"};
    never.clientStart=1u<<30;
    Scenario noPresenter{"no presenter (no fb-gpu)"};
    noPresenter.presenter=false;
    Scenario halves={"every 7th frame half float"};
    halves.halfEvery=7;
    Scenario cancels={"family cancels every 200 shown frames"};
    cancels.cancelEvery=200;
    Scenario longCopy{"copies 16-20 ms"};   // judged on copies 16384..16447, so this one runs past them
    longCopy.copyMinNs=16000000;longCopy.copyMaxNs=20000000;longCopy.frames=16600;
    Scenario slowCompositor={"compositor 20 ms a frame"};
    slowCompositor.renderNs=20000000;
    Scenario slowCopy{"copies 6-8 ms"};
    slowCopy.copyMinNs=6000000;slowCopy.copyMaxNs=8000000;
    Scenario fastRender{"compositor 5 ms a frame"};
    fastRender.renderNs=5000000;
    Scenario fastBoth{"compositor 5 ms, copies 1-2 ms"};
    fastBoth.renderNs=5000000;fastBoth.copyMinNs=1000000;fastBoth.copyMaxNs=2000000;
    Scenario blanks{"every 5th frame blank (the lock screen)"};
    blanks.blankEvery=5;
    Scenario unmappable{"no direct scanout, frames unmappable"};
    unmappable.unmappable=true;unmappable.direct=false;
    const Scenario all[]={steady,baseline,take,randomRefuse,lostCopies,hang,late,never,noPresenter,halves,cancels,slowCopy,fastRender,fastBoth,
                          longCopy,slowCompositor,blanks,unmappable};
    int bad=0;
    double rate[sizeof(all)/sizeof(all[0])]={};
    bool pipeOnAtEnd[sizeof(all)/sizeof(all[0])]={};
    for(unsigned i=0;i<sizeof(all)/sizeof(all[0]);++i){bad|=run(all[i],i);rate[i]=fps;pipeOnAtEnd[i]=g_display->pipeOn;}
    // The point of it: with the compositor 11 ms a frame the pipeline shows frames faster than the latched gate does, a
    // refused completion at the take costs that gain and nothing else, and a fast compositor is not held below 100 a second.
    if(rate[0]<=rate[1]*1.15){fprintf(stderr,"FAIL the pipeline is not faster than the latched gate (%.1f vs %.1f)\n",rate[0],rate[1]);bad=1;}
    if(rate[2]<rate[1]*0.9){fprintf(stderr,"FAIL refused completions left the display slower than the gate (%.1f vs %.1f)\n",rate[2],rate[1]);bad=1;}
    if(rate[13]<100){fprintf(stderr,"FAIL a fast compositor is held below 100 frames a second (%.1f)\n",rate[13]);bad=1;}
    // The pipeline turns itself off when it cannot deliver (a hung client, a family that completes nothing at the take) and stays on
    // through what it survives (a few lost copies, frames it has to wait for).
    if(!pipeOnAtEnd[0] || !pipeOnAtEnd[4] || !pipeOnAtEnd[11]){fputs("FAIL the pipeline turned itself off in a scenario it survives\n",stderr);bad=1;}
    if(pipeOnAtEnd[2] || pipeOnAtEnd[5]){fputs("FAIL the pipeline stayed on with a family that refuses the take or a hung client\n",stderr);bad=1;}
    if(pipeOnAtEnd[14]){fputs("FAIL the pipeline stayed on with copies too long to overlap\n",stderr);bad=1;}
    if(bad){fputs("PIPE MODEL FAIL\n",stderr);return 1;}
    puts("PIPE MODEL OK");
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix='xpad-pipeb-model-') as tmp:
    cpp = Path(tmp) / 'model.cpp'
    exe = Path(tmp) / 'model'
    body = MODEL
    for name, block in blocks.items():
        body = body.replace(f'__{name}__', block.rstrip('\n') + '\n')
    leftover = [line for line in body.splitlines() if line.strip().startswith('__')]
    if leftover:
        raise SystemExit(f'check-pipeb: placeholders not filled: {leftover}')
    cpp.write_text(body)
    subprocess.run(['clang++', '-std=c++17', '-O1', '-Wall', '-Wextra', '-Wno-unused-parameter', '-o', str(exe), str(cpp)], check=True)
    sys.exit(subprocess.run([str(exe), seed]).returncode)
