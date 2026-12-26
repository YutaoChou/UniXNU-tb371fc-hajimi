#!/usr/bin/env python3
"""Give the pinned GopFramebuffer's direct scanout pipelined swap retirement, a GPU timing split and a circuit breaker.

Usage: patch-gopframebuffer-flip-retire.py <path to NativeLegacyDisplay.cpp>

With dpu-scanout=2 a frame is flipped into the display engine as soon as the GPU has written it, but its swap
retires only when the panel has latched it. The compositor renders the next frame after that retirement, so it
waits a mean 5.4 ms per frame for the panel's frame boundary with nothing to do (TB371FC, 2026-12-26, native
2944x1840 at 60 Hz pacing: 4.3 ms CPU + 7.3 ms GPU + 5.4 ms latch = 17 ms a frame, so every few frames missed a
vblank). Two depths, by boot-arg:

  fb-flip-retire=1  the swap retires at the flip; the latch only releases the next flip. The panel wait overlaps
                    the next frame's render.
  fb-flip-retire=2  the swap retires as soon as the frame is taken, before the GPU has written it. The compositor
                    prepares the next frame while the GPU renders this one; the frame is held (heldRequest) until
                    its fence passes and is flipped from the fence tick.

The surface the panel still scans must not be drawn into meanwhile. The compositor has used three surfaces here,
so it has one that is not on screen; `reuse` counts the flips that came back with the surface that was on screen
when the compositor was released, and `reuse_us` the time those surfaces stayed there after it, so a build that
tears is recognised from the log line `[fb] flip-retire:`.

Circuit breaker: retiring early only works while the compositor keeps handing over surfaces that are not on
screen. The moment it hands back the surface being scanned (tearing), or the pipeline stalls (a latch or a GPU
fence that never comes), the breaker latches — flipRetireOff, permanent for this boot — and every later flip
treats flipRetire as 0: the swap retires only after the panel has latched the frame, the family's own order,
while the frame in flight finishes through its flipRetired branch (no frame is dropped, `transferred` never
sticks). Trip reasons, in decreasing urgency:

  1  reuse window. Every 64 flips form a window; 4 or more flips in one window whose surface was the one on
     screen trip it (fb-flip-retire-reuse=N overrides the limit, 0 disables the check). The tearing build of
     2026-12-26 reused 251 of 257 flips (98%), so the fourth hit lands within the first handful of frames once
     tearing starts — well before a human could notice. A healthy build hands back the on-screen surface about
     never, so four in 64 leaves room for isolated recycles without tripping.
  2  latch timeout. A latch still unfinished 50 ms after its flip (three 60 Hz panel periods, the same give-up
     the latch poll itself uses) trips it. The breaker only latches; the latch still completes exactly as the
     family's code completes it, forced or not — nothing is faked to unstuck the pipeline.
  3  fence timeout. A GPU fence still pending 150 ms into a wait (20x the mean 7.3 ms) trips it; the wait
     continues, and the family's own 250 ms fence-slow counter keeps counting.

fb-flip-retire-nobreak=1 disables the breaker for experiments. The trip logs
`[fb] flip-retire: degraded reason=%u flips=%u reuse=%u` and writes the reason into native_legacy_direct[8] —
the display dump's boot slot, whose boot-transition counting stops once tripped — so the debug `display` command
shows it without USB-side changes. The periodic line gained off=%u.

Independent of the boot-arg, every direct-scanout fence wait is split into the time until the GPU took the frame's
last submitted work (pre) and the time from there until it was done (gpu), reported every 256 waits as
`[fb] gpu timing:`. That tells whether the 7.3 ms is the GPU rendering or work in front of it.

Thirteen exact-anchor replacements, each required to match the pinned revision exactly once, so a core update that
moves this code fails the build instead of silently dropping the feature.
"""
import sys
from pathlib import Path

path = Path(sys.argv[1])
text = path.read_text(encoding='utf-8')


def replace(old: str, new: str) -> None:
    global text
    found = text.count(old)
    if found != 1:
        raise SystemExit(f'flip-retire: anchor found {found} times: {old[:70]!r}')
    text = text.replace(old, new)


replace(
    '    bool directOn=false,directBoot=true;\n',
    '    bool directOn=false,directBoot=true;\n'
    '    // fb-flip-retire=1: the swap retires at the flip, the latch then only releases the next flip (flipFrame).\n'
    '    // fb-flip-retire=2: the swap retires as soon as the frame is taken (kickOnce), so the compositor prepares the next\n'
    '    // frame while the GPU writes this one; the frame is held until its fence passes (heldRequest, flipHeld).\n'
    '    // reuseFlips counts the flips whose surface was on screen when the compositor was released, reuseUs the time those\n'
    '    // surfaces stayed on screen after that: drawing into them there is what would tear.\n'
    '    bool flipRetired=false;\n'
    '    OSObject *flipShownSurface=nullptr;\n'
    '    uint32_t lastLatchUs=0;\n'
    '    unsigned flipRetires=0,flipRetireFails=0,reuseFlips=0,reuseUs=0;\n'
    '    // The circuit breaker: flipRetireOff latches the trip (1 reuse window, 2 latch timeout, 3 fence timeout) and never\n'
    '    // clears; while set, flipFrame treats flipRetire as 0 (the swap retires at the latch) and offFlips counts those\n'
    '    // degraded flips. reuseWinFlips/reuseWinHits are the 64-flip window that the reuse limit (fb-flip-retire-reuse) judges.\n'
    '    unsigned reuseWinFlips=0,reuseWinHits=0;\n'
    '    unsigned flipRetireOff=0,offFlips=0;\n'
    '    const OriginalLegacySwapRequest *heldRequest=nullptr;\n'
    '    OSObject *heldSurface=nullptr;\n'
    '    IOMemoryDescriptor *heldMemory=nullptr;\n'
    '    uint64_t heldStride=0;\n'
    '    // A fence wait, split: from its first poll until the GPU took the frame\'s last submitted work (pre) and from\n'
    '    // there until that work was done (gpu). Sums over all direct-scanout waits, reported every 256 as [fb] gpu timing.\n'
    '    uint32_t waitSubmitted=0;\n'
    '    uint64_t waitSubmitAt=0;\n'
    '    unsigned timingCount=0,timingSubmits=0;\n'
    '    uint64_t timingPreUs=0,timingGpuUs=0;\n')

replace(
    '            fenceFor=request;fenceTarget=0;fenceSince=0;fenceCaptured=false;fenceSlow=false;\n',
    '            fenceFor=request;fenceTarget=0;fenceSince=0;fenceCaptured=false;fenceSlow=false;\n'
    '            waitSubmitted=0;waitSubmitAt=0;\n')

replace(
    '        if(known && !fenceCaptured) {\n'
    '            fenceTarget=submitted;fenceCaptured=true;\n'
    '        }\n'
    '        if(known && int32_t(retired-fenceTarget)>=0) {\n'
    '            traceGpuComplete=true;\n',
    '        if(known && !fenceCaptured) {\n'
    '            fenceTarget=submitted;fenceCaptured=true;waitSubmitted=submitted;\n'
    '        }\n'
    '        if(known && submitted!=waitSubmitted) {waitSubmitted=submitted;waitSubmitAt=mach_absolute_time();timingSubmits=timingSubmits+1;}\n'
    '        if(known && int32_t(retired-fenceTarget)>=0) {\n'
    '            traceGpuComplete=true;\n'
    '            if(!fenceSince)fenceSince=mach_absolute_time();\n'
    '            {const uint64_t submitAt=waitSubmitAt?waitSubmitAt:mach_absolute_time();uint64_t pre=0,gpu=0;\n'
    '             absolutetime_to_nanoseconds(submitAt-fenceSince,&pre);absolutetime_to_nanoseconds(mach_absolute_time()-submitAt,&gpu);\n'
    '             timingPreUs=timingPreUs+pre/1000;timingGpuUs=timingGpuUs+gpu/1000;timingCount=timingCount+1;\n'
    '             if((timingCount&255u)==1u)\n'
    '                 IOLog("[fb] gpu timing: waits=%u pre_us=%llu gpu_us=%llu submits=%u\\n",timingCount,\n'
    '                       (unsigned long long)(timingPreUs/timingCount),(unsigned long long)(timingGpuUs/timingCount),timingSubmits);}\n')

replace(
    '        if(!fenceSince) {fenceSince=mach_absolute_time();native_legacy_direct[9]=native_legacy_direct[9]+1;stat(6);note(2,-1,request);}\n'
    '        uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time()-fenceSince,&ns);\n'
    '        if(ns>=250000000ull && !fenceSlow) {\n',
    '        if(!fenceSince) {fenceSince=mach_absolute_time();native_legacy_direct[9]=native_legacy_direct[9]+1;stat(6);note(2,-1,request);}\n'
    '        uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time()-fenceSince,&ns);\n'
    '        // The breaker: a fence still pending 150 ms into a flip-retire wait (20x the mean 7.3 ms) trips it; the wait\n'
    '        // itself continues, and the 250 ms fence-slow counter below keeps counting.\n'
    '        {unsigned retireFence=0,nobreakFence=0;PE_parse_boot_argn("fb-flip-retire",&retireFence,sizeof(retireFence));\n'
    '         PE_parse_boot_argn("fb-flip-retire-nobreak",&nobreakFence,sizeof(nobreakFence));\n'
    '         if(retireFence>=1 && !nobreakFence && !flipRetireOff && ns>=150000000ull)tripBreaker(3);}\n'
    '        if(ns>=250000000ull && !fenceSlow) {\n')

replace(
    "    void fenceTick() {transferred=false;kickSwapQueue();}\n",
    '    void fenceTick() {\n'
    '        if(heldRequest) {transferred=false;flipHeld();return;}\n'
    '        transferred=false;kickSwapQueue();\n'
    '    }\n')

replace(
    '    if((mdp[kCtlFlush/4]&0x3) && ns<50000000ull){latchTimer->setTimeoutUS(500);return;}\n',
    '        {unsigned retireLatch=0,nobreakLatch=0;PE_parse_boot_argn("fb-flip-retire",&retireLatch,sizeof(retireLatch));\n'
    '         PE_parse_boot_argn("fb-flip-retire-nobreak",&nobreakLatch,sizeof(nobreakLatch));\n'
    '         // The breaker: a latch still unfinished 50 ms after its flip (the poll\'s own give-up point, three 60 Hz panel\n'
    '         // periods) trips it; this latch still completes exactly as the family\'s code completes it below.\n'
    '         if(retireLatch>=1 && !nobreakLatch && !flipRetireOff && ns>=50000000ull)tripBreaker(2);}\n'
    '    if((mdp[kCtlFlush/4]&0x3) && ns<50000000ull){latchTimer->setTimeoutUS(500);return;}\n')

replace(
    '        shownSlot=pendingSlot;pendingSlot=-1;\n'
    '        stat(10);note(5,shownSlot,latchRequest);\n'
    '        const OriginalLegacySwapRequest *request=latchRequest;latchRequest=nullptr;\n'
    '        finishTransfer(request,true);\n',
    '        shownSlot=pendingSlot;pendingSlot=-1;\n'
    '        const OriginalLegacySwapRequest *request=latchRequest;latchRequest=nullptr;\n'
    '        stat(10);note(5,shownSlot,flipRetired?nullptr:request);\n'
    '        lastLatchUs=us;\n'
    '        // A swap retired at its flip or when the frame was taken (fb-flip-retire=1/2) is no longer the family\'s: the\n'
    '        // latch only releases the next flip, or the held frame.\n'
    '        if(flipRetired){flipRetired=false;transferred=false;if(heldRequest)flipHeld();else kickSwapQueue();}\n'
    '        else finishTransfer(request,true);\n')

replace(
    '    // Back to the boot loader\'s memory (the blank frame and the copy are drawn there).\n'
    '    void directToBoot() {\n',
    '    // Trips the breaker, permanently for this boot: later flips treat flipRetire as 0 (the swap retires once the panel\n'
    '    // has latched the frame, the family\'s own order) while the frame in flight finishes through its flipRetired branch.\n'
    '    // The reason goes into native_legacy_direct[8] (the display dump\'s boot slot; its counting stops below) so the\n'
    '    // debug `display` command shows it without USB-side changes.\n'
    '    void tripBreaker(unsigned reason) {\n'
    '        flipRetireOff=reason;\n'
    '        offFlips=flipRetires+flipRetireFails;\n'
    '        IOLog("[fb] flip-retire: degraded reason=%u flips=%u reuse=%u\\n",flipRetireOff,offFlips,reuseFlips);\n'
    '        native_legacy_direct[8]=flipRetireOff;\n'
    '    }\n'
    '    // Flips a frame whose fence has passed into the display engine and starts its latch; false when its surface could\n'
    '    // not be mapped. A frame whose swap retired when it was taken (fb-flip-retire=2) arrives with retired set; with\n'
    '    // fb-flip-retire=1 the swap retires here, so that the latch then only releases the next flip.\n'
    '    bool flipFrame(const OriginalLegacySwapRequest *request,OSObject *surface,IOMemoryDescriptor *memory,uint64_t sourceStride,bool retired) {\n'
    '        const int slot=directSlot(surface,memory);\n'
    '        if(slot<0)return false;\n'
    '        unsigned flipRetire=0;PE_parse_boot_argn("fb-flip-retire",&flipRetire,sizeof(flipRetire));\n'
    '        native_legacy_swap_stage(1);\n'
    '        flip(directSlots[slot].iova,uint32_t(sourceStride));directBoot=false;\n'
    '        native_legacy_direct[0]=native_legacy_direct[0]+1;countFormat(5);\n'
    '        stat(9);note(4,slot,request);noteFlipDelay(request);\n'
    '        shadowValid=false;pendingSlot=slot;latchRequest=request;transferred=true;\n'
    '        latchStart=mach_absolute_time();latchTimer->setTimeoutUS(500);\n'
    '        if(flipRetire>=1 && !flipRetireOff) {\n'
    '            // Retire after the flip, not before: asked before the display engine was pointed at the frame, the family\n'
    '            // rejected the early completion after the very first frame (combined-21f1, 2026-12-26: retires stuck at 1\n'
    '            // over 1371 swaps, every frame still waited for the latch).\n'
    '            if(!retired && flipRetire==1)retired=retireSwap(request,true);\n'
    '            if(surface==flipShownSurface){reuseFlips=reuseFlips+1;reuseUs=reuseUs+lastLatchUs;reuseWinHits=reuseWinHits+1;}\n'
    '            flipShownSurface=shownSlot>=0?directSlots[shownSlot].surface:nullptr;\n'
    '            flipRetired=retired;\n'
    '            if(retired)flipRetires=flipRetires+1;else flipRetireFails=flipRetireFails+1;\n'
    '            // The reuse window: every 64 flips are judged on their own, and the window trips as soon as reuseLimit\n'
    '            // on-screen surfaces came back within it — before the tearing becomes visible (the 2026-12-26 build reused\n'
    '            // 251 of 257 flips, so the limit is reached within a few frames of tearing starting).\n'
    '            reuseWinFlips=reuseWinFlips+1;\n'
    '            unsigned reuseLimit=4;PE_parse_boot_argn("fb-flip-retire-reuse",&reuseLimit,sizeof(reuseLimit));\n'
    '            unsigned nobreakFlip=0;PE_parse_boot_argn("fb-flip-retire-nobreak",&nobreakFlip,sizeof(nobreakFlip));\n'
    '            if(!nobreakFlip && reuseLimit && reuseWinHits>=reuseLimit)tripBreaker(1);\n'
    '            else if(reuseWinFlips>=64u){reuseWinFlips=0;reuseWinHits=0;}\n'
    '            if((flipRetires&255u)==1u || (flipRetireFails&255u)==1u)\n'
    '                IOLog("[fb] flip-retire: retires=%u fails=%u reuse=%u reuse_us=%u off=%u\\n",flipRetires,flipRetireFails,reuseFlips,reuseUs,flipRetireOff);\n'
    '        } else if(flipRetire>=1) {\n'
    '            // The breaker has tripped: baseline flips only (the swap retires at the latch), but a held frame that was\n'
    '            // still in flight when it tripped keeps its retired flag so the latch routes it through flipHeld — no frame\n'
    '            // is dropped, and retires/fails/reuse stay frozen at their trip values.\n'
    '            offFlips=offFlips+1;\n'
    '            flipRetired=retired;\n'
    '        }\n'
    '        return true;\n'
    '    }\n'
    '    // The held frame (fb-flip-retire=2): its swap has completed, so flipFrame retires nothing. It waits for the previous\n'
    '    // flip\'s latch, then for its fence, and is dropped only if its surface cannot be mapped.\n'
    '    void flipHeld() {\n'
    '        if(latchRequest) {transferred=true;return;}\n'
    '        if(!gpuWrote(heldRequest)) {transferred=true;return;}\n'
    '        const OriginalLegacySwapRequest *request=heldRequest;OSObject *surface=heldSurface;IOMemoryDescriptor *memory=heldMemory;\n'
    '        const uint64_t stride=heldStride;\n'
    '        heldRequest=nullptr;heldSurface=nullptr;heldMemory=nullptr;\n'
    '        if(!flipFrame(request,surface,memory,stride,true)) {transferred=false;kickSwapQueue();}\n'
    '    }\n'
    '    // Back to the boot loader\'s memory (the blank frame and the copy are drawn there).\n'
    '    void directToBoot() {\n')

replace(
    '        gpuRequest=nullptr;gpuRetired=false;transferred=false;\n',
    '        gpuRequest=nullptr;gpuRetired=false;transferred=false;\n'
    '        heldRequest=nullptr;heldSurface=nullptr;heldMemory=nullptr;\n')

replace(
    '        directToBoot();latchRequest=nullptr;pendingSlot=-1;\n',
    '        directToBoot();latchRequest=nullptr;pendingSlot=-1;flipRetired=false;\n'
    '        heldRequest=nullptr;heldSurface=nullptr;heldMemory=nullptr;\n')

replace(
    '        if(directOn && !half && !gpuBypass && latchRequest)stat(5);\n'
    '        if(directOn && !half && !gpuBypass && !latchRequest) {\n'
    '            if(!gpuWrote(request)) {transferred=true;return;}\n'
    '            const int slot=directSlot(surface,memory);\n'
    '            if(slot>=0) {\n'
    '                native_legacy_swap_stage(1);\n'
    '                flip(directSlots[slot].iova,uint32_t(sourceStride));directBoot=false;\n'
    '                native_legacy_direct[0]=native_legacy_direct[0]+1;countFormat(5);\n'
    '                stat(9);note(4,slot,request);noteFlipDelay(request);\n'
    '                shadowValid=false;pendingSlot=slot;latchRequest=request;transferred=true;\n'
    '                latchStart=mach_absolute_time();latchTimer->setTimeoutUS(500);\n'
    '                return;\n'
    '            }\n'
    '            native_legacy_direct[7]=native_legacy_direct[7]+1;\n'
    '        }\n',
    '        if(directOn && !half && !gpuBypass && latchRequest)stat(5);\n'
    '        if(directOn && !half && !gpuBypass && !latchRequest) {\n'
    '            // fb-flip-retire=2: the swap retires now, before the GPU has written the frame, so the compositor prepares the\n'
    '            // next frame while this one renders; the frame is held until its fence passes (flipHeld). The breaker latched:\n'
    '            // no more retire-at-take, the frame takes the baseline path below and its swap retires at the latch.\n'
    '            unsigned retireTaken=0;PE_parse_boot_argn("fb-flip-retire",&retireTaken,sizeof(retireTaken));\n'
    '            if(retireTaken==2 && !flipRetireOff && retireSwap(request,true)) {\n'
    '                heldRequest=request;heldSurface=surface;heldMemory=memory;heldStride=sourceStride;\n'
    '                if(!gpuWrote(request)) {transferred=true;return;}\n'
    '                flipHeld();return;\n'
    '            }\n'
    '            if(!gpuWrote(request)) {transferred=true;return;}\n'
    '            if(flipFrame(request,surface,memory,sourceStride,false))return;\n'
    '            native_legacy_direct[7]=native_legacy_direct[7]+1;\n'
    '        }\n')

replace(
    '        flip(kBootIova,kBootStride);directBoot=true;shownSlot=-1;\n'
    '        native_legacy_direct[8]=native_legacy_direct[8]+1;\n',
    '        flip(kBootIova,kBootStride);directBoot=true;shownSlot=-1;\n'
    '        // Once the breaker has tripped this slot holds its reason for the display dump; stop counting boot transitions.\n'
    '        if(!flipRetireOff)native_legacy_direct[8]=native_legacy_direct[8]+1;\n')

replace(
    '// [9] swaps held back until the GPU had written the frame (the compositor submits the swap when the command buffer is scheduled), [10] total\n'
    '// and [11] longest wait (us), [12] waits that reached 250 ms, [13] waits of 8 ms or more (longer than a refresh at 120 Hz: the frame missed a flip).\n',
    '// [9] swaps held back until the GPU had written the frame (the compositor submits the swap when the command buffer is scheduled), [10] total\n'
    '// and [11] longest wait (us), [12] waits that reached 250 ms, [13] waits of 8 ms or more (longer than a refresh at 120 Hz: the frame missed a flip).\n'
    '// With the flip-retire patch: once the circuit breaker trips, [8] holds its reason (1 reuse window, 2 latch timeout, 3 fence timeout) instead,\n'
    '// and the boot-transition counting stops, so the debug `display` command shows the reason without USB-side changes.\n')

path.write_text(text, encoding='utf-8')
print('flip-retire: direct scanout retires swaps early (fb-flip-retire=1|2) with a circuit breaker (fb-flip-retire-reuse=N, fb-flip-retire-nobreak=1) and reports [fb] gpu timing')
