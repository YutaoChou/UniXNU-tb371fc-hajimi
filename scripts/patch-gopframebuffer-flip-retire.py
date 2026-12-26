#!/usr/bin/env python3
"""Give the pinned GopFramebuffer's direct scanout pipelined swap retirement and a GPU timing split.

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

Independent of the boot-arg, every direct-scanout fence wait is split into the time until the GPU took the frame's
last submitted work (pre) and the time from there until it was done (gpu), reported every 256 waits as
`[fb] gpu timing:`. That tells whether the 7.3 ms is the GPU rendering or work in front of it.

Eight exact-anchor replacements, each required to match the pinned revision exactly once, so a core update that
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
    "    void fenceTick() {transferred=false;kickSwapQueue();}\n",
    '    void fenceTick() {\n'
    '        if(heldRequest) {transferred=false;flipHeld();return;}\n'
    '        transferred=false;kickSwapQueue();\n'
    '    }\n')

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
    '        if(flipRetire>=1) {\n'
    '            // Retire after the flip, not before: asked before the display engine was pointed at the frame, the family\n'
    '            // rejected the early completion after the very first frame (combined-21f1, 2026-12-26: retires stuck at 1\n'
    '            // over 1371 swaps, every frame still waited for the latch).\n'
    '            if(!retired && flipRetire==1)retired=retireSwap(request,true);\n'
    '            if(surface==flipShownSurface){reuseFlips=reuseFlips+1;reuseUs=reuseUs+lastLatchUs;}\n'
    '            flipShownSurface=shownSlot>=0?directSlots[shownSlot].surface:nullptr;\n'
    '            flipRetired=retired;\n'
    '            if(retired)flipRetires=flipRetires+1;else flipRetireFails=flipRetireFails+1;\n'
    '            if((flipRetires&255u)==1u)IOLog("[fb] flip-retire: retires=%u fails=%u reuse=%u reuse_us=%u\\n",flipRetires,flipRetireFails,reuseFlips,reuseUs);\n'
    '            else if((flipRetireFails&255u)==1u)IOLog("[fb] flip-retire: retires=%u fails=%u\\n",flipRetires,flipRetireFails);\n'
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
    '            // next frame while this one renders; the frame is held until its fence passes (flipHeld).\n'
    '            unsigned retireTaken=0;PE_parse_boot_argn("fb-flip-retire",&retireTaken,sizeof(retireTaken));\n'
    '            if(retireTaken==2 && retireSwap(request,true)) {\n'
    '                heldRequest=request;heldSurface=surface;heldMemory=memory;heldStride=sourceStride;\n'
    '                if(!gpuWrote(request)) {transferred=true;return;}\n'
    '                flipHeld();return;\n'
    '            }\n'
    '            if(!gpuWrote(request)) {transferred=true;return;}\n'
    '            if(flipFrame(request,surface,memory,sourceStride,false))return;\n'
    '            native_legacy_direct[7]=native_legacy_direct[7]+1;\n'
    '        }\n')

path.write_text(text, encoding='utf-8')
print('flip-retire: direct scanout retires swaps early (boot-arg fb-flip-retire=1|2) and reports [fb] gpu timing')
