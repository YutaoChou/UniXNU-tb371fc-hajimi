#!/usr/bin/env python3
"""Give the pinned GopFramebuffer's direct scanout an early swap retirement (fb-flip-retire=1).

Usage: patch-gopframebuffer-flip-retire.py <path to NativeLegacyDisplay.cpp>

With dpu-scanout=2 a frame is flipped into the display engine as soon as the GPU has written it, but its swap retires
only when the panel has latched it. The compositor renders the next frame after that retirement, so it waits a mean
5.4 ms per frame for the panel's frame boundary with nothing to do (TB371FC, 2026-12-26, native 2944x1840 at 60 Hz
pacing: 4.3 ms CPU + 7.3 ms GPU + 5.4 ms latch = 17 ms a frame, so every few frames missed a vblank). With
fb-flip-retire=1 the swap retires at the flip and the latch only releases the next flip: the wait overlaps the next
frame's render.

The surface the panel still scans must not be drawn into meanwhile. The compositor has used three surfaces here, so
it has one that is not on screen; `reuse` counts the flips that came back with the surface that was on screen when the
compositor was released, and `reuse_us` the time those surfaces stayed there after it, so a build that tears is
recognised from the log line `[fb] flip-retire:`.

Four exact-anchor replacements, each required to match the pinned revision exactly once, so a core update that moves
this code fails the build instead of silently dropping the feature.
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
    '    // fb-flip-retire=1: the swap retires at the flip, the latch then only releases the next flip (see the flip in kickOnce).\n'
    '    // reuseFlips counts the flips whose surface was on screen when the compositor was released, reuseUs the time those\n'
    '    // surfaces stayed on screen after that: drawing into them there is what would tear.\n'
    '    bool flipRetired=false;\n'
    '    OSObject *flipShownSurface=nullptr;\n'
    '    uint32_t lastLatchUs=0;\n'
    '    unsigned flipRetires=0,reuseFlips=0,reuseUs=0;\n')

replace(
    '                shadowValid=false;pendingSlot=slot;latchRequest=request;transferred=true;\n'
    '                latchStart=mach_absolute_time();latchTimer->setTimeoutUS(500);\n'
    '                return;\n',
    '                shadowValid=false;pendingSlot=slot;latchRequest=request;transferred=true;\n'
    '                latchStart=mach_absolute_time();latchTimer->setTimeoutUS(500);\n'
    '                unsigned flipRetire=0;PE_parse_boot_argn("fb-flip-retire",&flipRetire,sizeof(flipRetire));\n'
    '                if(flipRetire==1) {\n'
    '                    if(surface==flipShownSurface){reuseFlips=reuseFlips+1;reuseUs=reuseUs+lastLatchUs;}\n'
    '                    flipShownSurface=shownSlot>=0?directSlots[shownSlot].surface:nullptr;\n'
    '                    if(retireSwap(request,true)){flipRetired=true;flipRetires=flipRetires+1;}\n'
    '                    if((flipRetires&255u)==1u)IOLog("[fb] flip-retire: retires=%u reuse=%u reuse_us=%u\\n",flipRetires,reuseFlips,reuseUs);\n'
    '                }\n'
    '                return;\n')

replace(
    '        shownSlot=pendingSlot;pendingSlot=-1;\n'
    '        stat(10);note(5,shownSlot,latchRequest);\n'
    '        const OriginalLegacySwapRequest *request=latchRequest;latchRequest=nullptr;\n'
    '        finishTransfer(request,true);\n',
    '        shownSlot=pendingSlot;pendingSlot=-1;\n'
    '        const OriginalLegacySwapRequest *request=latchRequest;latchRequest=nullptr;\n'
    '        stat(10);note(5,shownSlot,flipRetired?nullptr:request);\n'
    '        lastLatchUs=us;\n'
    '        // A swap retired at its flip (fb-flip-retire=1) is no longer the family\'s: the latch only releases the next flip.\n'
    '        if(flipRetired){flipRetired=false;transferred=false;kickSwapQueue();}\n'
    '        else finishTransfer(request,true);\n')

replace(
    '        directToBoot();latchRequest=nullptr;pendingSlot=-1;\n',
    '        directToBoot();latchRequest=nullptr;pendingSlot=-1;flipRetired=false;\n')

path.write_text(text, encoding='utf-8')
print('flip-retire: direct scanout may retire a swap at its flip (boot-arg fb-flip-retire=1)')
