#!/usr/bin/env python3
"""Give the pinned GopFramebuffer's display a frame pipeline over private scanout frames (boot-arg fb-pipe=1).

Usage: patch-gopframebuffer-pipeb.py <path to NativeLegacyDisplay.cpp>   (after the flip-retire and vsyncrt scripts)

Without this patch one frame owns the display at a time: the next frame is not even kicked until the frame before it was
latched (the single `transferred` gate), so render, copy and latch run back to back (measured on TB371FC, 2026-12-26: CPU
4.3 ms + GPU 7.3 ms + latch 5.4 ms per frame, 57-60 swaps/s). Completing a swap before its frame is on screen tears when the
display engine scans the compositor's own surface (fb-flip-retire=2: the compositor redrew the surface the engine was
scanning on 251 of 257 flips), so the frames the engine scans have to be the display's own:

  1. NativeGOPPresenter (patches/unixnu-core/0006-GopFramebuffer-*.patch) allocates two private frames of the scanout
     size and hands them to the GPU client as the memory it maps; the frame's slot rides in bits 16..23 of the offered
     format, and the client copies into that slot (0006-AdrenoMetal-*.patch).
  2. The display driver maps both frames into the display engine once (display bank slots 4 and 5, so direct scanout keeps
     its four) and, for every BGRA frame, offers it into a free frame. The swap completes at the offer, in the kick that took
     the frame: that is where the family accepted the early completion on TB371FC (257 of 257, fails=0). Asked around the flip
     it did not (2026-12-26: before the flip refused after the first frame, after the flip locked the compositor up).
  3. When the client reports the copy done, the display engine is pointed at that frame; the latch only frees the frame that
     was on screen until then (and a frame whose copy ended while the previous one was latching goes out then).

So the compositor renders frame N+1 while the GPU copies frame N, and the latch of N overlaps the copy of N+1: per frame
the display costs a copy plus a latch, and the gate `transferred` only closes while a swap is the family's still.

Five things turn the pipeline off for the rest of the boot and put the frames back on the display's own paths: no completion
from the client within 400 ms three times in a row (one is a frame lost behind other work on the GPU's ring: the first boot
on TB371FC had a 151 ms one), three copies failed in a row, the private frames could not be mapped, a family that
completes no swap at the take (eight in a row refused), or a copy that takes over 15 ms several minutes after boot
(copies 16384..16447: as long as the direct path's whole frame). A frame whose copy was
lost goes out through the direct path when its swap is still pending. Every step is on the display's work loop
(gpuComplete runs its completion through runAction, like the original).

The copy needs no wait for the GPU: the compositor submits a swap when its command buffer is scheduled (counter [9] of the
direct scanout), the runtime submits every queue through one FIFO to the device's one Vulkan queue, and every client
submits to the kernel's one ring, which runs jobs in order (metal2vulkan-runtime queue.rs, turnip-darwin-kmd.patch). So the
copy runs right after the render of its own frame and before the next frame's, which the compositor submits about 4 ms
after the take. A drain wait before the offer would put the copy behind that next render instead: the copy would read it.

Two things the display's own paths must never do while the pipeline has something in flight. A blank or half-float frame
(the lock screen's black, sleep) goes out between the frames, never under a copy (the copied frame would be flipped on top
of it) or a pipeline latch (its latch would be taken for the pipeline's): it waits for the kick that ends either. And the
display's own GPU copy is never offered while the client's scanout memory is the private frames: without direct scanout, or
when the frames could not be mapped, the engine never scans them, and a frame copied there would never be seen (the panel
stays on its boot picture). Such frames take the copy to the boot memory instead.

Reported every 128 frames on the boot log: [fb] pipe: frames, waits (frames that had to wait for a copy or a latch), refused
(the client took nothing), fails, timeouts, unretired (swaps the family would not complete at the offer), the mean and
longest offer-to-copied time, and the mean and longest latch time.

Without fb-pipe, with a presenter that gives no frames, or before the presenter exists, every path is the original one.
Fifteen exact-anchor replacements, each required to match the pinned revision (after the two scripts above) exactly once.
"""
import sys
from pathlib import Path

path = Path(sys.argv[1])
text = path.read_text(encoding='utf-8')


def replace(old: str, new: str) -> None:
    global text
    found = text.count(old)
    if found != 1:
        raise SystemExit(f'pipeb: anchor found {found} times: {old[:70]!r}')
    text = text.replace(old, new)


# The presenter's private frames, reached through the device probe like the offer (the presenter is its own kext).
replace(
    'extern "C" bool native_legacy_gpu_offer(void *display,IOMemoryDescriptor *,uint64_t stride,uint32_t width,uint32_t height,uint32_t format);\n',
    'extern "C" bool native_legacy_gpu_offer(void *display,IOMemoryDescriptor *,uint64_t stride,uint32_t width,uint32_t height,uint32_t format);\n'
    '// fb-pipe: the GPU hand-off presenter\'s private frames, through the device probe like the offer above.\n'
    'extern "C" IOMemoryDescriptor *native_legacy_pipe_memory(void);\n'
    'extern "C" unsigned native_legacy_pipe_slots(void);\n')

# The pipeline's state.
replace(
    '    bool directOn=false,directBoot=true;\n',
    '    bool directOn=false,directBoot=true;\n'
    '    // fb-pipe=1: the GPU client copies each frame into a private frame of the presenter\'s, never the one the display engine\n'
    '    // scans, so the swap completes at the take. One frame is copied at a time (the presenter takes one offer): PipeFilling while\n'
    '    // the client copies, PipeReady once it has and a flip is still latching, PipePending from its flip to its latch, PipeShown\n'
    '    // until the next flip has latched, then PipeFree. pipeLatching tells the latch poll that the flip in flight is a pipeline\n'
    '    // flip. pipeMemory stays set from the first mapping on: the frames the engine scans from then on are these, so the screenshot\n'
    '    // reads them. Without fb-pipe nothing of this runs.\n'
    '    static constexpr unsigned kPipeSlots=2,kPipeFirstDpuSlot=4;\n'
    '    static constexpr uint64_t kPipeCopyTimeoutNs=400000000ull,kPipeSlowCopyNs=15000000ull;\n'
    '    enum : uint8_t {PipeFree,PipeFilling,PipeReady,PipePending,PipeShown};\n'
    '    IOMemoryDescriptor *pipeMemory=nullptr;\n'
    '    IOMemoryMap *pipeMap=nullptr;\n'
    '    uint64_t pipeSlotBytes=0;\n'
    '    uint32_t pipeIova[kPipeSlots]={};\n'
    '    uint8_t pipeState[kPipeSlots]={};\n'
    '    const OriginalLegacySwapRequest *pipeSwap[kPipeSlots]={};\n'
    '    bool pipeRetired[kPipeSlots]={};\n'
    '    const OriginalLegacySwapRequest *pipeBypassRequest=nullptr;\n'
    '    int pipeFill=-1,pipeReady=-1,pipePending=-1,pipeShown=-1;\n'
    '    bool pipeLatching=false,pipeScanning=false,pipeOn=false,pipeTried=false;\n'
    '    IOTimerEventSource *pipeTimer=nullptr;\n'
    '    uint64_t pipeOfferAt=0,pipeCopyNs=0,pipeCopyMaxNs=0,pipeLatchNs=0,pipeLatchMaxNs=0,pipeCopyMark=0;\n'
    '    uint32_t pipeStride=0,pipeFrames=0,pipeWaits=0,pipeRefused=0,pipeFails=0,pipeFailRun=0,pipeTimeouts=0,pipeUnretired=0,pipeTakes=0,pipeTimeoutRun=0;\n')

# startDirect: the pipeline's watchdog timer, made and torn down with the other two.
replace(
    '        fenceTimer=loop?IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::fenceFired):nullptr;\n'
    '        if(!mdpMap || !directPages || !latchTimer || !fenceTimer || loop->addEventSource(fenceTimer)!=kIOReturnSuccess || loop->addEventSource(latchTimer)!=kIOReturnSuccess) {\n'
    '            OSSafeReleaseNULL(mdpMap);OSSafeReleaseNULL(latchTimer);OSSafeReleaseNULL(fenceTimer);\n',
    '        fenceTimer=loop?IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::fenceFired):nullptr;\n'
    '        pipeTimer=loop?IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::pipeFired):nullptr;\n'
    '        if(!mdpMap || !directPages || !latchTimer || !fenceTimer || !pipeTimer || loop->addEventSource(fenceTimer)!=kIOReturnSuccess || loop->addEventSource(latchTimer)!=kIOReturnSuccess || loop->addEventSource(pipeTimer)!=kIOReturnSuccess) {\n'
    '            OSSafeReleaseNULL(mdpMap);OSSafeReleaseNULL(latchTimer);OSSafeReleaseNULL(fenceTimer);OSSafeReleaseNULL(pipeTimer);\n')

# The diagnostic screenshot: while the display engine scans a private frame, draw that one into the boot memory it reads.
# The frames are ordinary memory the GPU wrote: like the copied surfaces below, they are read through a cacheable mapping
# after a clean and invalidate, never through the descriptor's own kernel address.
replace(
    '    void snapshot() {\n'
    '        if(!directOn || directBoot || shownSlot<0 || !bootMapping || !shownStride)return;\n',
    '    void snapshot() {\n'
    '        if(directOn && !directBoot && pipeScanning && pipeShown>=0 && pipeMap && bootMapping) {\n'
    '            PE_Video video={};uint32_t width=0,height=0;getDisplayDimensions(&width,&height);\n'
    '            if(PE_current_console(&video) || video.v_baseAddr!=bootMapping->getPhysicalAddress() || video.v_width!=width || video.v_height!=height)return;\n'
    '            const uint8_t *in=reinterpret_cast<const uint8_t *>(pipeMap->getVirtualAddress())+uint64_t(pipeShown)*pipeSlotBytes;\n'
    '            uint8_t *out=reinterpret_cast<uint8_t *>(bootMapping->getVirtualAddress());\n'
    '            flush_dcache64((addr64_t)in,(unsigned)pipeSlotBytes,false);\n'
    '            for(uint32_t y=0;y<height && uint64_t(y+1)*video.v_rowBytes<=bootMapping->getLength();++y)\n'
    '                memcpy(out+uint64_t(y)*video.v_rowBytes,in+uint64_t(y)*pipeStride,uint64_t(width)*4);\n'
    '            return;\n'
    '        }\n'
    '        if(!directOn || directBoot || shownSlot<0 || !bootMapping || !shownStride)return;\n')

# The latch poll: a pipeline flip completes into the pipeline's own bookkeeping.
replace(
    '        gpuTraceEvent(GpuTraceDisplayLatch,0,traceId(latchRequest),mdp[kCtlFlush/4],ns,shownSlot,pendingSlot);\n',
    '        gpuTraceEvent(GpuTraceDisplayLatch,0,traceId(latchRequest),mdp[kCtlFlush/4],ns,shownSlot,pendingSlot);\n'
    '        if(pipeLatching) {\n'
    '            if((mdp[kCtlFlush/4]&0x3) && ns<50000000ull){latchTimer->setTimeoutUS(500);return;}\n'
    '            if(ns>=50000000ull)native_legacy_direct[3]=native_legacy_direct[3]+1;\n'
    '            const uint32_t us=uint32_t(ns/1000);\n'
    '            if(us>native_legacy_direct[4])native_legacy_direct[4]=us;\n'
    '            native_legacy_direct[5]=native_legacy_direct[5]+us;\n'
    '            pipeLatched(ns);return;\n'
    '        }\n')

# A direct flip's latch also sends a pipeline frame whose copy ended while it was latching.
replace(
    '        if(flipRetired){flipRetired=false;transferred=false;if(heldRequest)flipHeld();else kickSwapQueue();}\n'
    '        else finishTransfer(request,true);\n'
    '    }\n'
    '    // Trips the breaker, permanently for this boot: later flips treat flipRetire as 0 (the swap retires once the panel\n',
    '        if(flipRetired){flipRetired=false;transferred=false;if(heldRequest)flipHeld();else kickSwapQueue();}\n'
    '        else finishTransfer(request,true);\n'
    '        if(pipeReady>=0){pipeFlip(pipeReady);kickSwapQueue();}\n'
    '    }\n'
    '    // Trips the breaker, permanently for this boot: later flips treat flipRetire as 0 (the swap retires once the panel\n')

# The methods, before directToBoot.
replace(
    '    // Back to the boot loader\'s memory (the blank frame and the copy are drawn there).\n'
    '    void directToBoot() {\n',
    '    // ---- fb-pipe: the frame pipeline over the presenter\'s private frames ----\n'
    '    static void pipeFired(OSObject *owner,IOTimerEventSource *) {static_cast<NativeLegacyDisplay *>(owner)->pipeTick();}\n'
    '    // Maps the presenter\'s private frames into the display engine, the first time a frame could use them (the presenter starts after\n'
    '    // this display, so startDirect cannot). False with nothing to map: without fb-pipe, without direct scanout, or when the frames\n'
    '    // could not be mapped (none of these is tried again); while the presenter is not up it is tried again by the next frame.\n'
    '    bool startPipe() {\n'
    '        unsigned want=0;PE_parse_boot_argn("fb-pipe",&want,sizeof(want));\n'
    '        if(want!=1 || !directOn) {pipeTried=true;return false;}\n'
    '        const unsigned have=native_legacy_pipe_slots();\n'
    '        if(!have)return false;\n'
    '        pipeTried=true;\n'
    '        if(have!=kPipeSlots)return false;\n'
    '        IOMemoryDescriptor *memory=native_legacy_pipe_memory();   // kept for this boot: the marker that the scanout memory is private\n'
    '        if(!memory)return false;\n'
    '        const uint64_t bytes=memory->getLength()/kPipeSlots,pages=bytes>>12;\n'
    '        IOMemoryMap *map=memory->map(kIOMapAnywhere|kIOMapReadOnly|kIOMapCopybackCache);\n'
    '        bool ok=map && !(bytes&4095) && pages && pages<=8192 && memory->prepare(kIODirectionInOut)==kIOReturnSuccess;\n'
    '        for(unsigned k=0;ok && k<kPipeSlots;++k) {\n'
    '            unsigned count=0;\n'
    '            for(IOByteCount offset=IOByteCount(k*bytes);ok && offset<IOByteCount((k+1)*bytes);) {\n'
    '                IOByteCount length=0;\n'
    '                const addr64_t pa=memory->getPhysicalSegment(offset,&length,kIOMemoryMapperNone);\n'
    '                if(!pa || (pa&0xfff) || !length) {ok=false;break;}\n'
    '                for(IOByteCount at=0;at<length && count<pages;at+=4096)directPages[count++]=pa+at;\n'
    '                offset+=length;\n'
    '            }\n'
    '            const uint32_t iova=ok && count==pages?native_ufs_dpu_map(kPipeFirstDpuSlot+k,directPages,count):0;\n'
    '            pipeIova[k]=iova;if(!iova)ok=false;\n'
    '        }\n'
    '        for(unsigned k=0;k<kPipeSlots;++k)pipeState[k]=PipeFree;\n'
    '        pipeFill=-1;pipeReady=-1;pipePending=-1;pipeShown=-1;pipeLatching=false;\n'
    '        if(!ok) {\n'
    '            IOLog("[fb] pipe: the private frames cannot be mapped (%llu bytes, %llu pages each); frames take the display\'s own paths\\n",\n'
    '                  (uint64_t)bytes,(uint64_t)pages);\n'
    '            if(map)map->release();memory->complete();memory->release();return false;\n'
    '        }\n'
    '        // Nothing of the CPU may ever land on these frames over the GPU\'s pixels: the allocator\'s zero fill is written back now.\n'
    '        flush_dcache64((addr64_t)map->getVirtualAddress(),(unsigned)map->getLength(),false);\n'
    '        pipeMemory=memory;pipeMap=map;pipeSlotBytes=bytes;pipeOn=true;\n'
    '        IOLog("[fb] pipe: on, %u private frames of %llu bytes at display slots %u.. (iova %#x, %#x)\\n",kPipeSlots,(uint64_t)bytes,kPipeFirstDpuSlot,pipeIova[0],pipeIova[1]);\n'
    '        return true;\n'
    '    }\n'
    '    // The pipeline\'s take of a frame: the GPU client copies it into a free private frame, and the swap completes right here, in the\n'
    '    // kick that took the frame (the order the family accepted for every flip of fb-flip-retire=2; asked around the flip it refused).\n'
    '    // True when the frame was taken, is already being copied, or has to wait for a copy or a latch (whose completion kicks the queue\n'
    '    // again); false when the client took nothing, and the caller\'s own paths take the frame as they would without fb-pipe.\n'
    '    bool offerPipe(const OriginalLegacySwapRequest *request,OSObject *surface,IOMemoryDescriptor *memory,uint64_t sourceStride,\n'
    '                   uint32_t width,uint32_t height,uint64_t length,uint64_t scanoutStride) {\n'
    '        // A flip is latching: its completion kicks the queue again. The display\'s own paths must not take this frame meanwhile: the\n'
    '        // engine may be scanning a private frame, and a copy to the boot memory is not scanned. (A frame is never offered while another\n'
    '        // is being copied: the kick waits for that before it reaches the pipeline.)\n'
    '        if(latchRequest && pipeMemory) {pipeWaits=pipeWaits+1;stat(2);return true;}\n'
    '        // A frame the pipeline lost while its swap was still the family\'s goes out through the direct path now.\n'
    '        if(request==pipeBypassRequest) {pipeBypassRequest=nullptr;return false;}\n'
    '        if(gpuBypass)return false;\n'
    '        if(!pipeOn && (pipeTried || !startPipe()))return false;\n'
    '        int slot=-1;\n'
    '        for(unsigned k=0;k<kPipeSlots && slot<0;++k)if(pipeState[k]==PipeFree)slot=int(k);\n'
    '        if(slot<0) {\n'
    '            // Both frames are on their way to the panel or on it: the latch that ends first kicks the queue again. With nothing in\n'
    '            // flight the bookkeeping went stale (a cancelled swap, a stopped display): everything but the frames the engine scans or is\n'
    '            // about to scan is free again.\n'
    '            if(!latchRequest) {\n'
    '                for(unsigned k=0;k<kPipeSlots;++k)if(pipeState[k]!=PipePending && pipeState[k]!=PipeShown)pipeState[k]=PipeFree;\n'
    '                pipeReady=-1;return offerPipe(request,surface,memory,sourceStride,width,height,length,scanoutStride);\n'
    '            }\n'
    '            pipeWaits=pipeWaits+1;stat(2);return true;\n'
    '        }\n'
    '        // The frame\'s slot rides in bits 16..23 of the format; the client copies into it (GpuScanoutClient.h).\n'
    '        if(!native_legacy_gpu_offer(this,memory,sourceStride,width,height,NGP_BGRX8888|uint32_t(slot)<<16)) {pipeRefused=pipeRefused+1;return false;}\n'
    '        native_legacy_swap_stage(1);countFormat(6);\n'
    '        pipeState[slot]=PipeFilling;pipeFill=slot;pipeSwap[slot]=request;pipeStride=uint32_t(scanoutStride);\n'
    '        gpuRequest=request;gpuTraceRequest=traceId(request);gpuLength=length;transferred=true;shadowValid=false;gpuRetired=false;\n'
    '        pipeOfferAt=mach_absolute_time();pipeTimer->setTimeoutUS(2000);\n'
    '        pipeRetired[slot]=retireSwap(request,true);pipeTakes=pipeTakes+1;\n'
    '        if(pipeRetired[slot])transferred=false;\n'
    '        else {\n'
    '            pipeUnretired=pipeUnretired+1;   // it completes at the latch instead, like a direct flip\'s\n'
    '            // A family that completes nothing at the take gains nothing from the pipeline (the copy only lengthens every frame): off.\n'
    '            if(pipeTakes>=8 && pipeUnretired==pipeTakes) {\n'
    '                pipeOn=false;IOLog("[fb] pipe: no swap completed at the take in %u; the pipeline is off for this boot\\n",pipeTakes);\n'
    '            }\n'
    '        }\n'
    '        return true;\n'
    '    }\n'
    '    // The client reported the copy of a pipeline frame (status 0) or lost it. A copied frame goes out now, or as soon as the flip in\n'
    '    // front of it has latched. A lost frame counts; three in a row turn the pipeline off. A swap completed at the take is lost with\n'
    '    // its frame (the next one follows); one the family still holds goes out through the direct path.\n'
    '    void finishPipeCopy(const OriginalLegacySwapRequest *request,int status) {\n'
    '        const int slot=pipeFill;pipeFill=-1;pipeTimer->cancelTimeout();\n'
    '        uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time()-pipeOfferAt,&ns);\n'
    '        if(status) {\n'
    '            pipeFails=pipeFails+1;pipeFailRun=pipeFailRun+1;native_legacy_gpu_fallback_observed(status);\n'
    '            if(pipeRetired[slot])native_legacy_early_failures=native_legacy_early_failures+1;\n'
    '            else pipeBypassRequest=request;\n'
    '            if(pipeFailRun>=3) {pipeOn=false;IOLog("[fb] pipe: three copies failed in a row (last status 0x%x); the pipeline is off for this boot\\n",(unsigned)status);}\n'
    '            pipeState[slot]=PipeFree;gpuRetired=false;transferred=false;kickSwapQueue();return;\n'
    '        }\n'
    '        pipeFailRun=0;pipeTimeoutRun=0;pipeFrames=pipeFrames+1;pipeCopyNs=pipeCopyNs+ns;if(ns>pipeCopyMaxNs)pipeCopyMaxNs=ns;\n'
    '        // A copy slower than the direct path\'s whole frame (17 ms) leaves nothing to gain: judged once, several minutes after\n'
    '        // boot, on copies 16384..16447. The first ones wait behind the first screens\' rendering (31 ms for the first on TB371FC,\n'
    '        // 151 ms during the boot storm of 2026-12-27, and the compositor still took 324 ms of CPU a frame three minutes in).\n'
    '        if(pipeFrames==16383u)pipeCopyMark=pipeCopyNs;\n'
    '        if(pipeFrames==16447u && (pipeCopyNs-pipeCopyMark)/64u>kPipeSlowCopyNs) {\n'
    '            pipeOn=false;IOLog("[fb] pipe: a copy takes %llu us, as long as the direct path\'s frame; the pipeline is off for this boot\\n",\n'
    '                                (uint64_t)((pipeCopyNs-pipeCopyMark)/64000u));\n'
    '        }\n'
    '        native_legacy_transfer_observed(kIOReturnSuccess,request,gpuLength);\n'
    '        gpuRetired=false;\n'
    '        pipeState[slot]=PipeReady;pipeReady=slot;\n'
    '        if(!latchRequest)pipeFlip(slot);\n'
    '        kickSwapQueue();\n'
    '        if((pipeFrames&127u)==1u)\n'
    '            IOLog("[fb] pipe: frames=%u waits=%u refused=%u fails=%u timeouts=%u unretired=%u copy_us=%llu max_us=%llu latch_us=%llu max_latch_us=%llu\\n",\n'
    '                  pipeFrames,pipeWaits,pipeRefused,pipeFails,pipeTimeouts,pipeUnretired,(uint64_t)(pipeCopyNs/1000/pipeFrames),(uint64_t)(pipeCopyMaxNs/1000),\n'
    '                  (uint64_t)(pipeLatchNs/1000/pipeFrames),(uint64_t)(pipeLatchMaxNs/1000));\n'
    '    }\n'
    '    // Points the display engine at a copied frame and starts its latch poll. Its swap completed at the take, so the compositor\n'
    '    // already renders the next frame; the latch only frees the frame that was on screen until then.\n'
    '    void pipeFlip(int slot) {\n'
    '        pipeReady=-1;pipeState[slot]=PipePending;pipePending=slot;\n'
    '        flip(pipeIova[slot],pipeStride);directBoot=false;\n'
    '        native_legacy_direct[0]=native_legacy_direct[0]+1;stat(9);note(4,slot,nullptr);\n'
    '        shadowValid=false;pipeScanning=true;pipeLatching=true;latchRequest=pipeSwap[slot];\n'
    '        latchStart=mach_absolute_time();latchTimer->setTimeoutUS(500);\n'
    '    }\n'
    '    // The engine latched a pipeline flip: the frame it scanned until now is free, and the frame whose copy ended meanwhile goes out.\n'
    '    // A swap the family would not complete at the take completes here, as a direct flip\'s does.\n'
    '    void pipeLatched(uint64_t ns) {\n'
    '        const int slot=pipePending;\n'
    '        stat(10);note(5,slot,nullptr);pipeLatchNs=pipeLatchNs+ns;if(ns>pipeLatchMaxNs)pipeLatchMaxNs=ns;\n'
    '        if(pipeShown>=0)pipeState[pipeShown]=PipeFree;\n'
    '        pipeState[slot]=PipeShown;pipeShown=slot;pipePending=-1;pipeLatching=false;latchRequest=nullptr;\n'
    '        // A swap the family would not complete at the take completes here, as a direct flip\'s does; asked once, like theirs.\n'
    '        if(!pipeRetired[slot]) {pipeRetired[slot]=true;finishTransfer(pipeSwap[slot],true);}\n'
    '        if(pipeReady>=0)pipeFlip(pipeReady);\n'
    '        kickSwapQueue();\n'
    '    }\n'
    '    // No completion from the client in time: the frame in flight is lost. One copy can wait that long behind other work on the GPU\'s\n'
    '    // one ring (the first screens of a boot: 151 ms on TB371FC, 2026-12-27, when a single such wait turned the pipeline off and\n'
    '    // the boot ran on the direct path); three in a row mean a client that hangs or went away without its abort, and then the\n'
    '    // pipeline stays off for this boot. A completion that still comes finds no request.\n'    '    void pipeTick() {\n'
    '        if(pipeFill<0)return;\n'
    '        uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time()-pipeOfferAt,&ns);\n'
    '        if(ns<kPipeCopyTimeoutNs) {pipeTimer->setTimeoutUS(2000);return;}\n'
    '        pipeTimeouts=pipeTimeouts+1;pipeTimeoutRun=pipeTimeoutRun+1;\n'    '        const int slot=pipeFill;pipeFill=-1;pipeState[slot]=PipeFree;\n'
    '        if(!pipeRetired[slot])pipeBypassRequest=pipeSwap[slot];\n'
    '        gpuRequest=nullptr;gpuRetired=false;\n'
    '        native_legacy_early_failures=native_legacy_early_failures+1;native_legacy_gpu_fallback_observed(kIOReturnTimeout);\n'
    '        if(pipeTimeoutRun>=3) {\n'
    '            pipeOn=false;IOLog("[fb] pipe: no completion in %llu us, three in a row; the pipeline is off for this boot\\n",(uint64_t)(ns/1000));\n'
    '        } else\n'
    '            IOLog("[fb] pipe: no completion in %llu us (the %u. in a row); the frame is lost, the pipeline stays on\\n",(uint64_t)(ns/1000),pipeTimeoutRun);\n'
    '        transferred=false;kickSwapQueue();\n'
    '    }\n'
    '    // Back to the boot loader\'s memory (the blank frame and the copy are drawn there).\n'
    '    void directToBoot() {\n')

# A direct flip or the boot memory takes the engine off a private frame: the screenshot reads a surface again.
replace(
    '        flip(directSlots[slot].iova,uint32_t(sourceStride));directBoot=false;\n',
    '        pipeScanning=false;\n'
    '        flip(directSlots[slot].iova,uint32_t(sourceStride));directBoot=false;\n')
replace(
    '        if(!directOn || directBoot)return;\n'
    '        flip(kBootIova,kBootStride);directBoot=true;shownSlot=-1;\n',
    '        if(!directOn || directBoot)return;\n'
    '        pipeScanning=false;\n'
    '        flip(kBootIova,kBootStride);directBoot=true;shownSlot=-1;\n')

# The GPU client's completion ends a pipeline frame here, before the original copy paths.
replace(
    '        gpuRequest=nullptr;\n'
    '        if(gpuRetired) {\n',
    '        gpuRequest=nullptr;\n'
    '        if(pipeFill>=0) {finishPipeCopy(request,status);return;}\n'
    '        if(gpuRetired) {\n')

# stop(): forget the pipeline's in-flight state and its timer; a restarted display maps the frames again.
replace(
    '        directOn=false;\n'
    '        if(logicalPM){PMstop();logicalPM=false;}\n'
    '        primary=false;IOMobileFramebufferLegacy::stop(provider);OSSafeReleaseNULL(bootMapping);\n',
    '        if(pipeTimer) {pipeTimer->cancelTimeout();if(IOWorkLoop *loop=getWorkLoop())loop->removeEventSource(pipeTimer);OSSafeReleaseNULL(pipeTimer);}\n'
    '        pipeFill=-1;pipeReady=-1;pipePending=-1;pipeShown=-1;pipeLatching=false;pipeScanning=false;pipeOn=false;pipeTried=false;pipeBypassRequest=nullptr;\n'
    '        OSSafeReleaseNULL(pipeMap);if(pipeMemory) {pipeMemory->complete();pipeMemory->release();pipeMemory=nullptr;}\n'
    '        directOn=false;\n'
    '        if(logicalPM){PMstop();logicalPM=false;}\n'
    '        primary=false;IOMobileFramebufferLegacy::stop(provider);OSSafeReleaseNULL(bootMapping);\n')

# kickOnce: while a frame is being copied or a pipeline flip is latching, no frame goes out through the display's own paths. The
# blank frame (further down, before anything else) and a half-float one draw the boot memory: under a copy in flight the copied
# frame would be flipped on top of the black one when its copy ends, and their latch would be taken by the pipeline's poll.
# Both end with a kick of the queue, which takes the frame again.
replace(
    '        if(!request || !isValidated(request)){stat(4);return;}\n'
    '        // This bounded first-frame transfer preserves the original queue\'s\n',
    '        if(!request || !isValidated(request)){stat(4);return;}\n'
    '        // fb-pipe: a copy in flight or a pipeline flip latching ends with a kick of the queue; a blank or half-float frame drawn now\n'
    '        // would have the copied frame flipped on top of it, and its latch taken for the pipeline\'s. It waits for that kick.\n'
    '        if(pipeFill>=0 || pipeLatching) {pipeWaits=pipeWaits+1;stat(2);return;}\n'
    '        // This bounded first-frame transfer preserves the original queue\'s\n')

# kickOnce: the pipeline takes a BGRA frame before the direct and copy paths.
replace(
    '        if(directOn && !half && !gpuBypass && latchRequest)stat(5);\n',
    '        if(!half && offerPipe(request,surface,memory,sourceStride,width,height,length,video.v_rowBytes))return;\n'
    '        if(directOn && !half && !gpuBypass && latchRequest)stat(5);\n')

# The display's own GPU copy writes the scanout memory the client maps. With a presenter that hands out private frames (fb-pipe=1
# with fb-gpu=1) that is the first of them, which the engine scans only through the pipeline: without direct scanout, or when
# the frames could not be mapped, a frame copied there is never seen. So no frame goes that way then; it takes the copy to the
# boot memory. (The client maps what the presenter started with, so there is no moment where the two disagree.)
replace(
    '        if(!gpuBypass && native_legacy_gpu_offer(this,memory,sourceStride,width,height,half?halfOfferFormat():NGP_BGRX8888)) {\n',
    '        if(!gpuBypass && !pipeMemory && !native_legacy_pipe_slots() && native_legacy_gpu_offer(this,memory,sourceStride,width,height,half?halfOfferFormat():NGP_BGRX8888)) {\n')

# The family cancelled its swaps: forget the frames that were copied and waiting; a completion of the display's own GPU copy that
# still comes finds no request. The pipeline's copy in flight is left to finish: a completion that came for nothing would be
# taken for the next offer's (the client completes one offer at a time, and a new frame can be offered before this copy ends),
# so the frame keeps its request, goes out when it is copied, and its swap, if the family still holds it, completes at the latch.
replace(
    '        gpuRequest=nullptr;gpuRetired=false;transferred=false;\n'
    '        heldRequest=nullptr;heldSurface=nullptr;heldMemory=nullptr;\n',
    '        gpuRequest=nullptr;gpuRetired=false;transferred=false;\n'
    '        heldRequest=nullptr;heldSurface=nullptr;heldMemory=nullptr;pipeBypassRequest=nullptr;\n'
    '        for(unsigned k=0;k<kPipeSlots;++k)if(pipeState[k]==PipeReady)pipeState[k]=PipeFree;\n'
    '        pipeReady=-1;if(pipeFill<0 && pipeTimer)pipeTimer->cancelTimeout();if(pipeFill>=0)gpuRequest=pipeSwap[pipeFill];\n')

path.write_text(text, encoding='utf-8')
print('pipeb: fb-pipe=1 gives the display a frame pipeline over two private scanout frames (swap completes at the take, copy, flip, latch frees; watchdog and three-failure cutoff)')
