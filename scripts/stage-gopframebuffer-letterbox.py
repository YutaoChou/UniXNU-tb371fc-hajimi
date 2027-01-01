#!/usr/bin/env python3
"""Stage the fb-width/fb-height letterbox in the core's NativeLegacyDisplay.cpp (GopFramebuffer 96c18349).

The panel keeps the bootloader's timing (2944x1840 on TB371FC); with fb-width/fb-height set, iOS lays out at that
many pixels (points = pixels / display-scale) and the display's two VIG pipes fetch the smaller picture 1:1,
centred, the rest of the panel staying black. Without the boot arguments nothing changes: every replacement is
inert when rectW is zero. Run after the SM8250 constants step (the anchors below do not touch those lines).

usage: stage-gopframebuffer-letterbox.py <NativeLegacyDisplay.cpp>
Exits 1 if any anchor is not found exactly once, so a drifted core fails the build instead of silently
compiling the unpatched driver.
"""
import sys
from pathlib import Path

RECT = '''    // fb-width/fb-height: the panel keeps its timing; iOS lays out at a standard iPad size (points = pixels/2) and
    // the two pipes fetch that smaller picture 1:1, centred, the rest of the panel staying black. The compositor's
    // surface and the boot memory both hold the picture at (0,0), so one rectangle pair serves both.
    uint32_t rectW=0,rectH=0,panelW=0,panelH=0;
    void rectProgram() {
        if(!rectW || !mdp)return;
        // Coordinates in units of 4 pixels (16 bytes), the DPU's fetch/destination granularity; the split sits
        // where ABL's right pipe starts (panelW/2) so each pipe stays inside its own layer mixer.
        const uint32_t dx=((panelW-rectW)/2u)&~3u,dy=((panelH-rectH)/2u)&~3u;
        const uint32_t left=panelW/2u-dx,right=rectW-left;
        for(unsigned k=0;k<2;++k) {
            const uint32_t w=k?right:left;
            mdp[(kVig[k]+0x00)/4]=(rectH<<16)|w;          // SRC_SIZE
            mdp[(kVig[k]+0x08)/4]=k?left:0u;              // SRC_XY: where this pipe starts in the picture
            mdp[(kVig[k]+0x0c)/4]=(rectH<<16)|w;          // OUT_SIZE
            mdp[(kVig[k]+0x10)/4]=(dy<<16)|(k?panelW/2u:dx); // OUT_XY: centred on the panel, right pipe at its mixer
        }
    }'''

PAIRS = [
    # members + the rectangle writer, right after the pipe constants (rewritten by the SM8250 constants step)
    ('static constexpr uint32_t kVig[2]={0x4000,0x6000},kCtlFlush=0x1018,kBootIova=0x9c000000U,kBootStride=0x2e00;',
     'static constexpr uint32_t kVig[2]={0x4000,0x6000},kCtlFlush=0x1018,kBootIova=0x9c000000U,kBootStride=0x2e00;\n' + RECT),
    # every flip (client surface or boot memory) reprograms the rectangles: ten MMIO writes
    ('for(uint32_t vig:kVig){mdp[(vig+0x14)/4]=iova;mdp[(vig+0x24)/4]=stride&0xffff;}',
     'for(uint32_t vig:kVig){mdp[(vig+0x14)/4]=iova;mdp[(vig+0x24)/4]=stride&0xffff;}\n        if(rectW)rectProgram();'),
    # the picture must fit the boot memory, no longer fill it: blank swap
    ('blank.v_width!=bw || blank.v_height!=bh || blank.v_depth!=32 || blank.v_rotate ||',
     'blank.v_width<bw || blank.v_height<bh || blank.v_depth!=32 || blank.v_rotate ||'),
    # client swap
    ('video.v_width!=width || video.v_height!=height || video.v_depth!=32 || video.v_rotate ||',
     'video.v_width<width || video.v_height<height || video.v_depth!=32 || video.v_rotate ||'),
    # diagnostic snapshot
    ('video.v_width!=width || video.v_height!=height || video.v_rowBytes<uint64_t(width)*4)return kIOReturnSuccess;',
     'video.v_width<width || video.v_height<height || video.v_rowBytes<uint64_t(width)*4)return kIOReturnSuccess;'),
    # start: the boot argument picks the layout size
    ('installBootDimensions((uint32_t)video.v_width,(uint32_t)video.v_height);',
     'panelW=(uint32_t)video.v_width;panelH=(uint32_t)video.v_height;\n'
     '            uint32_t fw=0,fh=0;PE_parse_boot_argn("fb-width",&fw,sizeof(fw));PE_parse_boot_argn("fb-height",&fh,sizeof(fh));\n'
     '            if(fw && fh && !(fw&3u) && !(fh&3u) && fw<=panelW && fh<=panelH){rectW=fw;rectH=fh;IOLog("NativeLegacyDisplay: letterbox %ux%u in %ux%u (fb-width/fb-height)\\n",rectW,rectH,panelW,panelH);}\n'
     '            installBootDimensions(rectW?rectW:(uint32_t)video.v_width,rectH?rectH:(uint32_t)video.v_height);'),
    ('valid=width==video.v_width && height==video.v_height;',
     'valid=width==(rectW?rectW:(uint32_t)video.v_width) && height==(rectH?rectH:(uint32_t)video.v_height);'),
]


def main():
    path = Path(sys.argv[1])
    text = path.read_text(encoding="utf-8")
    bad = []
    for old, new in PAIRS:
        n = text.count(old)
        if n == 1:
            text = text.replace(old, new)
        else:
            bad.append((n, old[:80]))
    if bad:
        for n, old in bad:
            print(f"letterbox: anchor found {n} times: {old}")
        return 1
    path.write_text(text, encoding="utf-8")
    print(f"letterbox: {len(PAIRS)} replacements applied to {path.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
