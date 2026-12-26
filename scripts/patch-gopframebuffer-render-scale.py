#!/usr/bin/env python3
"""Give the pinned GopFramebuffer's legacy display a smaller render size with DPU upscaling.

Usage: patch-gopframebuffer-render-scale.py <path to NativeLegacyDisplay.cpp>

The core's direct-scanout display (`dpu-scanout=2`) publishes the firmware framebuffer's size as the display
size, so the compositor renders 2944x1840 on TB371FC and the display's two pipes read it 1:1. That is
5.4 MP a frame for the GPU. With boot-args `fb-render-w=<px> fb-render-h=<px>` the display publishes the
smaller size instead (the compositor renders it) and the two VIG pipes upscale it to the panel through their
QSEED3LITE scalers, each reading half the width as before.

The edit is three exact-anchor replacements on the checked-out file, each required to match the pinned
revision exactly once (twice for the video comparison), so a core update that moves this code fails the
build instead of silently dropping the feature:

  1. startHardware installs the render size as the display size (validated round trip through the base class).
  2. The transfer, blank and snapshot paths that compared the firmware video with the display size
     accept a display that is smaller than the video (they copy the visible rectangle).
  3. startDirect programs the pipes once: source rectangle and scaler registers; flip() keeps writing
     the address and the surface stride per frame.

Scaler register model (mainline drivers/gpu/drm/msm/disp/dpu1, sm8250: `_VIG_SBLK` scaler at SSPP+0x300,
dpu_plane.c `_dpu_plane_setup_scaler3`, dpu_hw_util.c `dpu_hw_setup_scaler3`): bilinear Y/RGB and alpha
filters, phase step = 2^21 * src / dst, phase init 0, preload 4x3, blend on, no coefficient LUT
(`lut_flag = 0`: qseed3lite keeps its own filters), pixel extension request = the source rectangle.
"""
import sys
from pathlib import Path

path = Path(sys.argv[1])
text = path.read_text(encoding="utf-8")


def replace(old: str, new: str, count: int) -> None:
    global text
    found = text.count(old)
    if found != count:
        raise SystemExit(f'render-scale: anchor found {found} times, expected {count}: {old[:70]!r}')
    text = text.replace(old, new)


replace(
    'installBootDimensions((uint32_t)video.v_width,(uint32_t)video.v_height);\n'
    '            uint32_t width=0,height=0;getDisplayDimensions(&width,&height);\n'
    '            valid=width==video.v_width && height==video.v_height;',
    'uint32_t renderWidth=video.v_width,renderHeight=video.v_height;renderSize(renderWidth,renderHeight);\n'
    '            installBootDimensions(renderWidth,renderHeight);\n'
    '            uint32_t width=0,height=0;getDisplayDimensions(&width,&height);\n'
    '            valid=width==renderWidth && height==renderHeight;',
    1)

replace('video.v_width!=width || video.v_height!=height', 'video.v_width<width || video.v_height<height', 2)
replace('blank.v_width!=bw || blank.v_height!=bh', 'blank.v_width<bw || blank.v_height<bh', 1)

HELPERS = '''    // fb-render-w/fb-render-h: the compositor renders a smaller surface and the two pipes upscale it to the panel,
    // each reading half the width (the firmware left the pipes 1:1 on its own framebuffer). Only the source rectangle
    // and the QSEED3LITE scaler change; output rectangle, format and the mixer stay as the firmware programmed them.
    // Scaler values follow the mainline sm8250 driver: bilinear Y/RGB and alpha filters, phase step 2^21*src/dst,
    // preload 4x3, blend on, no coefficient LUT (qseed3lite keeps its own), pixel-extension request = source rectangle.
    uint32_t renderW=0,renderH=0;
    void renderSize(uint32_t &w,uint32_t &h) {
        uint32_t rw=0,rh=0;
        PE_parse_boot_argn("fb-render-w",&rw,sizeof(rw));PE_parse_boot_argn("fb-render-h",&rh,sizeof(rh));
        if(rw && rh && !(rw&1u) && !(rh&1u) && rw<=w && rh<=h){w=rw;h=rh;renderW=rw;renderH=rh;}
    }
    void renderScale() {
        if(!renderW || !mdp)return;
        const uint32_t out=mdp[(kVig[0]+0x0cu)/4],outW=out&0xffffu,outH=out>>16,half=renderW/2u;
        if(!outW || !outH)return;
        const uint32_t stepX=(uint32_t)((1ull<<21)*half/outW),stepY=(uint32_t)((1ull<<21)*renderH/outH);
        const uint32_t size=half|(renderH<<16),dst=outW|(outH<<16);
        for(uint32_t i=0;i<2;++i) {
            const uint32_t pipe=kVig[i],sc=pipe+0x300u;
            mdp[(pipe+0x00u)/4]=size;                       // SSPP_SRC_SIZE: this pipe's half of the render surface
            mdp[(pipe+0x08u)/4]=i*half;                     // SSPP_SRC_XY: left half at 0, right half at half the width
            mdp[(sc+0x04u)/4]=0xa0014401u;                  // QSEED3 OP_MODE: enable, BIL, blend, alpha enable+BIL, not DX
            mdp[(sc+0x10u)/4]=stepX;mdp[(sc+0x14u)/4]=stepY;
            mdp[(sc+0x18u)/4]=stepX;mdp[(sc+0x1cu)/4]=stepY;
            mdp[(sc+0x20u)/4]=0x03040304u;                  // QSEED3_PRELOAD: 4 horizontal, 3 vertical, every plane
            mdp[(sc+0x40u)/4]=size;mdp[(sc+0x44u)/4]=size;mdp[(sc+0x48u)/4]=dst;
            for(uint32_t ext=0x100u;ext<=0x120u;ext+=0x10u){mdp[(pipe+ext)/4]=0;mdp[(pipe+ext+4u)/4]=0;mdp[(pipe+ext+8u)/4]=size;}
        }
        printf("[fb] render scale: %ux%u -> %ux%u, half %ux%u, step x=%u y=%u, scaler 0x%08x, op 0x%08x, fmt 0x%08x\\n",
               renderW,renderH,outW,outH,half,renderH,stepX,stepY,mdp[(kVig[0]+0x300u)/4],mdp[(kVig[0]+0x038u)/4],mdp[(kVig[0]+0x030u)/4]);
        __asm__ volatile("dsb sy" ::: "memory");
        mdp[kCtlFlush/4]=0x3;
    }
    void startDirect() {'''

replace('    void startDirect() {', HELPERS, 1)
replace('directOn=true;gDirectDisplay=this;', 'directOn=true;gDirectDisplay=this;renderScale();', 1)

path.write_text(text, encoding='utf-8')
print('render-scale: display may render at fb-render-w x fb-render-h with DPU upscaling')
