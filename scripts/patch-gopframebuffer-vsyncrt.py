#!/usr/bin/env python3
"""Give the pinned GopFramebuffer's vsync tick a runtime refresh rate, so the debug port can A/B the pacing without a reflash.

Usage: patch-gopframebuffer-vsyncrt.py <path to NativeLegacyDisplay.cpp>

The tick's rate comes from boot-arg vsync=<Hz> once, when startVsync() creates vsyncTimer, and the family reports the
same rate's minimum refresh interval to the render server (getRefreshAttributes re-reads native_legacy_refresh_hz per
query, so the rate was only ever changeable by repacking with a different boot argument and reflashing). This patch
adds one C entry point, native_legacy_set_vsync_hz(unsigned hz), that the J716F USB debug terminal calls from its
`vsync <Hz>` command (the device probe answers native_legacy_refresh_hz with a runtime value, so the timer that has
not been created yet, the refresh properties of a later query and the next startVsync all follow the same answer):

  1..240  validated, then applied on the display's work loop: vsyncHz and vsyncInterval (1e9/hz, converted to
          absolutetime) change for the next deadline, an armed tick is moved one full new interval out (no immediate
          catch-up burst; vsyncTick's own late guard keeps a deadline that passed from firing twice), the family
          republishes the display's refresh properties (the render server paces its display timer by the minimum
          interval they carry), and the tick reports event 5 at the new rate. With no timer yet (no vsync client has
          registered, or the boot argument was absent at start) only the target is recorded and startVsync uses it
          when it creates the timer.
  else    kIOReturnBadArgument.

The setter is reached through a static instance pointer recorded by startVsync and cleared by stopVsync (free() runs
it), so a stopped display answers kIOReturnNotReady instead of a dangling tick retune. Applying under
IOWorkLoop::runAction puts the change under the same gate vsyncTick and the vsync client registration run on, so the
tick never sees a half-updated interval. Without the device probe (no strong native_legacy_refresh_hz) and with
nobody calling the new entry point every path stays the original one: gVsyncTargetHz stays 0, so startVsync still
paces by the boot argument alone.

Six exact-anchor replacements, each required to match the pinned revision exactly once, so a core update that moves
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
        raise SystemExit(f'vsyncrt: anchor found {found} times: {old[:70]!r}')
    text = text.replace(old, new)


# The instance the setter reaches (startVsync records it, stopVsync clears it) and a target set before the timer
# existed. Both live next to gDirectDisplay, which native_legacy_direct_snapshot reaches the same way.
replace(
    'class NativeLegacyDisplay;\n'
    'static NativeLegacyDisplay *gDirectDisplay=nullptr;\n'
    'extern "C" void native_legacy_direct_snapshot(void);\n',
    'class NativeLegacyDisplay;\n'
    'static NativeLegacyDisplay *gDirectDisplay=nullptr;\n'
    '// The instance whose vsync tick runs (startVsync records it, stopVsync clears it, free() runs stopVsync), so the\n'
    '// debug port\'s native_legacy_set_vsync_hz reaches the tick from any thread. A target the setter recorded before\n'
    '// the timer existed waits here for startVsync, which prefers it while the boot argument gives nothing.\n'
    'static NativeLegacyDisplay *gVsyncDisplay=nullptr;\n'
    'static unsigned gVsyncTargetHz=0;\n'
    'extern "C" void native_legacy_direct_snapshot(void);\n')

# The gated application lives on the class (public: the free setter below calls it) so the private tick state needs no
# friend; gpuComplete's block is the public section's own door.
replace(
    'public:\n'
    '    // Called by the GPU client\'s completion (any thread): the swap is finished on the framebuffer\'s work loop.\n'
    '    void gpuComplete(int status) {\n',
    'public:\n'
    '    // Runtime retune of the tick (native_legacy_set_vsync_hz runs this through the work loop\'s runAction, the same\n'
    '    // gate vsyncTick and the vsync client registration use, so the tick never sees a half-updated interval): the rate\n'
    '    // and the interval change for the next deadline, an armed tick is moved one full new interval out (no immediate\n'
    '    // catch-up burst; vsyncTick\'s late guard keeps a deadline that passed from firing twice), and the family\n'
    '    // republishes the refresh properties the render server paces by. At or below 60 Hz getRefreshAttributes keeps the\n'
    '    // generic words (its own hz<=60 branch), above 60 the new minimum interval goes out. No timer yet: only the\n'
    '    // target is recorded, and startVsync uses it when it creates the timer.\n'
    '    IOReturn applyVsyncHz(unsigned hz) {\n'
    '        if(!hz || hz>240)return kIOReturnBadArgument;\n'
    '        if(!vsyncTimer) {gVsyncTargetHz=hz;return kIOReturnSuccess;}\n'
    '        vsyncHz=hz;\n'
    '        nanoseconds_to_absolutetime(1000000000ull/hz,&vsyncInterval);\n'
    '        if(vsyncArmed) {vsyncNext=mach_absolute_time()+vsyncInterval;vsyncTimer->wakeAtTime(vsyncNext);}\n'
    '        native_legacy_set_refresh_properties(this);\n'
    '        native_legacy_vsync_observed(5,hz);\n'
    '        return kIOReturnSuccess;\n'
    '    }\n'
    '    // Called by the GPU client\'s completion (any thread): the swap is finished on the framebuffer\'s work loop.\n'
    '    void gpuComplete(int status) {\n')

# startVsync: record the instance for the setter (before the early returns, so a display whose timer was never created
# is still reachable), and prefer a target recorded before the timer existed.
replace(
    '    void startVsync() {\n'
    '        unsigned hz=native_legacy_refresh_hz();\n'
    '        if(!hz || hz>240 || !primary || !bootMapping || vsyncTimer)return;\n',
    '    void startVsync() {\n'
    '        unsigned hz=native_legacy_refresh_hz();\n'
    '        // A target the debug port set before the timer existed (native_legacy_set_vsync_hz with no vsync client yet)\n'
    '        // is what this rate starts with when the timer is created; the device probe\'s strong native_legacy_refresh_hz\n'
    '        // answers the same value, so this only carries a build whose probe lacks the runtime override.\n'
    '        if(!hz && gVsyncTargetHz)hz=gVsyncTargetHz;\n'
    '        gVsyncDisplay=this;\n'
    '        if(!hz || hz>240 || !primary || !bootMapping || vsyncTimer)return;\n')

# stopVsync: forget the instance on the way down (stop() and free() both run this), timer or no timer, so the setter
# answers kIOReturnNotReady for a stopped display instead of touching it.
replace(
    '    void stopVsync() {\n'
    '        if(!vsyncTimer)return;\n'
    '        vsyncTimer->cancelTimeout();\n'
    '        if(IOWorkLoop *loop=getWorkLoop())loop->removeEventSource(vsyncTimer);\n'
    '        OSSafeReleaseNULL(vsyncTimer);vsyncArmed=false;\n'
    '    }\n',
    '    void stopVsync() {\n'
    '        if(!vsyncTimer) {if(gVsyncDisplay==this)gVsyncDisplay=nullptr;return;}\n'
    '        vsyncTimer->cancelTimeout();\n'
    '        if(IOWorkLoop *loop=getWorkLoop())loop->removeEventSource(vsyncTimer);\n'
    '        OSSafeReleaseNULL(vsyncTimer);vsyncArmed=false;\n'
    '        if(gVsyncDisplay==this)gVsyncDisplay=nullptr;\n'
    '    }\n')

# The entry point, next to the snapshot getter: same shape, a free function over a static instance pointer. getWorkLoop
# from a foreign thread and the lambda-to-Action runAction are the shapes gpuComplete and startVsync already use.
replace(
    'extern "C" void native_legacy_direct_snapshot(void) {if(gDirectDisplay)gDirectDisplay->snapshot();}\n',
    'extern "C" void native_legacy_direct_snapshot(void) {if(gDirectDisplay)gDirectDisplay->snapshot();}\n'
    '// Runtime refresh pacing (the debug port\'s vsync <Hz>): 1..240 applied on the display\'s work loop (applyVsyncHz\n'
    '// above), anything else rejected. With the display not started (never, or after stop/free) kIOReturnNotReady. Builds\n'
    '// without a caller keep their original pacing; a caller without this symbol (an older core) reports not supported.\n'
    'extern "C" IOReturn native_legacy_set_vsync_hz(unsigned hz) {\n'
    '    if(!hz || hz>240)return kIOReturnBadArgument;\n'
    '    NativeLegacyDisplay *display=gVsyncDisplay;\n'
    '    if(!display)return kIOReturnNotReady;\n'
    '    IOWorkLoop *loop=display->getWorkLoop();\n'
    '    if(!loop)return kIOReturnNotReady;\n'
    '    return loop->runAction([](OSObject *owner,void *a0,void *,void *,void *)->IOReturn {\n'
    '        return static_cast<NativeLegacyDisplay *>(owner)->applyVsyncHz(*static_cast<unsigned *>(a0));\n'
    '    },display,&hz);\n'
    '}\n')

path.write_text(text, encoding='utf-8')
print('vsyncrt: native_legacy_set_vsync_hz retunes the vsync tick and the refresh properties at runtime (debug port vsync <Hz>; the J716F probe answers native_legacy_refresh_hz with the runtime value)')
