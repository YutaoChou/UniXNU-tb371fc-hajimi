// SPDX-License-Identifier: BSD-2-Clause-Patent
/* Stands in for the QCA6390 Wi-Fi stack (J716fWifiStack.cpp, J716fWifiNet.cpp, J716fAth11k.c, linked only through
 * scripts/build-j716f-wifi.py) in a kernel built without libJ716fWifi.a.
 *
 * The board sources reach the stack through weak imports and null checks, but the kernel link of run 51075415042 refused
 * j716f_wifi_log and j716f_wifi_snapshot as undefined although every reference to them was weak, so each name the compiled
 * board sources use gets a definition here: the debug console's two Wi-Fi views report the stack as absent, stage 6 and the
 * register trace do nothing, and the trace's clock hook stays as the probe sets it. The RPMh adapter, the staged probe and
 * the firmware reader (tb371_rpmh_*, tb371_wifi_*, j716f_wifi_init, sheng_fw_*) are the real files; they are compiled by
 * scripts/build-j716f-display-keystore.py next to this one.
 *
 * The real stack defines the same names. When it is linked, drop this file from that script. */
#include <IOKit/IOLib.h>
#include <sys/systm.h>
#include <stddef.h>
#include <stdint.h>

extern "C" volatile uint32_t tb371_wifi_stats[28];

extern "C" {
uint64_t (*volatile nw_wifi_wr_clock)(void) = nullptr;
}

static void note(char *out, size_t cap, const char *view) {
    if (!out || cap < 128) return;
    // [0] stage (negative: the step that failed), [1] power-domain vote, [13] endpoint vendor/device id.
    snprintf(out, cap, "[usb] %s: stage %d vote %08x endpoint %08x | full Wi-Fi stack not linked into this kernel\r\n",
             view, static_cast<int32_t>(tb371_wifi_stats[0]), tb371_wifi_stats[1], tb371_wifi_stats[13]);
}

extern "C" void j716f_wifi_snapshot(char *out, size_t cap) {
    note(out, cap, "WIFI");
}

extern "C" void j716f_wifi_log(char *out, size_t cap) {
    note(out, cap, "WIFILOG");
}

extern "C" void tb371_wifi_stack_run(uint64_t barPa) {
    (void)barPa;
    IOLog("[J716F wifi] stage 6 asked for BAR %#llx, but the full Wi-Fi stack is not linked into this kernel\n",
          static_cast<unsigned long long>(barPa));
}

extern "C" void nw_wifi_wr_note(uint32_t off, uint32_t v) {
    (void)off;
    (void)v;
}
