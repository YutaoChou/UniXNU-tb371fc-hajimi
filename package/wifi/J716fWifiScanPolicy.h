// SPDX-License-Identifier: BSD-2-Clause-Patent
// Scan caching and staleness policy for J716fWifiNet.cpp
// (ported from upstream UniXNU-sheng package/WifiScanPolicy.h). Host-tested by
// package/wifi/tests/J716fWifiScanTest.c.
#ifndef J716F_WIFI_SCAN_POLICY_H
#define J716F_WIFI_SCAN_POLICY_H
#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#define SHENG_WIFI_HELD_MS 60000u
#define SHENG_WIFI_LINK_SETTLE_MS 15000u
#define SHENG_WIFI_RESCAN_MS 20000u
#define SHENG_WIFI_AIR_CHANNELS 64u

struct sheng_wifi_air {
    uint64_t every_ms;
    uint32_t mhz[SHENG_WIFI_AIR_CHANNELS];
    uint64_t at_ms[SHENG_WIFI_AIR_CHANNELS];
};

enum sheng_wifi_link {
    ShengWifiLinkNone,
    ShengWifiLinkJoining,
    ShengWifiLinkUp,
};

static inline bool sheng_wifi_held_stale(uint32_t age_ms)
{
    return age_ms > SHENG_WIFI_HELD_MS;
}

static inline void sheng_wifi_air_mark(
    struct sheng_wifi_air *air, const uint32_t *mhz, size_t count, uint64_t now_ms)
{
    if (!count) {
        air->every_ms = now_ms;
        return;
    }
    for (size_t i = 0; i < count; ++i) {
        size_t place = 0;
        for (size_t slot = 0; slot < SHENG_WIFI_AIR_CHANNELS; ++slot) {
            if (air->mhz[slot] == mhz[i]) {
                place = slot;
                break;
            }
            if (air->at_ms[slot] < air->at_ms[place]) {
                place = slot;
            }
        }
        air->mhz[place] = mhz[i];
        air->at_ms[place] = now_ms;
    }
}

static inline bool sheng_wifi_air_recent(uint64_t at_ms, uint64_t now_ms)
{
    return at_ms && now_ms >= at_ms && now_ms - at_ms < SHENG_WIFI_RESCAN_MS;
}

static inline bool sheng_wifi_scan_on_air(
    const struct sheng_wifi_air *air, enum sheng_wifi_link link, uint64_t link_ms,
    bool held, const uint32_t *mhz, size_t count, uint64_t now_ms)
{
    if (link == ShengWifiLinkNone || !held) return true;
    if (link == ShengWifiLinkJoining || link_ms < SHENG_WIFI_LINK_SETTLE_MS) return false;
    if (sheng_wifi_air_recent(air->every_ms, now_ms)) return false;
    if (!count) return true;
    for (size_t i = 0; i < count; ++i) {
        size_t slot = 0;
        while (slot < SHENG_WIFI_AIR_CHANNELS && air->mhz[slot] != mhz[i]) ++slot;
        if (slot == SHENG_WIFI_AIR_CHANNELS || !sheng_wifi_air_recent(air->at_ms[slot], now_ms)) {
            return true;
        }
    }
    return false;
}

#endif
