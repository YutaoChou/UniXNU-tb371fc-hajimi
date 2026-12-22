// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests for J716fWifiScan.h and J716fWifiScanPolicy.h.
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "J716fWifiScan.h"
#include "J716fWifiScanResult.h"
#include "J716fWifiScanPolicy.h"

static void put_u32(uint8_t *buf, size_t off, uint32_t v)
{
    memcpy(buf + off, &v, 4);
}

static void test_caps(void)
{
    uint8_t caps[SHENG_WIFI_CAPS_BYTES];
    sheng_wifi_caps_fill(caps);
    assert((caps[SHENG_WIFI_CAP_NAMED_SCAN / 8] & (1u << (SHENG_WIFI_CAP_NAMED_SCAN % 8))) != 0);
    assert((caps[SHENG_WIFI_CAP_SCAN_DONE_EVENT / 8] & (1u << (SHENG_WIFI_CAP_SCAN_DONE_EVENT % 8))) != 0);
    assert((caps[2 / 8] & (1u << (2 % 8))) != 0);
    assert((caps[19 / 8] & (1u << (19 % 8))) != 0);
    assert(caps[11] == 0);
}

static void test_scan_multiple(void)
{
    uint8_t req[0x600];
    memset(req, 0, sizeof req);
    put_u32(req, SHENG_WIFI_SCAN_SSID_COUNT, 1);
    put_u32(req, SHENG_WIFI_SCAN_SSIDS + 4, 4);
    memcpy(req + SHENG_WIFI_SCAN_SSIDS + 8, "LEDE", 4);
    put_u32(req, SHENG_WIFI_SCAN_TYPE, SHENG_WIFI_SCAN_TYPE_CACHED);

    struct sheng_wifi_scan_multiple parsed;
    assert(sheng_wifi_scan_multiple_parse(req, sizeof req, &parsed) == 0);
    assert(parsed.named == 1 && parsed.wildcard == 0);
    assert(parsed.scan_type == SHENG_WIFI_SCAN_TYPE_CACHED);
    const uint8_t *ssid = NULL;
    uint32_t len = 0;
    sheng_wifi_scan_multiple_target(&parsed, &ssid, &len);
    assert(ssid != NULL && len == 4 && memcmp(ssid, "LEDE", 4) == 0);

    // Adding a wildcard entry turns target into wildcard scan
    put_u32(req, SHENG_WIFI_SCAN_SSID_COUNT, 2);
    put_u32(req, SHENG_WIFI_SCAN_SSIDS + SHENG_WIFI_SCAN_SSID_ENTRY + 4, 0);
    assert(sheng_wifi_scan_multiple_parse(req, sizeof req, &parsed) == 0);
    assert(parsed.named == 1 && parsed.wildcard == 1);
    sheng_wifi_scan_multiple_target(&parsed, &ssid, &len);
    assert(ssid == NULL && len == 0);

    // Reject oversized count / SSID length / truncated request
    assert(sheng_wifi_scan_multiple_parse(req, SHENG_WIFI_SCAN_TYPE, &parsed) == -1);
    put_u32(req, SHENG_WIFI_SCAN_SSID_COUNT, SHENG_WIFI_SCAN_SSID_MAX + 1);
    assert(sheng_wifi_scan_multiple_parse(req, sizeof req, &parsed) == -1);
    put_u32(req, SHENG_WIFI_SCAN_SSID_COUNT, 1);
    put_u32(req, SHENG_WIFI_SCAN_SSIDS + 4, 33);
    assert(sheng_wifi_scan_multiple_parse(req, sizeof req, &parsed) == -1);
}

static void test_frequencies(void)
{
    assert(sheng_wifi_channel_mhz(1, SHENG_WIFI_CHANNEL_2GHZ) == 2412);
    assert(sheng_wifi_channel_mhz(13, SHENG_WIFI_CHANNEL_2GHZ) == 2472);
    assert(sheng_wifi_channel_mhz(14, SHENG_WIFI_CHANNEL_2GHZ) == 2484);
    assert(sheng_wifi_channel_mhz(15, SHENG_WIFI_CHANNEL_2GHZ) == 0);
    assert(sheng_wifi_channel_mhz(44, SHENG_WIFI_CHANNEL_5GHZ) == 5220);
    assert(sheng_wifi_channel_mhz(149, SHENG_WIFI_CHANNEL_5GHZ) == 5745);
    assert(sheng_wifi_channel_mhz(1, 0) == 0);

    uint8_t req[0x600];
    memset(req, 0, sizeof req);
    put_u32(req, SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, 4);
    const uint32_t chs[4][2] = {
        {1, SHENG_WIFI_CHANNEL_2GHZ},
        {44, SHENG_WIFI_CHANNEL_5GHZ},
        {1, SHENG_WIFI_CHANNEL_2GHZ}, // duplicate
        {149, SHENG_WIFI_CHANNEL_5GHZ},
    };
    for (uint32_t i = 0; i < 4; ++i) {
        size_t off = SHENG_WIFI_SCAN_MULTIPLE_CHANNELS + i * SHENG_WIFI_SCAN_CHANNEL_ENTRY;
        put_u32(req, off, 1);
        put_u32(req, off + 4, chs[i][0]);
        put_u32(req, off + 8, chs[i][1]);
    }
    uint32_t mhz[SHENG_WIFI_SCAN_FREQUENCIES];
    uint32_t n = sheng_wifi_scan_frequencies(
        req, sizeof req, SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, SHENG_WIFI_SCAN_MULTIPLE_CHANNELS, mhz);
    assert(n == 3);
    assert(mhz[0] == 2412 && mhz[1] == 5220 && mhz[2] == 5745);

    // Truncated channel list falls back to 0 (full band)
    assert(sheng_wifi_scan_frequencies(
               req, SHENG_WIFI_SCAN_MULTIPLE_CHANNELS + 2 * SHENG_WIFI_SCAN_CHANNEL_ENTRY,
               SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, SHENG_WIFI_SCAN_MULTIPLE_CHANNELS, mhz) == 0);
}

static void test_policy(void)
{
    assert(!sheng_wifi_held_stale(0));
    assert(!sheng_wifi_held_stale(SHENG_WIFI_HELD_MS));
    assert(sheng_wifi_held_stale(SHENG_WIFI_HELD_MS + 1));

    struct sheng_wifi_air air;
    memset(&air, 0, sizeof air);
    const uint32_t freqs[2] = {2412, 5220};

    // Disconnected always scans on air
    assert(sheng_wifi_scan_on_air(&air, ShengWifiLinkNone, 0, true, freqs, 2, 1000));
    // Joining or unsettled link uses cache when networks are held
    assert(!sheng_wifi_scan_on_air(&air, ShengWifiLinkJoining, 0, true, freqs, 2, 1000));
    assert(!sheng_wifi_scan_on_air(&air, ShengWifiLinkUp, SHENG_WIFI_LINK_SETTLE_MS - 1, true, freqs, 2, 1000));
    // Settled link scans on air, then caches those channels for SHENG_WIFI_RESCAN_MS
    assert(sheng_wifi_scan_on_air(&air, ShengWifiLinkUp, SHENG_WIFI_LINK_SETTLE_MS, true, freqs, 2, 50000));
    sheng_wifi_air_mark(&air, freqs, 2, 50000);
    assert(!sheng_wifi_scan_on_air(&air, ShengWifiLinkUp, SHENG_WIFI_LINK_SETTLE_MS + 1000, true, freqs, 2, 55000));
    const uint32_t other[1] = {5745};
    assert(sheng_wifi_scan_on_air(&air, ShengWifiLinkUp, SHENG_WIFI_LINK_SETTLE_MS + 1000, true, other, 1, 55000));
    assert(sheng_wifi_scan_on_air(&air, ShengWifiLinkUp, SHENG_WIFI_LINK_SETTLE_MS + 25000, true, freqs, 2, 75000));
}

static void test_scan_result(void)
{
    struct sheng_wifi_scan_result r;
    memset(&r, 0, sizeof r);
    const uint8_t ies[16] = {0, 4, 'L', 'E', 'D', 'E', 1, 2, 0x82, 0x84, 3, 1, 1, 0, 0, 0};
    const uint64_t now_ns = 50000000000ULL;
    sheng_wifi_scan_result_stamp(&r, ies, sizeof ies, 1200, now_ns, SHENG_WIFI_SCAN_RESULT_BYTES);
    assert(sizeof(r) == SHENG_WIFI_SCAN_RESULT_BYTES);
    assert(r.age_ms == 1200);
    assert(r.timestamp == now_ns - 1200000000ULL);
    assert(r.elements_length == sizeof ies);
    assert(memcmp(r.elements, ies, sizeof ies) == 0);

    // Short request clamps elements_length safely
    memset(&r, 0, sizeof r);
    sheng_wifi_scan_result_stamp(&r, ies, sizeof ies, 100, now_ns, SHENG_WIFI_SCAN_ELEMENTS + 6);
    assert(r.elements_length == 6);
}

int main(void)
{
    test_caps();
    test_scan_multiple();
    test_frequencies();
    test_policy();
    test_scan_result();
    printf("J716fWifiScanTest: PASS\n");
    return 0;
}
