/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host ASan/UBSan test for userland/appsync/IpaZipInfo.h. */
#include <assert.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <zlib.h>
#include "IpaZipInfo.h"

static void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; }
static void put32(uint8_t *p, uint32_t v) {
    p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; p[2] = (v >> 16) & 0xff; p[3] = (v >> 24) & 0xff;
}

typedef struct {
    const char *name;
    const uint8_t *data;
    size_t len;
    uint16_t method; /* 0 = stored, 8 = deflate */
} ZipItem;

static int make_temp_zip(const ZipItem *items, size_t n) {
    char tmpl[] = "/tmp/tb371-ipazip-XXXXXX";
    int fd = mkstemp(tmpl);
    assert(fd >= 0);
    unlink(tmpl);

    uint8_t cd[4096];
    size_t cd_len = 0;
    uint32_t off = 0;

    for (size_t i = 0; i < n; ++i) {
        const uint8_t *payload = items[i].data;
        size_t payload_len = items[i].len;
        uint8_t comp_buf[1024];
        if (items[i].method == 8) {
            z_stream zs;
            memset(&zs, 0, sizeof(zs));
            assert(deflateInit2(&zs, Z_DEFAULT_COMPRESSION, Z_DEFLATED, -MAX_WBITS, 8, Z_DEFAULT_STRATEGY) == Z_OK);
            zs.next_in = (Bytef *)items[i].data;
            zs.avail_in = (uInt)items[i].len;
            zs.next_out = comp_buf;
            zs.avail_out = sizeof(comp_buf);
            assert(deflate(&zs, Z_FINISH) == Z_STREAM_END);
            payload = comp_buf;
            payload_len = (size_t)zs.total_out;
            deflateEnd(&zs);
        }
        uint16_t nlen = (uint16_t)strlen(items[i].name);
        uint8_t lhdr[30];
        memset(lhdr, 0, sizeof(lhdr));
        put32(lhdr, 0x04034b50u);
        put16(lhdr + 4, 20);
        put16(lhdr + 8, items[i].method);
        put32(lhdr + 18, (uint32_t)payload_len);
        put32(lhdr + 22, (uint32_t)items[i].len);
        put16(lhdr + 26, nlen);
        assert(write(fd, lhdr, sizeof(lhdr)) == (ssize_t)sizeof(lhdr));
        assert(write(fd, items[i].name, nlen) == (ssize_t)nlen);
        assert(write(fd, payload, payload_len) == (ssize_t)payload_len);

        uint8_t *ce = cd + cd_len;
        memset(ce, 0, 46);
        put32(ce, 0x02014b50u);
        put16(ce + 4, 20);
        put16(ce + 6, 20);
        put16(ce + 10, items[i].method);
        put32(ce + 20, (uint32_t)payload_len);
        put32(ce + 24, (uint32_t)items[i].len);
        put16(ce + 28, nlen);
        put32(ce + 42, off);
        memcpy(ce + 46, items[i].name, nlen);
        cd_len += 46 + nlen;
        off += (uint32_t)(30 + nlen + payload_len);
    }

    assert(write(fd, cd, cd_len) == (ssize_t)cd_len);
    uint8_t eocd[22];
    memset(eocd, 0, sizeof(eocd));
    put32(eocd, 0x06054b50u);
    put16(eocd + 8, (uint16_t)n);
    put16(eocd + 10, (uint16_t)n);
    put32(eocd + 12, (uint32_t)cd_len);
    put32(eocd + 16, off);
    assert(write(fd, eocd, sizeof(eocd)) == (ssize_t)sizeof(eocd));
    return fd;
}

int main(void) {
    assert(ipa_is_main_info_plist("Payload/Bilibili.app/Info.plist", strlen("Payload/Bilibili.app/Info.plist")));
    assert(!ipa_is_main_info_plist("Payload/Bilibili.app/PlugIns/Widget.appex/Info.plist", strlen("Payload/Bilibili.app/PlugIns/Widget.appex/Info.plist")));
    assert(!ipa_is_main_info_plist("Payload/Bilibili.app/Frameworks/Foo.framework/Info.plist", strlen("Payload/Bilibili.app/Frameworks/Foo.framework/Info.plist")));
    assert(!ipa_is_main_info_plist("Payload/.app/Info.plist", strlen("Payload/.app/Info.plist")));
    assert(!ipa_is_main_info_plist("Other/Bilibili.app/Info.plist", strlen("Other/Bilibili.app/Info.plist")));

    const char *decoy = "<plist><dict><key>CFBundleIdentifier</key><string>tv.danmaku.bili.widget</string></dict></plist>";
    const char *real_plist = "<plist><dict><key>CFBundleIdentifier</key><string>tv.danmaku.bilianime</string></dict></plist>";

    /* 1. Deflated main Info.plist after decoy PlugIn Info.plist */
    ZipItem items1[] = {
        {"Payload/Bilibili.app/PlugIns/Widget.appex/Info.plist", (const uint8_t *)decoy, strlen(decoy), 8},
        {"Payload/Bilibili.app/Info.plist", (const uint8_t *)real_plist, strlen(real_plist), 8},
    };
    int fd1 = make_temp_zip(items1, 2);
    uint8_t *out = NULL;
    size_t out_len = 0;
    assert(ipa_extract_info_plist(fd1, &out, &out_len) == 0);
    assert(out_len == strlen(real_plist));
    assert(memcmp(out, real_plist, out_len) == 0);
    free(out);
    close(fd1);

    /* 2. Stored (uncompressed) main Info.plist */
    ZipItem items2[] = {
        {"Payload/Demo.app/Info.plist", (const uint8_t *)real_plist, strlen(real_plist), 0},
    };
    int fd2 = make_temp_zip(items2, 1);
    assert(ipa_extract_info_plist(fd2, &out, &out_len) == 0);
    assert(out_len == strlen(real_plist));
    assert(memcmp(out, real_plist, out_len) == 0);
    free(out);
    close(fd2);

    /* 3. Missing main Info.plist -> error */
    ZipItem items3[] = {
        {"Payload/Bilibili.app/PlugIns/Widget.appex/Info.plist", (const uint8_t *)decoy, strlen(decoy), 8},
    };
    int fd3 = make_temp_zip(items3, 1);
    assert(ipa_extract_info_plist(fd3, &out, &out_len) < 0);
    assert(out == NULL && out_len == 0);
    close(fd3);

    puts("J716fIpaZipInfoTest: PASS");
    return 0;
}
