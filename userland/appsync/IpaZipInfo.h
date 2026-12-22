/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Minimal, bounds-checked ZIP/ZIP64 reader to extract Payload/<App>.app/Info.plist
 * from an uploaded .ipa without external dependencies beyond system libz. */
#ifndef TB371_IPA_ZIP_INFO_H
#define TB371_IPA_ZIP_INFO_H

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include <zlib.h>

static inline uint16_t ipa_rd16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t ipa_rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint64_t ipa_rd64(const uint8_t *p) {
    return (uint64_t)ipa_rd32(p) | ((uint64_t)ipa_rd32(p + 4) << 32);
}

static inline bool ipa_pread_all(int fd, void *buf, size_t len, uint64_t off) {
    uint8_t *p = (uint8_t *)buf;
    while (len > 0) {
        ssize_t n = pread(fd, p, len, (off_t)off);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        p += (size_t)n;
        off += (uint64_t)n;
        len -= (size_t)n;
    }
    return true;
}

/* Match exact top-level "Payload/<name>.app/Info.plist" (rejecting nested PlugIns/Frameworks). */
static inline bool ipa_is_main_info_plist(const char *name, size_t len) {
    static const char prefix[] = "Payload/";
    static const char suffix[] = ".app/Info.plist";
    const size_t pre_len = sizeof(prefix) - 1;
    const size_t suf_len = sizeof(suffix) - 1;
    if (len <= pre_len + suf_len) return false;
    if (memcmp(name, prefix, pre_len) != 0) return false;
    if (memcmp(name + len - suf_len, suffix, suf_len) != 0) return false;
    /* Ensure <name> between "Payload/" and ".app/Info.plist" contains no '/'. */
    const size_t app_name_len = len - pre_len - suf_len;
    if (app_name_len == 0) return false;
    for (size_t i = 0; i < app_name_len; ++i) {
        if (name[pre_len + i] == '/') return false;
    }
    return true;
}

/* Returns 0 on success (setting *out_buf / *out_len; caller frees *out_buf), or negative error code. */
static inline int ipa_extract_info_plist(int fd, uint8_t **out_buf, size_t *out_len) {
    if (!out_buf || !out_len) return -1;
    *out_buf = NULL;
    *out_len = 0;

    struct stat st;
    if (fstat(fd, &st) != 0 || st.st_size < 22) return -2;
    const uint64_t fsize = (uint64_t)st.st_size;

    /* 1. Locate End-of-Central-Directory (EOCD) in tail <= 65557 bytes. */
    const size_t tail_len = fsize < 65557ULL ? (size_t)fsize : 65557U;
    const uint64_t tail_off = fsize - tail_len;
    uint8_t *tail = (uint8_t *)malloc(tail_len);
    if (!tail) return -3;
    if (!ipa_pread_all(fd, tail, tail_len, tail_off)) {
        free(tail);
        return -4;
    }

    int64_t eocd_pos = -1;
    for (size_t i = tail_len - 22 + 1; i > 0; --i) {
        size_t pos = i - 1;
        if (ipa_rd32(tail + pos) == 0x06054b50u) {
            uint16_t cmt_len = ipa_rd16(tail + pos + 20);
            if (pos + 22 + cmt_len == tail_len) {
                eocd_pos = (int64_t)pos;
                break;
            }
        }
    }
    if (eocd_pos < 0) {
        free(tail);
        return -5;
    }

    const uint8_t *eocd = tail + eocd_pos;
    uint64_t total_entries = ipa_rd16(eocd + 10);
    uint64_t cd_size = ipa_rd32(eocd + 12);
    uint64_t cd_off = ipa_rd32(eocd + 16);
    const uint64_t eocd_file_off = tail_off + (uint64_t)eocd_pos;
    free(tail);

    /* Optional ZIP64 EOCD support for large archives. */
    if ((total_entries == 0xFFFFu || cd_size == 0xFFFFFFFFu || cd_off == 0xFFFFFFFFu) &&
        eocd_file_off >= 20) {
        uint8_t loc[20];
        if (ipa_pread_all(fd, loc, sizeof(loc), eocd_file_off - 20) &&
            ipa_rd32(loc) == 0x07064b50u) {
            uint64_t z64_off = ipa_rd64(loc + 8);
            uint8_t z64[56];
            if (z64_off + sizeof(z64) <= fsize &&
                ipa_pread_all(fd, z64, sizeof(z64), z64_off) &&
                ipa_rd32(z64) == 0x06064b50u) {
                total_entries = ipa_rd64(z64 + 32);
                cd_size = ipa_rd64(z64 + 40);
                cd_off = ipa_rd64(z64 + 48);
            }
        }
    }

    if (cd_size == 0 || cd_size > 64ULL * 1024ULL * 1024ULL ||
        cd_off > fsize || cd_size > fsize - cd_off) {
        return -6;
    }

    uint8_t *cd = (uint8_t *)malloc((size_t)cd_size);
    if (!cd) return -7;
    if (!ipa_pread_all(fd, cd, (size_t)cd_size, cd_off)) {
        free(cd);
        return -8;
    }

    bool found = false;
    uint16_t method = 0;
    uint64_t comp_size = 0, uncomp_size = 0, lhdr_off = 0;

    size_t p = 0;
    for (uint64_t idx = 0; idx < total_entries && p + 46 <= (size_t)cd_size; ++idx) {
        if (ipa_rd32(cd + p) != 0x02014b50u) break;
        uint16_t ent_method = ipa_rd16(cd + p + 10);
        uint64_t ent_comp = ipa_rd32(cd + p + 20);
        uint64_t ent_uncomp = ipa_rd32(cd + p + 24);
        uint16_t name_len = ipa_rd16(cd + p + 28);
        uint16_t extra_len = ipa_rd16(cd + p + 30);
        uint16_t cmt_len = ipa_rd16(cd + p + 32);
        uint64_t ent_lhdr = ipa_rd32(cd + p + 42);
        size_t next = p + 46 + (size_t)name_len + (size_t)extra_len + (size_t)cmt_len;
        if (next > (size_t)cd_size) break;

        if (ipa_is_main_info_plist((const char *)(cd + p + 46), name_len)) {
            /* Parse ZIP64 extra field (0x0001) if any 32-bit field saturated. */
            if (ent_uncomp == 0xFFFFFFFFu || ent_comp == 0xFFFFFFFFu || ent_lhdr == 0xFFFFFFFFu) {
                const uint8_t *ex = cd + p + 46 + name_len;
                size_t ep = 0;
                while (ep + 4 <= extra_len) {
                    uint16_t eid = ipa_rd16(ex + ep);
                    uint16_t esz = ipa_rd16(ex + ep + 2);
                    ep += 4;
                    if (ep + esz > extra_len) break;
                    if (eid == 0x0001u) {
                        size_t zp = ep;
                        if (ent_uncomp == 0xFFFFFFFFu && zp + 8 <= ep + esz) {
                            ent_uncomp = ipa_rd64(ex + zp); zp += 8;
                        }
                        if (ent_comp == 0xFFFFFFFFu && zp + 8 <= ep + esz) {
                            ent_comp = ipa_rd64(ex + zp); zp += 8;
                        }
                        if (ent_lhdr == 0xFFFFFFFFu && zp + 8 <= ep + esz) {
                            ent_lhdr = ipa_rd64(ex + zp); zp += 8;
                        }
                        break;
                    }
                    ep += esz;
                }
            }
            found = true;
            method = ent_method;
            comp_size = ent_comp;
            uncomp_size = ent_uncomp;
            lhdr_off = ent_lhdr;
            break;
        }
        p = next;
    }
    free(cd);

    if (!found) return -9;
    if (uncomp_size == 0 || uncomp_size > 16ULL * 1024ULL * 1024ULL ||
        comp_size > 16ULL * 1024ULL * 1024ULL) {
        return -10;
    }
    if (lhdr_off > fsize || fsize - lhdr_off < 30) return -11;

    uint8_t lhdr[30];
    if (!ipa_pread_all(fd, lhdr, sizeof(lhdr), lhdr_off) ||
        ipa_rd32(lhdr) != 0x04034b50u) {
        return -12;
    }
    uint16_t l_name = ipa_rd16(lhdr + 26);
    uint16_t l_extra = ipa_rd16(lhdr + 28);
    uint64_t data_off = lhdr_off + 30ULL + (uint64_t)l_name + (uint64_t)l_extra;
    if (data_off > fsize || comp_size > fsize - data_off) return -13;

    if (method == 0) {
        if (comp_size != uncomp_size) return -14;
        uint8_t *raw = (uint8_t *)malloc((size_t)uncomp_size);
        if (!raw) return -15;
        if (!ipa_pread_all(fd, raw, (size_t)uncomp_size, data_off)) {
            free(raw);
            return -16;
        }
        *out_buf = raw;
        *out_len = (size_t)uncomp_size;
        return 0;
    }

    if (method == 8) {
        uint8_t *comp = (uint8_t *)malloc((size_t)comp_size);
        uint8_t *raw = (uint8_t *)malloc((size_t)uncomp_size);
        if (!comp || !raw) {
            free(comp);
            free(raw);
            return -17;
        }
        if (!ipa_pread_all(fd, comp, (size_t)comp_size, data_off)) {
            free(comp);
            free(raw);
            return -18;
        }
        z_stream zs;
        memset(&zs, 0, sizeof(zs));
        zs.next_in = comp;
        zs.avail_in = (uInt)comp_size;
        zs.next_out = raw;
        zs.avail_out = (uInt)uncomp_size;
        int zret = inflateInit2(&zs, -MAX_WBITS);
        if (zret != Z_OK) {
            free(comp);
            free(raw);
            return -19;
        }
        zret = inflate(&zs, Z_FINISH);
        size_t got = (size_t)zs.total_out;
        inflateEnd(&zs);
        free(comp);
        if (zret != Z_STREAM_END || got != (size_t)uncomp_size) {
            free(raw);
            return -20;
        }
        *out_buf = raw;
        *out_len = got;
        return 0;
    }

    return -21; /* unsupported compression method */
}

#endif /* TB371_IPA_ZIP_INFO_H */
