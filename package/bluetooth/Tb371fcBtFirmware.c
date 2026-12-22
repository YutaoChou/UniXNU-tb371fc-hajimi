/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Read-only QCA6390 Bluetooth firmware reader for TB371FC.
 * Reads /image/htbtfw20.tlv and /image/htnv20.bin directly from UFS LUN 4 partition
 * bluetooth_a (fallback bluetooth_b, bluetooth) via native_ufs_part_find/read and
 * FatVolume.c so zero proprietary OEM firmware ever enters boot_a or Git. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <IOKit/IOLib.h>
#include "FatVolume.h"
#include "Tb371fcBtBoard.h"
#include "Tb371fcBtFirmware.h"

extern int native_ufs_part_find(const char *name, uint32_t *lun, uint64_t *first, uint64_t *blocks) __attribute__((weak_import));
extern int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst) __attribute__((weak_import));

#define TB371_BT_FW_MAX_BYTES (1024u * 1024u)

struct bt_partition {
    uint32_t lun;
    uint64_t first;
    uint64_t blocks;
    uint64_t cached;
    uint8_t block[4096];
};

static struct bt_partition *gBtPart;
static FatVolume *gBtVolume;

static int btPartRead(void *context, uint64_t offset, void *to, size_t length)
{
    struct bt_partition *p = (struct bt_partition *)context;
    uint8_t *out = (uint8_t *)to;
    const uint64_t limit = p->blocks * 4096ULL;
    if (offset > limit || length > limit - offset) return EIO;
    while (length) {
        const uint64_t lba = offset / 4096ULL;
        const size_t within = (size_t)(offset % 4096ULL);
        if (!within && length >= 4096u) {
            const uint32_t n = (length / 4096u > 64u) ? 64u : (uint32_t)(length / 4096u);
            if (!native_ufs_part_read(p->lun, p->first + lba, n, out)) return EIO;
            out += (size_t)n * 4096u;
            offset += (uint64_t)n * 4096ULL;
            length -= (size_t)n * 4096u;
            continue;
        }
        if (p->cached != lba) {
            p->cached = UINT64_MAX;
            if (!native_ufs_part_read(p->lun, p->first + lba, 1u, p->block)) return EIO;
            p->cached = lba;
        }
        const size_t take = (4096u - within < length) ? (4096u - within) : length;
        memcpy(out, p->block + within, take);
        out += take;
        offset += take;
        length -= take;
    }
    return 0;
}

static uint64_t le16(const uint8_t *p) { return (uint64_t)p[0] | ((uint64_t)p[1] << 8); }
static uint64_t le32(const uint8_t *p)
{
    return (uint64_t)p[0] | ((uint64_t)p[1] << 8) | ((uint64_t)p[2] << 16) | ((uint64_t)p[3] << 24);
}

/* Qualcomm's BTFM.bin declares a 64 MiB FAT16 volume (total32=16384 * 4096 B) inside the
 * 1 MiB bluetooth_a slice; FatVolume checks total*bps <= size, so pass the declared size
 * while btPartRead still enforces the physical partition bounds on every actual read. */
static uint64_t btVolumeBytes(struct bt_partition *p, uint64_t slice)
{
    uint8_t b[512];
    if (btPartRead(p, 0, b, sizeof b)) return slice;
    const uint64_t bps = le16(b + 11);
    const uint64_t total = le16(b + 19) ? le16(b + 19) : le32(b + 32);
    if (bps < 512u || bps > 4096u || (bps & (bps - 1u)) || !total) return slice;
    const uint64_t declared = total * bps;
    return declared > slice ? declared : slice;
}

static int mountBtPartition(void)
{
    static const char *const names[] = {"bluetooth_a", "bluetooth_b", "bluetooth"};
    if (gBtVolume) return 0;
    if (!native_ufs_part_find || !native_ufs_part_read) return ENXIO;

    struct bt_partition *p = (struct bt_partition *)IOMallocZero(sizeof(*p));
    FatVolume *v = (FatVolume *)IOMallocZero(sizeof(*v));
    if (!p || !v) {
        if (p) IOFree(p, sizeof(*p));
        if (v) IOFree(v, sizeof(*v));
        return ENOMEM;
    }

    int rc = ENOENT;
    for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]) && rc; ++i) {
        uint64_t blocks = 0;
        if (!native_ufs_part_find(names[i], &p->lun, &p->first, &blocks) || !blocks) {
            rc = ENXIO;
            continue;
        }
        p->blocks = blocks;
        p->cached = UINT64_MAX;
        const int frc = fat_mount(v, btVolumeBytes(p, blocks * 4096ULL), btPartRead, p);
        rc = (frc == FatOk) ? 0 : EFTYPE;
        if (!rc) {
            printf("[bluetooth fw] mounted %s lun=%u lba=%llu blocks=%llu\n",
                   names[i], p->lun, (unsigned long long)p->first, (unsigned long long)blocks);
        }
    }
    if (rc) {
        IOFree(p, sizeof(*p));
        IOFree(v, sizeof(*v));
        return rc;
    }
    gBtPart = p;
    gBtVolume = v;
    return 0;
}

int tb371fc_bt_fw_read(const char *qca_name, uint8_t **data, size_t *size)
{
    if (!qca_name || !data || !size) return EINVAL;
    *data = NULL;
    *size = 0;

    char fatPath[64];
    if (tb371_bt_fw_map_path(qca_name, fatPath, sizeof(fatPath)) != 0) return EINVAL;

    int rc = mountBtPartition();
    if (rc) return rc;

    FatFile file;
    const int orc = fat_open(gBtVolume, fatPath, &file);
    if (orc == FatNotFound) return ENOENT;
    if (orc != FatOk || file.directory || !file.size || file.size > TB371_BT_FW_MAX_BYTES) return EFTYPE;

    uint8_t *buf = (uint8_t *)IOMallocData(file.size);
    if (!buf) return ENOMEM;
    if (fat_read(gBtVolume, &file, 0, buf, file.size) != FatOk) {
        IOFreeData(buf, file.size);
        return EIO;
    }
    *data = buf;
    *size = file.size;
    printf("[bluetooth fw] loaded %s -> %s (%u bytes)\n", qca_name, fatPath, file.size);
    return 0;
}

void tb371fc_bt_fw_release(uint8_t *data, size_t size)
{
    if (data && size) IOFreeData(data, size);
}
