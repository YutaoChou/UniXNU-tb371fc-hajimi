/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Firmware reader for TB371FC SM8250 ADSP (modem_a FAT /image/adsp.b00..b18 or VFS path).
 * Reads directly from UFS LUN 4 modem_a via read-only native_ufs_part_find/read so the 15+ MiB
 * ADSP firmware never needs to be packed into the 96 MiB boot_a partition. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/vnode.h>
#include <sys/uio.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <IOKit/IOLib.h>
#include "FatVolume.h"
#include "QcomMdt.h"

int tb371fc_adsp_fw_open(const char *path, void **handle, uint64_t *size);
int tb371fc_adsp_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void tb371fc_adsp_fw_close(void *handle);

extern int native_ufs_part_find(const char *name, uint32_t *lun, uint64_t *first, uint64_t *blocks) __attribute__((weak_import));
extern int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst) __attribute__((weak_import));

struct partition {
    uint32_t lun;
    uint64_t first;
    uint64_t cached;  /* block in block (UINT64_MAX: none) */
    uint8_t block[4096];
};
static struct partition *gPart;
static FatVolume *gVolume;

static int partitionRead(void *context, uint64_t offset, void *to, size_t length)
{
    struct partition *p = (struct partition *)context;
    uint8_t *out = (uint8_t *)to;
    while (length) {
        const uint64_t lba = offset / 4096;
        const size_t within = (size_t)(offset % 4096);
        if (!within && length >= 4096) {
            const uint32_t n = length / 4096 > 256 ? 256 : (uint32_t)(length / 4096);
            if (!native_ufs_part_read(p->lun, p->first + lba, n, out)) return EIO;
            out += (size_t)n * 4096;
            offset += (uint64_t)n * 4096;
            length -= (size_t)n * 4096;
            continue;
        }
        if (p->cached != lba) {
            p->cached = UINT64_MAX;
            if (!native_ufs_part_read(p->lun, p->first + lba, 1, p->block)) return EIO;
            p->cached = lba;
        }
        const size_t take = 4096 - within < length ? 4096 - within : length;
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

static uint64_t volumeBytes(struct partition *p, uint64_t slice)
{
    uint8_t b[512];
    if (partitionRead(p, 0, b, sizeof b)) return slice;
    const uint64_t bps = le16(b + 11);
    const uint64_t total = le16(b + 19) ? le16(b + 19) : le32(b + 32);
    if (bps < 512 || bps > 4096 || (bps & (bps - 1)) || !total) return slice;
    const uint64_t declared = total * bps;
    return declared > slice ? declared : slice;
}

static int mountPartition(void)
{
    static const char *const names[] = {"modem_a", "modem_b", "modem"};
    if (gVolume) return 0;
    if (!native_ufs_part_find || !native_ufs_part_read) return ENXIO;
    struct partition *p = (struct partition *)IOMallocZero(sizeof(*p));
    FatVolume *v = (FatVolume *)IOMallocZero(sizeof(*v));
    if (!p || !v) {
        if (p) IOFree(p, sizeof(*p));
        if (v) IOFree(v, sizeof(*v));
        return ENOMEM;
    }
    int rc = ENOENT;
    for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]) && rc; ++i) {
        uint64_t blocks = 0;
        if (!native_ufs_part_find(names[i], &p->lun, &p->first, &blocks)) {
            rc = ENXIO;
            continue;
        }
        p->cached = UINT64_MAX;
        rc = fat_mount(v, volumeBytes(p, blocks * 4096), partitionRead, p) ? EFTYPE : 0;
    }
    if (rc) {
        IOFree(p, sizeof(*p));
        IOFree(v, sizeof(*v));
        return rc;
    }
    gPart = p;
    gVolume = v;
    return 0;
}

struct modem_image {
    QcomMdtSplit split;
    FatFile piece[QCOM_MDT_MAX_SEGMENTS];
};

static int pieceRead(void *context, unsigned piece, uint64_t offset, void *to, size_t length)
{
    struct modem_image *m = (struct modem_image *)context;
    return fat_read(gVolume, &m->piece[piece], offset, to, length);
}

static int openModem(const char *name, struct modem_image **image, uint64_t *size)
{
    char path[48];
    int rc = mountPartition();
    if (rc) return rc;
    struct modem_image *m = (struct modem_image *)IOMallocZero(sizeof(*m));
    if (!m) return ENOMEM;
    snprintf(path, sizeof path, "image/%s.b00", name);
    FatFile headers;
    rc = fat_open(gVolume, path, &headers);
    if (rc == FatNotFound) rc = ENOENT;
    else if (rc) rc = EIO;
    else if (headers.size < 52 || headers.size > 64 * 1024) rc = EFTYPE;
    uint8_t *bytes = rc ? NULL : (uint8_t *)IOMallocData(headers.size);
    if (!rc && !bytes) rc = ENOMEM;
    if (!rc && fat_read(gVolume, &headers, 0, bytes, headers.size)) rc = EIO;
    if (!rc && qcom_mdt_split(&m->split, bytes, headers.size)) rc = EFTYPE;
    if (bytes) IOFreeData(bytes, headers.size);
    for (unsigned i = 0; !rc && i < m->split.count; ++i) {
        if (!m->split.piece[i].size) continue;
        snprintf(path, sizeof path, "image/%s.b%02u", name, i);
        if (fat_open(gVolume, path, &m->piece[i])) rc = ENOENT;
        else if (m->piece[i].size < m->split.piece[i].size) rc = EFTYPE;
    }
    if (rc) {
        IOFree(m, sizeof(*m));
        return rc;
    }
    *image = m;
    *size = m->split.size;
    return 0;
}

struct sheng_fw {
    vnode_t vnode;
    struct modem_image *modem;
};

int tb371fc_adsp_fw_open(const char *path, void **handle, uint64_t *size)
{
    struct sheng_fw *fw = (struct sheng_fw *)IOMallocZero(sizeof(*fw));
    if (!fw) return ENOMEM;
    int error;
    if (!strncmp(path, "modem:", 6)) {
        error = openModem(path + 6, &fw->modem, size);
    } else {
        vfs_context_t ctx = vfs_context_kernel();
        struct vnode_attr va;
        error = vnode_open(path, FREAD, 0, 0, &fw->vnode, ctx);
        if (!error) {
            VATTR_INIT(&va);
            VATTR_WANTED(&va, va_data_size);
            if ((error = vnode_getattr(fw->vnode, &va, ctx)) || !VATTR_IS_SUPPORTED(&va, va_data_size) || !va.va_data_size) {
                vnode_close(fw->vnode, FREAD, ctx);
                fw->vnode = NULLVP;
                if (!error) error = EFTYPE;
            } else {
                *size = va.va_data_size;
            }
        }
    }
    if (error) {
        IOFree(fw, sizeof(*fw));
        return error;
    }
    *handle = fw;
    return 0;
}

int tb371fc_adsp_fw_read(void *handle, uint64_t offset, void *to, size_t length)
{
    struct sheng_fw *fw = (struct sheng_fw *)handle;
    if (fw->modem) return qcom_mdt_split_read(&fw->modem->split, pieceRead, fw->modem, offset, to, length) ? EIO : 0;
    vfs_context_t ctx = vfs_context_kernel();
    uint8_t *out = (uint8_t *)to;
    while (length) {
        const int want = length > (1u << 30) ? (1 << 30) : (int)length;
        int resid = want;
        const int error = vn_rdwr(UIO_READ, fw->vnode, (caddr_t)out, want, (off_t)offset, UIO_SYSSPACE, IO_NOAUTH,
                                  vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
        if (error) return error;
        if (resid == want) return EIO;
        out += want - resid;
        offset += (uint64_t)(want - resid);
        length -= (size_t)(want - resid);
    }
    return 0;
}

void tb371fc_adsp_fw_close(void *handle)
{
    struct sheng_fw *fw = (struct sheng_fw *)handle;
    if (!fw) return;
    if (fw->modem) IOFree(fw->modem, sizeof(*fw->modem));
    if (fw->vnode) vnode_close(fw->vnode, FREAD, vfs_context_kernel());
    IOFree(fw, sizeof(*fw));
}
