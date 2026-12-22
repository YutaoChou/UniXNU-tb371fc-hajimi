// SPDX-License-Identifier: BSD-2-Clause-Patent
// Firmware reader for the TB371FC Wi-Fi stack: plain VFS reads from the mounted Data volume, the same
// interface (sheng_fw_open/read/close) the T970 stack used. The GPU addon installs the QCA6390 files
// under /private/var/ngpu/firmware/qca6390 before its mount, so the probe waits for them.
// The reads run on the bring-up thread and do no interrupt work, so a slow read only delays that thread.
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/vnode.h>
#include <sys/uio.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <IOKit/IOLib.h>
#include <stdint.h>

extern "C" int sheng_fw_open(const char *path, void **handle, uint64_t *size);
extern "C" int sheng_fw_read(void *handle, uint64_t offset, void *to, size_t length);
extern "C" void sheng_fw_close(void *handle);

extern "C" int sheng_fw_open(const char *path, void **handle, uint64_t *size) {
    vfs_context_t ctx = vfs_context_kernel();
    vnode_t vp = NULLVP;
    struct vnode_attr va;
    int error = vnode_open(path, FREAD, 0, 0, &vp, ctx);
    if (error) return error;
    VATTR_INIT(&va);
    VATTR_WANTED(&va, va_data_size);
    if ((error = vnode_getattr(vp, &va, ctx)) || !VATTR_IS_SUPPORTED(&va, va_data_size) || !va.va_data_size) {
        vnode_close(vp, FREAD, ctx);
        return error ? error : EFTYPE;
    }
    *handle = vp;
    *size = va.va_data_size;
    return 0;
}

extern "C" int sheng_fw_read(void *handle, uint64_t offset, void *to, size_t length) {
    vfs_context_t ctx = vfs_context_kernel();
    uint8_t *out = static_cast<uint8_t *>(to);
    while (length) {
        const int want = length > (1u << 30) ? (1 << 30) : static_cast<int>(length);
        int resid = want;
        const int error = vn_rdwr(UIO_READ, static_cast<vnode_t>(handle), reinterpret_cast<caddr_t>(out), want,
                                  static_cast<off_t>(offset), UIO_SYSSPACE, IO_NOAUTH, vfs_context_ucred(ctx),
                                  &resid, vfs_context_proc(ctx));
        if (error) return error;
        if (resid == want) return EIO;  // end of file before the bytes asked for
        out += want - resid;
        offset += static_cast<uint64_t>(want - resid);
        length -= static_cast<size_t>(want - resid);
    }
    return 0;
}

extern "C" void sheng_fw_close(void *handle) {
    if (handle) vnode_close(static_cast<vnode_t>(handle), FREAD, vfs_context_kernel());
}
