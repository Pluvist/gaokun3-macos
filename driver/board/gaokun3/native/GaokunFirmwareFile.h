// SPDX-License-Identifier: BSD-2-Clause-Patent
// File-backed branch of UniXNU-sheng/package/AdspFirmware.c and the
// board's tryLoadFwVfs. Only consume the same bytes that we verified.
#pragma once
#include <IOKit/IOLib.h>
#include <libkern/crypto/sha2.h>
#include <sys/fcntl.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/vnode.h>

namespace gaokun {
struct FirmwareFile {
    uint8_t *data = nullptr;
    unsigned size = 0;
    FirmwareFile() = default;
    FirmwareFile(const FirmwareFile &) = delete;
    FirmwareFile &operator=(const FirmwareFile &) = delete;
    ~FirmwareFile() {
        if (data) IOFreeData(data,size);
    }
    bool load(const char *path, unsigned bytes, const uint8_t (&expected)[32]) {
        if (data || !bytes || bytes>INT32_MAX) return false;
        auto ctx = vfs_context_kernel();
        vnode_t vp = nullptr;
        if (vnode_open(path,FREAD,0,0,&vp,ctx) || !vp) return false;
        struct vnode_attr va;
        VATTR_INIT(&va);
        VATTR_WANTED(&va,va_data_size);
        const bool ok = vnode_vtype(vp)==VREG && !vnode_getattr(vp,&va,ctx) &&
            VATTR_IS_SUPPORTED(&va,va_data_size) && va.va_data_size==bytes;
        size = bytes;
        if (ok) data = static_cast<uint8_t *>(IOMallocData(size));
        int resid = 0;
        const bool got = data && !vn_rdwr(UIO_READ,vp,reinterpret_cast<caddr_t>(data),
            int(size),0,UIO_SYSSPACE,IO_NOAUTH,vfs_context_ucred(ctx),&resid,vfs_context_proc(ctx));
        vnode_close(vp,FREAD,ctx);
        if (!got || resid) return false;
        uint8_t digest[32];
        SHA256_CTX hash;
        SHA256_Init(&hash);
        SHA256_Update(&hash,data,size);
        SHA256_Final(digest,&hash);
        return !memcmp(digest,expected,sizeof(digest));
    }
};
} // namespace gaokun
