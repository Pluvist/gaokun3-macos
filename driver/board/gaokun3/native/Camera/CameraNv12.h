// SPDX-License-Identifier: BSD-2-Clause-Patent
// Layout references: refs/gaokun-android/docs/dev/camera.md (qcom-ife),
// refs/linux-patches/patches/camera/0015 (VFE Y/C offsets), 0018 (tall frames).
#ifndef GKCAM_CAMERA_NV12_H
#define GKCAM_CAMERA_NV12_H

#include <stddef.h>
#include <stdint.h>

namespace gkcam {

// Linear full-range BT.601 NV12 only. Each chroma sample is U,V for a 2x2
// luma block. All strides and capacities are bytes, including for UV.
template <class T> struct Nv12Plane {
    T *data;
    size_t stride, bytes;
};

template <class T> struct Nv12Frame {
    size_t width, height;
    Nv12Plane<T> y, uv;
};

using Nv12View = Nv12Frame<const uint8_t>;
using Nv12Buffer = Nv12Frame<uint8_t>;

namespace nv12_detail {

struct Span {
    uintptr_t begin, end;
};

inline bool overlaps(Span a, Span b) {
    return a.begin < b.end && b.begin < a.end;
}

template <class T>
inline bool span(Nv12Plane<T> p, size_t width, size_t rows, Span &s) {
    // Width and rows are positive. The last row needs no trailing padding.
    if (!p.data || p.stride < width || p.bytes < width ||
        rows - 1 > (p.bytes - width) / p.stride)
        return false;
    const uintptr_t base = reinterpret_cast<uintptr_t>(p.data);
    if (p.bytes > UINTPTR_MAX - base)
        return false;
    s = {base, base + (rows - 1) * p.stride + width};
    return true;
}

template <class T>
inline bool valid(const Nv12Frame<T> &f, Span &y, Span &uv) {
    return f.width && f.height && !((f.width | f.height) & 1) &&
           span(f.y, f.width, f.height, y) &&
           span(f.uv, f.width, f.height / 2, uv) && !overlaps(y, uv);
}

template <size_t Unit>
inline void rows(Nv12Plane<const uint8_t> src, Nv12Plane<uint8_t> dst,
                 size_t width, size_t count, bool flipX, bool flipY) {
    for (size_t r = 0; r < count; ++r) {
        const size_t sy = flipY ? count - 1 - r : r;
        const uint8_t *__restrict s = src.data + sy * src.stride;
        uint8_t *__restrict d = dst.data + r * dst.stride;
        if (!flipX) {
            __builtin_memcpy(d, s, width);
            continue;
        }
        for (size_t x = 0; x < width; x += Unit) {
            const size_t sx = width - Unit - x;
            // Reverse samples, keeping each U,V pair intact even on odd strides.
            __builtin_memcpy(d + x, s + sx, Unit);
        }
    }
}

} // namespace nv12_detail

// Borrow one contiguous IFE mapping. The caller verifies the format, keeps
// mappings alive and coherent, and stores descriptors outside pixel memory.
// A successful view is ready for direct delivery if no transform is needed.
inline bool nv12FromIfe(const uint8_t *data, size_t bytes, size_t width,
                        size_t height, size_t stride, Nv12View &out) {
    if (!data || !width || !height || ((width | height) & 1) ||
        stride < width || height > bytes / stride ||
        bytes > UINTPTR_MAX - reinterpret_cast<uintptr_t>(data))
        return false;
    const size_t offset = height * stride;
    const size_t rest = bytes - offset;
    if (rest < width || height / 2 - 1 > (rest - width) / stride)
        return false;
    out = {width, height, {data, stride, offset}, {data + offset, stride, rest}};
    return true;
}

// Apply only the remaining rotation after hardware flips, then optionally
// mirror the front preview horizontally. Null dst borrows an unchanged frame.
// Supply dst to request materialization, e.g. into a consumer-owned buffer.
// Exact identity may reuse both planes. All other overlap is rejected before
// any write. On failure, out and the pixels remain unchanged.
inline bool nv12Orient(Nv12View src, unsigned rotation, bool mirrorPreview,
                       const Nv12Buffer *dst, Nv12View &out) {
    using namespace nv12_detail;
    Span sy, suv;
    if ((rotation != 0 && rotation != 180) || !valid(src, sy, suv))
        return false;
    const bool flipY = rotation == 180;
    const bool flipX = flipY != mirrorPreview;
    const bool identity = !flipX && !flipY;
    if (!dst) {
        if (!identity)
            return false;
        out = src;
        return true;
    }

    Span dy, duv;
    if (dst->width != src.width || dst->height != src.height || !valid(*dst, dy, duv))
        return false;
    const bool same = src.y.data == dst->y.data && src.y.stride == dst->y.stride &&
                      src.uv.data == dst->uv.data && src.uv.stride == dst->uv.stride;
    if (!(identity && same)) {
        if (overlaps(sy, dy) || overlaps(sy, duv) ||
            overlaps(suv, dy) || overlaps(suv, duv))
            return false;
        rows<1>(src.y, dst->y, src.width, src.height, flipX, flipY);
        rows<2>(src.uv, dst->uv, src.width, src.height / 2, flipX, flipY);
    }
    out = {src.width, src.height,
           {dst->y.data, dst->y.stride, dst->y.bytes},
           {dst->uv.data, dst->uv.stride, dst->uv.bytes}};
    return true;
}

} // namespace gkcam

#endif
