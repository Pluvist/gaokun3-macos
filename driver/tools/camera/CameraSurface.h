// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include <stddef.h>
#include <stdint.h>

// An exclusive pair of locked full-range NV12 planes. Valid only during
// a synchronous call. The caller owns the pixel buffer and its lock.
typedef struct GKCameraPlanes {
    size_t width, height;
    uint8_t *y, *uv;
    size_t yStride, uvStride;
} GKCameraPlanes;

typedef struct GKCameraSample {
    uint64_t generation, sequence, uptimeNs;
    uint32_t camera; // GaokunCamAbi front=1, rear=2. Zero on rejection.
} GKCameraSample;

#ifdef __cplusplus
#include "Camera/CameraPipeline.h"
namespace gkcam {

// The backend deliver callback accepts only this private staging operation.
// A separate live permission/lease/indicator check is mandatory at CMIO send.
[[nodiscard]] inline GKCameraSample submitRawToSurface(CameraPipeline &pipeline,
        const RawPublication &frame, uint64_t generation, const GKCameraPlanes &p) {
    const auto &page = frame.before.page;
    if (!generation || generation != pipeline.id() ||
        frame.before.access.generation != generation ||
        p.width != page.width || p.height != page.height || !p.height ||
        p.yStride > SIZE_MAX / p.height || p.uvStride > SIZE_MAX / p.height)
        return {};
    const Nv12Buffer dst{p.width, p.height,
        {p.y, p.yStride, p.yStride * p.height},
        {p.uv, p.uvStride, p.uvStride * (p.height / 2)}};
    const GKCameraSample sample{generation, page.frameSeq, page.frameTimestampNs, page.activeCam};
    if (pipeline.submitRaw(frame, dst) == SessionSample::Drop || pipeline.id() != generation)
        return {};
    return sample;
}
} // namespace gkcam
#endif
