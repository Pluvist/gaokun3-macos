// SPDX-License-Identifier: BSD-2-Clause-Patent
// Mono HAL adapter under host test. The caller supplies one stable ring snapshot.
#pragma once
#include "ShengAudioMic.h"

static inline uint32_t gk_mic_read_frames(const int16_t *ring, uint32_t capacity,
        uint64_t written, uint32_t ready, uint64_t time, uint32_t count,
        float gain, float *dst)
{
    if (!dst || !count) return 0;
    // Clip before adding any frame index. A request past UINT64_MAX can
    // still start with captured samples; never wrap its tail to frame zero.
    const uint64_t available = ready && time < written ? written - time : 0;
    const uint32_t end = available < count ? (uint32_t)available : count;
    const uint64_t first = written > capacity ? written - capacity : 0;
    uint32_t skip = 0;
    if (time < first) {
        const uint64_t lost = first - time;
        skip = lost < end ? (uint32_t)lost : end;
        for (uint32_t i = 0; i < skip; ++i) dst[i] = 0.0f;
    }
    const uint32_t missed = sheng_mic_read_frames(ring, capacity, written, ready,
            time + skip, end - skip, gain, dst + skip);
    for (uint32_t i = end; i < count; ++i) dst[i] = 0.0f;
    return skip || missed || end != count;
}
