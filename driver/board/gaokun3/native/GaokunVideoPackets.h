// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "QcomIrisBuffers.h"
#ifdef __cplusplus
extern "C" {
#endif

// Address and byte counts are the device's, after driver-owned DMA mapping.
struct gk_gen1_channel {
    void *context;
    int (*send)(void *, const void *, uint32_t);
    uint32_t session_id;
};
struct gk_gen1_buffer {
    enum qcom_iris_buffer type;
    uint32_t index, address, capacity, offset, bytes;
    uint64_t timestamp;
};
int gk_gen1_configure(const struct gk_gen1_channel *, const struct qcom_iris_buffer_query *, bool changed);
int gk_gen1_controls(const struct gk_gen1_channel *, const struct qcom_iris_buffer_query *);
int gk_gen1_unset(const struct gk_gen1_channel *, const struct gk_gen1_buffer *);
int gk_gen1_queue(const struct gk_gen1_channel *, const struct gk_gen1_buffer *);
int gk_gen1_eos(const struct gk_gen1_channel *);
#ifdef __cplusplus
}
#endif
