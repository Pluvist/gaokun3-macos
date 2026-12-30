// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "DnkDot4.h"

#if defined(__hexagon__)
#if __HEXAGON_ARCH__ != 68 || defined(DNK_HOST_TEST)
#error "Only the offline Hexagon v68 target is supported"
#endif
#ifdef __HVX__
#if __HVX_ARCH__ != 68 || __HVX_LENGTH__ != 128
#error "This variant requires HVX v68 in 128-byte mode"
#endif
#include <hexagon_types.h>
static_assert(sizeof(HVX_Vector) == dnk::kBytes);
constexpr bool kHvx = true;
#else
constexpr bool kHvx = false;
#endif
extern "C" __attribute__((used, section(".rodata.dnk")))
const dnk::Descriptor dnk_descriptor_v1 = dnk::describe(kHvx);
extern "C" void dnk_dot4_v1(const int8_t *a, const int8_t *b, int32_t *out) {
#elif defined(DNK_HOST_TEST) && !defined(__HVX__)
extern "C" void dnk_cpu_test_dot4(const int8_t *a, const int8_t *b, int32_t *out) {
#else
#error "Host build is test-only, define DNK_HOST_TEST explicitly"
#endif
#ifdef __HVX__
    HVX_Vector x, y;
    __builtin_memcpy(&x, __builtin_assume_aligned(a, dnk::kBytes), sizeof(x));
    __builtin_memcpy(&y, __builtin_assume_aligned(b, dnk::kBytes), sizeof(y));
    const HVX_Vector dots = Q6_Vw_vrmpy_VbVb(x, y);
    __builtin_memcpy(__builtin_assume_aligned(out, dnk::kBytes), &dots, sizeof(dots));
#else
    // Each exact signed dot is in [-65024, 65536]. No intermediate wraps.
    for (unsigned i = 0; i < dnk::kLanes; ++i) {
        int32_t sum = 0;
        for (unsigned j = 4 * i; j < 4 * i + 4; ++j)
            sum += int32_t(a[j]) * int32_t(b[j]);
        out[i] = sum;
    }
#endif
}
