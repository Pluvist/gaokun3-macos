// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace dnk {
constexpr unsigned kLanes = 32;
constexpr unsigned kBytes = kLanes * 4;

enum class Variant : uint8_t { Reject, Scalar, Hvx128 };

// Byte layout shared by host and DSP. The last four fields specify signed
// input element size, signed output element size, alignment and reserved zero.
struct Descriptor {
    uint8_t bytes[16];
};
constexpr Descriptor describe(bool hvx) {
    return {{'D', 'N', 'K', '4', 1, sizeof(Descriptor), 68, uint8_t(hvx ? 128 : 0),
             uint8_t(hvx), kLanes, 4, 2, 1, 4, kBytes, 0}};
}

// Supply independently verified application CDSP capabilities. Unknown fields
// are zero. The descriptor is a compatibility check, never authentication.
struct Caps {
    uint32_t socId;
    bool applicationCdsp;
    unsigned arch;
    unsigned hvxArch;
    unsigned hvxBytes;
    bool signedVrmpy;
};

inline Variant select(const Caps &caps, const uint8_t *data, size_t size) {
    if (caps.socId != 449 || !caps.applicationCdsp || caps.arch != 68 ||
        !data || size != sizeof(Descriptor))
        return Variant::Reject;
    const bool hvx = data[7] != 0;
    const Descriptor expected = describe(hvx);
    for (unsigned i = 0; i != sizeof(expected.bytes); ++i)
        if (data[i] != expected.bytes[i])
            return Variant::Reject;
    if (!hvx)
        return Variant::Scalar;
    return caps.hvxArch == 68 && caps.hvxBytes == 128 && caps.signedVrmpy
               ? Variant::Hvx128 : Variant::Reject;
}

// Check actual tile addresses in the address space of the eventual caller.
// Fixed 128-byte alignment makes distinct tiles disjoint. Inputs may coincide.
inline bool validTile(const int8_t *a, size_t na, const int8_t *b, size_t nb,
                      const int32_t *out, size_t nout) {
    const auto x = reinterpret_cast<uintptr_t>(a);
    const auto y = reinterpret_cast<uintptr_t>(b);
    const auto z = reinterpret_cast<uintptr_t>(out);
    return a && b && out && na == kBytes && nb == kBytes && nout == kBytes &&
           ((x | y | z) % kBytes == 0) && x != z && y != z;
}
} // namespace dnk

// Private leaf ABI. Call only after descriptor and tile validation. No RPC ABI.
#if defined(__hexagon__)
extern "C" void dnk_dot4_v1(const int8_t *, const int8_t *, int32_t *);
#elif defined(DNK_HOST_TEST)
extern "C" void dnk_cpu_test_dot4(const int8_t *, const int8_t *, int32_t *);
#endif
