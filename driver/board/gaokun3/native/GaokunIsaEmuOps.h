// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunIsaEmuOps.h: pure ARMv8.5 instruction decode and PSTATE helpers shared
// between GaokunIsaEmu.cpp and host unit tests.
#pragma once

#include <stdint.h>

namespace gaokun_isa {

// ARMv8.5 FEAT_FlagM2: AXFLAG (0xD500405F)
// Pseudocode (ARM DDI 0487 C6.2.21):
//   Z = PSTATE.Z | PSTATE.V
//   C = PSTATE.C & ~PSTATE.V
//   PSTATE.<N,Z,C,V> = <0, Z, C, 0>
static inline uint32_t applyAxflag(uint32_t cpsr) {
    uint32_t z = (cpsr >> 30) & 1U;
    uint32_t c = (cpsr >> 29) & 1U;
    uint32_t v = (cpsr >> 28) & 1U;
    uint32_t nz = z | v;
    uint32_t nc = c & (v ^ 1U);
    return (cpsr & ~0xF0000000U) | (nz << 30) | (nc << 29);
}

// ARMv8.5 FEAT_FlagM2: XAFLAG (0xD500403F)
// Pseudocode (ARM DDI 0487 C6.2.431):
//   N = ~PSTATE.C & ~PSTATE.Z
//   Z = PSTATE.Z & PSTATE.C
//   C = PSTATE.C | PSTATE.Z
//   V = ~PSTATE.C & PSTATE.Z
static inline uint32_t applyXaflag(uint32_t cpsr) {
    uint32_t z = (cpsr >> 30) & 1U;
    uint32_t c = (cpsr >> 29) & 1U;
    uint32_t nn = (c ^ 1U) & (z ^ 1U);
    uint32_t nz = z & c;
    uint32_t nc = c | z;
    uint32_t nv = (c ^ 1U) & z;
    return (cpsr & ~0xF0000000U) | (nn << 31) | (nz << 30) | (nc << 29) | (nv << 28);
}

} // namespace gaokun_isa
