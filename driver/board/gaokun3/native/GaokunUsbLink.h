// SPDX-License-Identifier: BSD-2-Clause-Patent
// SC8280XP external DWC3 ports. Share the R35 port resume sequence between
// the Apple host and the pre-root polled host. Only PP, PIC and wake enables
// survive a PORTSC write; never echo PED, a pending reset or RW1C bits.
#pragma once
#include <stdint.h>

namespace gkusb {
constexpr uint32_t portKeep = 0x0e00c200U;
constexpr uint32_t hsResumeOpmode = 1U << 10; // Linux DWC3_GUCTL1_RESUME_OPMODE_HS_HOST

// Per-controller trial mask (bit 0 = C0, bit 1 = C1). Invalid masks
// leave both ports on the firmware USB2 path. Keep the old master switch.
constexpr bool useExternalSs(bool enable,unsigned mask,unsigned index) {
    return enable && mask<=3u && index<2u && (mask&(1u<<index));
}
// CCS and PED can both be clear during a link transition. Allow only a
// quiescent snapshot (zero PLS, Disabled or RxDetect) before a PHY switch.
constexpr bool idleCompanion(uint32_t ps) {
    const unsigned pls = (ps >> 5) & 15U;
    return !(ps & 0x8000001bU) && (pls == 0 || pls == 4 || pls == 5);
}
// Only a powered, connected, enabled port in U3 can be resumed. Leave
// overcurrent and either kind of reset to the host's port state machine.
constexpr bool resumableU3(uint32_t ps) {
    return (ps & 0x800003fbU) == 0x263U;
}
constexpr bool ssControlActive(uint32_t ps) {
    return (ps&0x800003fbu)==0x203u &&
           (((ps>>10)&15u)==4u || ((ps>>10)&15u)==5u);
}
// Match prepareRootPort() in GaokunUsbStore.h. Only PORTPMSC of
// the SuperSpeed companion has U1/U2 timeout fields here.
constexpr uint32_t ssTimeoutsOff(uint32_t v) {
    return v==UINT32_MAX ? v : v&~0xffffu;
}
constexpr bool ssEnabled(uint32_t ps) {
    return (ps&0x8000021bu)==0x203u && (((ps>>10)&15u)==4u || ((ps>>10)&15u)==5u);
}

// xHCI USB3 resume goes straight to U0. Request it only for actual
// endpoint traffic, never from the idle poller or during a reset.
template<class Write>
inline bool resumeSuperSpeedIfU3(uint32_t ps, Write write) {
    const unsigned speed = (ps >> 10) & 15U;
    if ((speed != 4 && speed != 5) || !resumableU3(ps)) return false;
    write((ps & portKeep) | (1U << 16));
    return true;
}

constexpr bool usb2Link(uint32_t ps,unsigned state) {
    const unsigned speed=(ps>>10)&15u;
    // PP, PED, CCS, no OCA/PR/WPR and the expected link state.
    return speed>=1 && speed<=3 && (ps&0x800003fbu)==(0x203u|(state<<5));
}
// A new link state change is expected after Resume. Leave new hub
// events and speed changes to the port state machine instead of forcing U0.
constexpr bool sameUsb2Port(uint32_t before,uint32_t now,unsigned state) {
    constexpr uint32_t changes=(0x1fu<<17)|(1u<<23);
    return usb2Link(now,state) && !((now^before)&0x3c00u) && !(now&~before&changes);
}
constexpr bool sameResumingPort(uint32_t before,uint32_t now) {
    return sameUsb2Port(before,now,15);
}

template<class Write, class Delay, class Read>
inline bool resumeUsb2IfU3(uint32_t ps, Write write, Delay waitMs, Read readBack) {
    if (!usb2Link(ps,3)) return false;
    const uint32_t select = (ps & portKeep) | (1U << 16);
    write(select | (15U << 5)); // Resume
    waitMs(20U);
    const uint32_t now = readBack();
    // A concurrently completed resume needs no link-state write. Accept
    // it only for the original powered device with no new hub event.
    if (sameUsb2Port(ps,now,0)) return true;
    if (!sameResumingPort(ps,now)) return false;
    write((now & portKeep) | (1U << 16)); // U0, preserving the live wake mask
    waitMs(2U);
    return true;
}
} // namespace gkusb
