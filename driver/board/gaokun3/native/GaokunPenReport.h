// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace gkpen {
// Standalone HID 1.11 input report. IOHIDEventDriver::parseDigitizerElement
// groups the absolute axes, switches and pressure by their Stylus collection.
// This descriptor belongs to a separate device, never to the IF0 collection.
constexpr uint8_t kPenPage=0x0d, kPenUsage=0x02, kPenReportId=1;
constexpr unsigned kPenReportBytes=8;
constexpr int32_t kPenAxisMax=65535, kPenPressureMax=4095;
constexpr uint8_t kPenDescriptor[]={
    0x05,kPenPage, 0x09,kPenUsage, 0xa1,0x01, // Digitizers / Pen (Application)
    0x85,kPenReportId,
    0x09,0x20, 0xa1,0x00,                     // Stylus (Physical)
    0x09,0x42, 0x09,0x32,                     // Tip Switch, In Range
    0x15,0x00, 0x25,0x01,                     // Logical 0..1
    0x75,0x01, 0x95,0x02, 0x81,0x02,          // 2 x 1 bit Data, Variable, Absolute
    0x75,0x06, 0x95,0x01, 0x81,0x03,          // 6 constant bits
    0x05,0x01, 0x09,0x30, 0x09,0x31,          // Generic Desktop / X, Y
    0x27,0xff,0xff,0x00,0x00,                 // Logical max +65535
    0x75,0x10, 0x95,0x02, 0x81,0x02,          // 2 x 16 bits absolute
    0x05,kPenPage, 0x09,0x30,                 // Digitizers / Tip Pressure
    0x26,0xff,0x0f, 0x95,0x01, 0x81,0x02,     // 1 x 16 bits, logical 0..4095
    0xc0,0xc0
};

struct PenSample {
    // Already mapped to the display. Keep inputs wide until bounds checks.
    int32_t x=0, y=0;
    bool positionValid=false, inRange=false, tipDown=false;
    // Caller supplies a fresh, matched, model-normalized sample (0..4095,
    // as in EGoTouchRev's stylus output and gk3pend). Never raw IF0 slots.
    int32_t pressure=0;
    bool pressureValid=false;

    // PenFusion's PenPoint carries a full-scale 16-bit value. Drop the
    // low four bits only after range and freshness checks. This exactly
    // recovers a 0..4095 input expanded by PenFusion, without setting tip.
    constexpr void setNormalizedPressure16(int32_t value, bool fresh) {
        pressureValid=fresh && value>=0 && value<=65535;
        pressure=pressureValid ? value>>4 : 0;
    }
};

// Keep one report per pen. True means submit all eight bytes, including
// the ID. Delivery and any retries of a rejected release belong to the caller.
struct PenReport {
    uint8_t bytes[kPenReportBytes]={kPenReportId};

    [[nodiscard]] bool release() {
        // Retain the last good X/Y so a lift cannot jump to the origin.
        const bool active=bytes[1]!=0;
        bytes[1]=bytes[6]=bytes[7]=0;
        return active;
    }

    [[nodiscard]] bool update(const PenSample &s) {
        if(!s.positionValid || !s.inRange || s.x<0 || s.x>kPenAxisMax ||
           s.y<0 || s.y>kPenAxisMax)
            return release();

        // IOHID's collection path can set button 0 from pressure. Zero it
        // even on a valid hover, and never infer contact from pressure alone.
        const bool down=s.tipDown && s.pressureValid &&
                        s.pressure>0 && s.pressure<=kPenPressureMax;
        const uint16_t pressure=down?uint16_t(s.pressure):0;
        bytes[1]=down?0x03:0x02;
        bytes[2]=uint8_t(s.x);
        bytes[3]=uint8_t(s.x>>8);
        bytes[4]=uint8_t(s.y);
        bytes[5]=uint8_t(s.y>>8);
        bytes[6]=uint8_t(pressure);
        bytes[7]=uint8_t(pressure>>8);
        return true;
    }
};
}
