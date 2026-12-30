// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunPenPipeline.h"

// No pressure or position evidence in this lifetime test. Any HID report fails.
struct PipelineCheck {
    struct Sink {
        bool operator()(const uint8_t *, unsigned) const { assert(false); return false; }
    } sink;
    gkpen::PenPipeline<Sink> pipe{sink};
    void begin(gkpen::spi20::Peer peer, uint64_t now) {
        using namespace gkpen;
        constexpr uint8_t descriptor[]{
            6,10,255,9,3,0xa1,1,0x85,0x55,0x75,8,0x95,10,9,4,0x81,2,0xc0};
        const PenSetup cfg{PenPitch::Csot, Hpp3Mode::Raw12, 20000, 15000, true};
        assert(pipe.begin(peer, now, cfg, descriptor, sizeof descriptor));
    }
};
