// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "../../board/gaokun3/native/GaokunStylusPressure.h"
#include <cstring>

// One device per measurement. Never infer coordinates, a pressure range,
// latency, or separate pen events from the four historical slots.
namespace gkprobe {
class PressureProbe {
    unsigned bytes_ = 0;
    bool previous_ = false;
    unsigned last_ = 0;
public:
    unsigned reports = 0, zero = 0, nonzero = 0, changes = 0;
    unsigned releases = 0, peak = 0, rejected = 0;
    bool configure(const uint8_t *data, unsigned count) {
        *this = PressureProbe{};
        gkpen::PressureDescriptor d{};
        // GaokunStylus republishes the selected input collection alone.
        if (!d.select(data, count) || count != d.length ||
            std::memcmp(data, d.bytes, count) != 0) return false;
        bytes_ = d.reportBytes;
        return true;
    }

    void reject() {
        ++rejected;
        previous_ = false;
    }

    void receive(unsigned id, const uint8_t *data, unsigned count) {
        // A one-byte-short report is indistinguishable from a stripped ID.
        // Only decode a complete report with both identifiers in agreement.
        if (!bytes_ || id != gkpen::reportId || !data || count != bytes_ ||
            data[0] != id) return reject();
        const unsigned raw = data[9] | (unsigned(data[10]) << 8);
        ++reports;
        if (raw) ++nonzero;
        else ++zero;
        if (previous_ && last_ != raw) ++changes;
        if (previous_ && last_ && !raw) ++releases;
        if (raw > peak) peak = raw;
        last_ = raw;
        previous_ = true;
    }
};
} // namespace gkprobe
