// SPDX-License-Identifier: BSD-2-Clause-Patent
// Text adapter for the independent reference test. No hardware or frame inputs.
#include "../board/gaokun3/native/Camera/CameraIsp.h"
#include <stdio.h>

int main()
{
    using namespace gkcam;
    unsigned count;
    if (scanf("%u", &count) != 1 || count > 65536) return 1;
    for (unsigned i = 0; i < count; ++i) {
        unsigned id, r, g, b;
        if (scanf("%u%u%u%u", &id, &r, &g, &b) != 4 ||
            id > 255 || r > 65535 || g > 65535 || b > 65535)
            return 2;
        const auto sensor = static_cast<Sensor>(id);
        const IspStats s{IspDomain::LinearAfterBlsBeforeWb, sensor, 1,
                         uint16_t(r), uint16_t(g), uint16_t(b)};
        const auto p = optimizeIsp(sensor, &s);
        printf("%u %u %u %u %u", p.kelvin, p.black14, p.gainQ7[0],
               p.gainQ7[1], p.gainQ7[2]);
        for (const auto c : p.ccmQ9) printf(" %d", int(c));
        putchar('\n');
    }
}
