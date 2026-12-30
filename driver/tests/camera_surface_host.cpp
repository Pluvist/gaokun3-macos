// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "cammac_bridge.h"
#include <cassert>
#include <cstdio>
#include <vector>
int main() {
    for (unsigned cam : {1, 2}) {
        const size_t w = cam == 1 ? 1632 : 2104, h = cam == 1 ? 1224 : 1560;
        std::vector<uint8_t> y(h * (w+5)), uv((h/2) * (w+9));
        GKCameraPlanes p{w, h, y.data(), uv.data(), w+5, w+9};
        assert(!gkTestSensor(p, 3 - cam).generation);
        auto bad = p;
        bad.uvStride = SIZE_MAX;
        assert(!gkTestSensor(bad, cam).generation);
        bad = p;
        bad.uv = y.data();
        assert(!gkTestSensor(bad, cam).generation);
        const auto stamp = gkTestSensor(p, cam);
        assert(stamp.camera == cam && stamp.generation == 1 && stamp.sequence == 1 &&
               stamp.uptimeNs == 198);
        assert(y.front() && uv.front() && !y[w] && !uv[w]);
        assert((y.front() < y[(h-1) * (w+5) + w-1]) == (cam == 1));
    }
    std::puts("Surface ABI passed both native sensors, ownership, timestamps and disjoint-plane tests");
}
