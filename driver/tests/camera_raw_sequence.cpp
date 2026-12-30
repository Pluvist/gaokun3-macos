// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "camera_raw_fixture.h"
#include <cmath>

namespace {
struct Rgb { unsigned r, g, b; }; // RAW10 after subtracting the 64-code pedestal

// Independently pack the two CSI-2 mosaics. A coloured foreground crosses
// the metering grid and the edges, leaving neutral background for AWB.
void fill(Backend &b, bool rear, Rgb bg, Rgb fg, unsigned left, unsigned right,
          bool clipGrid = false) {
    const auto &c = b.publication.before.page;
    for (unsigned y = 0; y < c.height; ++y) {
        Byte *p = b.bytes.data() + y * c.stride;
        for (unsigned x = 0; x < c.width; x += 4, p += 5) {
            p[4] = 0;
            for (unsigned i = 0; i < 4; ++i) {
                const auto rgb = x + i >= left && x + i < right ? fg : bg;
                const unsigned gbrg[] = {rgb.g, rgb.b, rgb.r, rgb.g};
                const unsigned grbg[] = {rgb.g, rgb.r, rgb.b, rgb.g};
                // One saturated green per 4x4 block invalidates every metering
                // patch, even though 15/16 of the photosites are untouched.
                const unsigned v = clipGrid && y % 4 == 0 && i == 0
                    ? 1023 : 64 + (rear ? grbg : gbrg)[2 * (y % 2) + i % 2];
                p[i] = Byte(v / 4);
                p[4] |= Byte((v % 4) << (2 * i));
            }
        }
    }
}

// Flat regions of uncorrected frames have a direct full-range BT.601 oracle.
void checkFlat(const Planes &out, Rgb rgb) {
    const auto code = [](unsigned v) {
        const double x = v / 959.;
        return 255 * (x <= .0031308 ? 12.92 * x : 1.055 * std::pow(x, 1 / 2.4) - .055);
    };
    const auto r = code(rgb.r), g = code(rgb.g), b = code(rgb.b);
    const auto y = .299 * r + .587 * g + .114 * b;
    const auto u = 128 + (b - y) / 1.772, v = 128 + (r - y) / 1.402;
    for (size_t j = 0; j < out.h; ++j) {
        for (size_t x = 0; x < out.buffer.y.stride; ++x) {
            const auto actual = out.y[j * out.buffer.y.stride + x];
            assert(x < out.w ? std::abs(actual - std::round(y)) <= 1 : actual == 73);
        }
        if (j % 2) continue;
        for (size_t x = 0; x < out.buffer.uv.stride; ++x) {
            const auto actual = out.uv[(j / 2) * out.buffer.uv.stride + x];
            assert(x < out.w ? std::abs(actual - std::round(x % 2 ? v : u)) <= 1 : actual == 73);
        }
    }
}

void exerciseSequence(bool rear) {
    Backend b;
    dcci::HudStats hud{};
    hud.stage = 9;
    hud.front_hi846 = 0x846; hud.front_s5k4h7 = -1;
    hud.rear_ov13b10 = 0x560d42; hud.rear_s5k3l6 = -1;
    b.camera.setAwake(true);
    b.camera.setConnected(true);
    const auto id = b.camera.startRawHud(hud, rear ? Position::Rear : Position::Front);
    assert(id);
    Planes out(rear ? 2104 : 1632, rear ? 1560 : 1224);
    b.target = &out.buffer;
    const Rgb warm = rear ? Rgb{372, 512, 263} : Rgb{303, 512, 238};
    const Rgb cool = rear ? Rgb{240, 512, 388} : Rgb{200, 512, 350};
    const Rgb cast{927, 263, 13};
    auto submit = [&](Rgb bg, unsigned left = 0, unsigned right = 0, bool clipGrid = false) {
        const auto n = b.delivered;
        b.frame(n % 2);
        fill(b, rear, bg, cast, left, right, clipGrid);
        assert(b.camera.submitRaw(b.publication, out.buffer) ==
               (n ? SessionSample::Next : SessionSample::First));
        assert(b.delivered == n + 1);
        return b.applied.kelvin;
    };
    const auto warmK = submit(warm), coolK = submit(cool);
    assert(warmK && coolK > warmK + 1000);
    for (unsigned x = 0; x < out.w; x += 326) {
        assert(submit(cool, x, x + 616) == coolK);
        const unsigned sample = rear ? unsigned(out.w) - 1 - x : x;
        // Inspect the moving stripe away from its interpolated edge.
        const unsigned mid = (x + std::min(x + 616, unsigned(out.w))) / 2;
        assert(out.y[rear ? out.w - 1 - mid : mid] != out.y[sample < out.w / 2 ? out.w - 1 : 0]);
    }
    for (Rgb bad : {Rgb{12, 31, 21}, cast, Rgb{5, 105, 920}, Rgb{959, 959, 959}, Rgb{}}) {
        assert(!submit(bad));
        checkFlat(out, bad);
        assert(submit(warm) == warmK);
        assert(submit(cool) == coolK);
    }
    // Independent, off-knot charts. Alternate light on every exposure
    // change so a stale plan or one-frame delay cannot match the oracle.
    const Rgb frontCharts[] = {{44,83,40}, {139,373,263}, {467,881,425},
                               {31,83,58}, {198,373,180}, {327,881,620}};
    const Rgb rearCharts[] = {{55,83,44}, {166,373,290}, {583,881,466},
                              {37,83,65}, {247,373,197}, {392,881,685}};
    const Sensor sensor = rear ? Sensor::Ov13b10 : Sensor::Hi846;
    for (unsigned i = 0; i < 6; ++i) {
        const auto rgb = (rear ? rearCharts : frontCharts)[i];
        const IspStats stats{IspDomain::LinearAfterBlsBeforeWb, sensor, 768,
                             uint16_t(rgb.r * 16), uint16_t(rgb.g * 16), uint16_t(rgb.b * 16)};
        const int k = submit(rgb);
        assert(k == optimizeIsp(sensor, &stats).kelvin);
        assert(std::abs(k - (i % 2 ? 6100 : 3600)) < 150);
    }
    // A single clipped channel on an otherwise near-neutral chart.
    const Rgb over = rear ? Rgb{635,959,507} : Rgb{509,959,463};
    assert(!submit(over));
    checkFlat(out, over);
    assert(submit(warm) == warmK);
    // The unmasked control has ample neutrals. When all patches are lost
    // the asymmetric image must still be delivered, with no previous WB.
    assert(submit(cool, 133, 531) == coolK);
    assert(!submit(cool, 133, 531, true));
    const auto &c = b.publication.before.page;
    const Raw10View src{sensor, RawPacking::Csi2Raw10, unsigned(rear), b.bytes.data(),
                        b.bytes.size(), c.width, c.height, c.lineBytes, c.stride, c.frameBytes};
    assert(!raw_capture_detail::measure(src).neutralCells);
    Planes upright(out.w, out.h), expected(out.w, out.h);
    assert(renderRaw10(src, upright.buffer));
    Nv12View view{};
    assert(nv12Orient(upright.view(), rear ? 180 : 0, false, &expected.buffer, view));
    assert(expected.y == out.y && expected.uv == out.uv);
    assert(submit(warm) == warmK);
    assert(b.camera.stop(id) && !b.lit && !b.owned);
    std::printf("%s RAW10 %u frames warm/cool %u/%u K\n",
                rear ? "OV13B10" : "HI846", b.delivered, warmK, coolK);
}
} // namespace

int main() {
    exerciseSequence(false);
    exerciseSequence(true);
}
