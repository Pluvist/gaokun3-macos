// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "camera_raw_fixture.h"
#include <cmath>
#include <cstring>

namespace {
struct Rgb { unsigned r, g, b; }; // RAW10 after BLS
struct Yuv { int y, u, v; };
constexpr Rgb stripe{49, 24, 9}; // fixed object, never a neutral sample

// Independent flat-patch reference: interpolate linear RGB after the dot
// product, then apply sRGB and full-range BT.601 in double precision.
Yuv reference(Rgb rgb, const IspPlan &p, double strength) {
    const double in[] = {double(rgb.r), double(rgb.g), double(rgb.b)};
    double code[3];
    for (int i = 0; i < 3; ++i) {
        double corrected = 0;
        for (int j = 0; j < 3; ++j)
            corrected += in[j] * p.gainQ7[j] / 128 * p.ccmQ9[3*i+j] / 512;
        const double x = std::clamp((in[i] + strength * (corrected - in[i])) / 959, 0., 1.);
        code[i] = 255 * (x <= .0031308 ? 12.92 * x : 1.055 * std::pow(x, 1 / 2.4) - .055);
    }
    const double y = .299 * code[0] + .587 * code[1] + .114 * code[2];
    return {int(std::round(y)), int(std::round(128 + (code[2] - y) / 1.772)),
            int(std::round(128 + (code[0] - y) / 1.402))};
}

int delta(Yuv a, Yuv b) {
    return std::max({std::abs(a.y-b.y), std::abs(a.u-b.u), std::abs(a.v-b.v)});
}

void pack(Backend &b, bool rear, Rgb bg) {
    const auto &c = b.publication.before.page;
    for (unsigned y = 0; y < c.height; ++y) {
        Byte *row = b.bytes.data() + y * c.stride;
        for (unsigned x = 0; x < c.width; x += 4, row += 5) {
            const auto a = x < 256 ? stripe : bg;
            const unsigned other = (bool(y & 1) == rear) ? a.b : a.r;
            const unsigned even = 64 + ((y & 1) ? other : a.g);
            const unsigned odd = 64 + ((y & 1) ? a.g : other);
            row[0] = row[2] = Byte(even >> 2);
            row[1] = row[3] = Byte(odd >> 2);
            row[4] = Byte(((even & 3) | ((odd & 3) << 2)) * 17);
        }
    }
}

void exercise(Backend &b, bool rear, bool baseline) {
    dcci::HudStats hud{};
    hud.stage = 9;
    hud.front_hi846 = 0x846; hud.front_s5k4h7 = -1;
    hud.rear_ov13b10 = 0x560d42; hud.rear_s5k3l6 = -1;
    const auto sensor = rear ? Sensor::Ov13b10 : Sensor::Hi846;
    const auto pos = rear ? Position::Rear : Position::Front;
    const char *name = rear ? "OV13B10" : "HI846";
    Planes out(rear ? 2104 : 1632, rear ? 1560 : 1224), replay(out.w, out.h);
    b.target = &out.buffer;
    auto id = b.camera.startRawHud(hud, pos);
    assert(id);
    unsigned n = 0;
    auto at = [&](bool object) {
        const unsigned x = object == rear ? unsigned(out.w) - 16 : 16;
        return Yuv{out.y[x], out.uv[x], out.uv[x+1]};
    };
    auto submit = [&](Rgb bg, bool valid, bool fresh = false) {
        b.frame(n % 2);
        pack(b, rear, bg);
        const auto &c = b.publication.before.page;
        const Raw10View raw{sensor, RawPacking::Csi2Raw10, unsigned(rear), b.bytes.data(),
                            b.bytes.size(), c.width, c.height, c.lineBytes, c.stride, c.frameBytes};
        const auto before = b.delivered;
        assert(b.camera.submitRaw(b.publication, out.buffer) ==
               (n ? SessionSample::Next : SessionSample::First));
        ++n;
        assert(b.delivered == before + 1);
        const auto &p = b.applied;
        assert(bool(p.kelvin) == valid);
        const IspStats stats{IspDomain::LinearAfterBlsBeforeWb, sensor, 512,
                             uint16_t(bg.r * 16), uint16_t(bg.g * 16), uint16_t(bg.b * 16)};
        const auto direct = optimizeIsp(sensor, &stats);
        if (valid && fresh) assert(p.kelvin == direct.kelvin);
        const double t = std::clamp((bg.g - 32.) / 16, 0., 1.);
        const double strength = !valid ? 0. : baseline ? 1. :
            1 - std::round(511 * (1 - 3*t*t + 2*t*t*t)) / 512;
        const double local = std::clamp((bg.g - 32.) / 32, 0., 1.);
        assert(delta(at(false), reference(bg, p, valid ? std::max(local, strength) : 0.)) <= 1);
        assert(delta(at(true), reference(stripe, p, strength)) <= 1);
        if (!valid || fresh) {
            // A rejected chart must render as BLS alone. Check both planes,
            // orientation and padding. Bright fresh frames use the full plan.
            const IspPlan *plan = !valid ? nullptr : bg.g >= 48 ? &direct : &p;
            assert(renderRaw10(raw, replay.buffer, plan, rear));
            assert(out.y == replay.y && out.uv == replay.uv);
        }
        return at(false);
    };

    Yuv pair[2]{};
    for (unsigned i = 0; i < 6; ++i) {
        const unsigned g = 31 + i % 2;
        auto v = submit(rear ? Rgb{15,g,24} : Rgb{12,g,21}, g == 32, true);
        if (i >= 2) assert(!delta(pair[i % 2], v));
        pair[i % 2] = v;
    }
    std::printf("%s G31/32 YUV %d,%d,%d -> %d,%d,%d peak=%d\n", name,
                pair[0].y, pair[0].u, pair[0].v, pair[1].y, pair[1].u, pair[1].v,
                delta(pair[0], pair[1]));
    assert(delta(pair[0], pair[1]) <= (baseline ? 10 : 1));

    // Fixed colour ratios rounded to the nearest sensor code. Sweep past
    // both ends of the transition and reverse without clearing the history.
    for (bool warm : {false, true}) {
        auto chart = [&](unsigned g) {
            auto scale = [g](unsigned v) { return (v * g + 256) / 512; };
            return Rgb{scale(warm ? (rear ? 372 : 303) : (rear ? 240 : 200)), g,
                       scale(warm ? (rear ? 263 : 238) : (rear ? 388 : 350))};
        };
        Yuv last{}, object{};
        int peak = 0, fixed = 0;
        for (int i = -38; i <= 38; ++i) {
            const unsigned g = 67 - std::abs(i);
            const auto cur = submit(chart(g), g >= 32);
            if (i != -38) {
                peak = std::max(peak, delta(last, cur));
                fixed = std::max(fixed, delta(object, at(true)));
            }
            last = cur;
            object = at(true);
        }
        std::printf("%s %s G29..67..29 peak YUV background=%d stripe=%d\n",
                    name, warm ? "warm" : "cool", peak, fixed);
        assert(baseline || (peak <= 3 && fixed <= 6));
    }

    const Rgb cool = rear ? Rgb{30,64,49} : Rgb{25,64,44};
    const Rgb warm = rear ? Rgb{35,48,25} : Rgb{28,48,22};
    const Rgb nearby = rear ? Rgb{31,64,48} : Rgb{26,64,43};
    submit(cool, true, true);
    const auto k = b.applied.kelvin;
    submit(warm, true, true);
    assert(b.applied.kelvin + 1000 < k);
    for (Rgb bad : {Rgb{}, Rgb{10,20,14}, Rgb{400,96,8}, Rgb{30,959,49}}) {
        submit(cool, true, true);
        submit(bad, false);
        submit(nearby, true, true);
        assert(b.applied.kelvin != k);
        submit(warm, true, true);
    }
    submit(cool, true, true);
    assert(b.camera.stop(id));
    id = b.camera.startRawHud(hud, pos);
    assert(id);
    n = 0;
    submit(nearby, true, true);
    assert(b.applied.kelvin != k);
    assert(b.camera.stop(id) && !b.owned && !b.lit);
}
} // namespace

int main(int argc, char **argv) {
    const bool baseline = argc == 2 && std::strcmp(argv[1], "--baseline") == 0;
    assert(argc == 1 || baseline);
    Backend b;
    b.camera.setAwake(true);
    b.camera.setConnected(true);
    exercise(b, false, baseline);
    exercise(b, true, baseline);
    std::printf("JISP %u synthetic RAW10 frames OK\n", b.delivered);
}
