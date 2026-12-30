// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "camera_raw_fixture.h"
#include <cmath>
#include <cstring>

namespace {
struct Rgb { unsigned r, g, b; };
struct Patch { double y, u, v; };
struct Motion {
    Patch last{};
    double peak = 0, sum = 0, chroma = 0;
    unsigned count = 0;
    void add(Patch cur) {
        if (count++) {
            const double uv = std::max(std::abs(cur.u-last.u), std::abs(cur.v-last.v));
            const double d = std::max(uv, std::abs(cur.y-last.y));
            sum += d;
            peak = std::max(peak, d);
            chroma = std::max(chroma, uv);
        }
        last = cur;
    }
    double mean() const { return sum / (count - 1); }
};

// Source coordinates, following the object rather than measuring an edge
// moving across a fixed pixel. Average over 32x32 luma and 16x16 UV pairs.
Patch region(const Planes &p, bool rear, unsigned left) {
    const size_t x = rear ? p.w - left - 32 : left, y = rear ? p.h - 80 : 48;
    Patch a{};
    for (unsigned j = 0; j < 32; ++j) for (unsigned i = 0; i < 32; ++i) {
        a.y += p.y[(y+j)*p.buffer.y.stride+x+i];
        if ((i|j) & 1) continue;
        const size_t k = (y+j)/2*p.buffer.uv.stride+x+i;
        a.u += p.uv[k];
        a.v += p.uv[k+1];
    }
    return {a.y/1024, a.u/256, a.v/256};
}

// The background and moving patch have independent colour and brightness.
// Noise is deterministic per photosite. Clip one site of a single colour
// per 4x4 block, leaving the other 15 sites unchanged.
void pack(Backend &b, bool rear, Rgb bg, unsigned left, unsigned seed,
          bool brightCard, int clip) {
    const auto &c = b.publication.before.page;
    const Rgb card = rear ? Rgb{45,96,72} : Rgb{39,96,63};
    const bool noisy = seed != 0;
    for (unsigned y = 0; y < c.height; ++y) {
        Byte *p = b.bytes.data() + y*c.stride;
        for (unsigned x = 0; x < c.width; x += 4, p += 5) {
            const bool object = x >= left && x < left+192;
            const auto rgb = object ? Rgb{74,35,14} :
                brightCard && x >= c.width-128 ? card : bg;
            const unsigned levels[] = {rgb.r, rgb.g, rgb.b};
            p[4] = 0;
            for (unsigned i = 0; i < 4; ++i) {
                const int ch = (i%2 == y%2) ? 1 : (bool(y%2) != rear ? 0 : 2);
                unsigned v = 64 + levels[ch];
                if (noisy && !object) {
                    seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5;
                    v += ch == 1 ? int(seed % 3)-1 : int(seed % 5)-2;
                }
                if (ch == clip && y%4 < 2 && i < 2 && (ch != 1 || i == 0)) v = 1023;
                p[i] = Byte(v >> 2);
                p[4] |= Byte((v & 3) << (2*i));
            }
        }
    }
}

void run(Backend &b, bool rear, bool baseline) {
    dcci::HudStats hud{};
    hud.stage = 9;
    hud.front_hi846 = 0x846; hud.front_s5k4h7 = -1;
    hud.rear_ov13b10 = 0x560d42; hud.rear_s5k3l6 = -1;
    const auto sensor = rear ? Sensor::Ov13b10 : Sensor::Hi846;
    const auto pos = rear ? Position::Rear : Position::Front;
    const auto name = rear ? "OV13B10" : "HI846";
    Planes out(rear ? 2104 : 1632, rear ? 1560 : 1224), check(out.w, out.h);
    b.target = &out.buffer;
    auto id = b.camera.startRawHud(hud, pos);
    assert(id);
    unsigned n = 0;
    auto submit = [&](Rgb bg, unsigned left, unsigned seed = 0,
                      bool card = false, int clip = -1) {
        b.frame(n%2);
        pack(b, rear, bg, left, seed, card, clip);
        const auto &c = b.publication.before.page;
        const Raw10View src{sensor, RawPacking::Csi2Raw10, unsigned(rear), b.bytes.data(),
                            b.bytes.size(), c.width, c.height, c.lineBytes, c.stride, c.frameBytes};
        const unsigned prior = b.delivered;
        assert(b.camera.submitRaw(b.publication, out.buffer) ==
               (n ? SessionSample::Next : SessionSample::First));
        ++n;
        assert(b.delivered == prior + 1);
        const int k = b.applied.kelvin;
        if (clip >= 0) assert(!k && !raw_capture_detail::measure(src).neutralCells);
        if (!k || !seed) {
            assert(renderRaw10(src, check.buffer, k ? &b.applied : nullptr, rear));
            assert(check.y == out.y && check.uv == out.uv);
        }
        return k;
    };

    // Hand-written off-knot inputs with large light steps at alternating
    // exposures. Also use a small chromaticity step to expose stale filters.
    const Rgb front[] = {{29,48,22}, {70,173,116}, {113,187,86}, {19,48,32}};
    const Rgb back[] = {{37,48,24}, {83,173,130}, {144,187,94}, {23,48,36}};
    const auto *chart = rear ? back : front;
    auto direct = [&](Rgb rgb) {
        const IspStats s{IspDomain::LinearAfterBlsBeforeWb, sensor, 768,
                         uint16_t(16*rgb.r), uint16_t(16*rgb.g), uint16_t(16*rgb.b)};
        return int(optimizeIsp(sensor, &s).kelvin);
    };
    std::printf("%s off-knot K/UV error", name);
    for (unsigned i = 0; i < 4; ++i) {
        const int k = submit(chart[i], 320);
        const auto gray = region(out, rear, 32);
        const double error = std::max(std::abs(gray.u-128), std::abs(gray.v-128));
        std::printf(" %d/%.0f", k, error);
        assert(k == direct(chart[i]) && std::abs(k - (i%2 ? 5500 : 3150)) < 250);
        if (!baseline || chart[i].g >= 64) assert(error <= 3);
    }
    auto near = chart[1];
    near.r += 2;
    near.b -= 2;
    assert(direct(near) != direct(chart[1]));
    for (int ch = 0; ch < 3; ++ch) {
        assert(submit(chart[0], 256) == direct(chart[0]));
        assert(submit(chart[1], 256) == direct(chart[1]));
        assert(!submit(chart[1], 256, 0, false, ch));
        assert(submit(near, 256) == direct(near));
    }
    assert(submit(chart[0], 256) == direct(chart[0]));
    assert(submit(chart[1], 256) == direct(chart[1]));
    assert(submit(near, 256) != direct(near)); // control: history is observable
    assert(b.camera.stop(id));
    id = b.camera.startRawHud(hud, pos);
    assert(id);
    n = 0;
    assert(submit(near, 256) == direct(near));
    std::printf(" RGB single-site clips + restart OK\n");

    // A persistent small bright card has exactly the chromaticity of the
    // G=32 background. Crossing the floor must not turn its correction off.
    assert(b.camera.stop(id));
    id = b.camera.startRawHud(hud, pos);
    assert(id);
    n = 0;
    Motion mixed, object;
    for (unsigned i = 0; i < 10; ++i) {
        const unsigned g = 31+i%2, left = 256+56*i;
        const int k = submit(rear ? Rgb{15,g,24} : Rgb{13,g,21}, left, 0, true);
        // Rounding the mixed 14-bit means can perturb the fitted K slightly.
        assert(std::abs(k - direct(rear ? Rgb{15,32,24} : Rgb{13,32,21})) <= 10);
        mixed.add(region(out, rear, unsigned(out.w)-64));
        object.add(region(out, rear, left+64));
    }
    std::printf("%s mixed card/object peak %.2f/%.2f card last UV %.0f,%.0f\n",
                name, mixed.peak, object.peak, mixed.last.u, mixed.last.v);
    assert(baseline || (mixed.peak <= 1 && object.peak <= 1));
    assert(baseline || (std::abs(mixed.last.u-128) <= 2 && std::abs(mixed.last.v-128) <= 2));

    // A small neutral moving into and out of the field must not let a few
    // bright cells switch the correction of the entire shadow background.
    Motion crossing, track;
    for (unsigned i = 0; i < 6; ++i) {
        const unsigned left = 216+100*i;
        assert(submit(rear ? Rgb{15,32,24} : Rgb{13,32,21}, left, 0, i%2));
        crossing.add(region(out, rear, 32));
        track.add(region(out, rear, left+64));
    }
    std::printf("%s entering card bg/object peak %.2f/%.2f\n", name,
                crossing.peak, track.peak);
    assert(baseline || (crossing.peak <= 1 && track.peak <= 1));

    for (bool warm : {true, false}) {
        Motion bg, moving;
        int lo = 10000, hi = 0;
        unsigned rejected = 0;
        constexpr unsigned greens[] = {31,32,33,31,34,32,30,33};
        for (unsigned i = 0; i < 32; ++i) {
            const unsigned g = greens[i%8], left = 192 + (i*124)%1056;
            const auto a = chart[warm ? 0 : 3];
            const Rgb rgb{(a.r*g+24)/48, g, (a.b*g+24)/48};
            const int k = submit(rgb, left, 0x925ab831u + 301*i);
            if (k) { lo = std::min(lo,k); hi = std::max(hi,k); }
            else ++rejected;
            bg.add(region(out, rear, 32));
            moving.add(region(out, rear, left+64));
        }
        std::printf("%s noisy %s rejected=%u K=%d..%d bg peak/mean/UV %.2f/%.2f/%.2f "
                    "object %.2f/%.2f/%.2f\n", name, warm ? "warm" : "cool", rejected,
                    lo, hi, bg.peak, bg.mean(), bg.chroma, moving.peak, moving.mean(), moving.chroma);
        assert(rejected == 12 && lo > 2500 && hi < 6500);
        assert(warm ? hi < 3500 : lo > 5000);
        assert(baseline || (bg.peak <= 6 && moving.peak <= 7));
    }
    assert(b.camera.stop(id) && !b.lit && !b.owned);
}
} // namespace

int main(int argc, char **argv) {
    const bool baseline = argc == 2 && std::strcmp(argv[1], "--baseline") == 0;
    assert(argc == 1 || baseline);
    Backend b;
    b.camera.setAwake(true);
    b.camera.setConnected(true);
    run(b, false, baseline);
    run(b, true, baseline);
    std::printf("JISP holdout %u synthetic RAW10 frames OK\n", b.delivered);
}
