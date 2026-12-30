// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "camera_raw_fixture.h"

namespace {
// Post-pedestal green varies independently of chromaticity. Use both Bayer
// phases and derive the expected statistics directly from the chart.
struct Chart { unsigned red, green, blue; };
IspStats chart(Backend &b, Chart rgb) {
    const auto &c = b.publication.before.page;
    const bool rear = c.activeCam == slots::kRear;
    for (unsigned row = 0; row < c.height; ++row) {
        Byte group[5]{};
        for (unsigned i = 0; i < 4; ++i) {
            const unsigned value = 64 + ((row % 2 == i % 2) ? rgb.green :
                                         (bool(row % 2) != rear ? rgb.red : rgb.blue));
            group[i] = Byte(value >> 2);
            group[4] |= Byte((value & 3) << (2 * i));
        }
        auto *line = b.bytes.data() + row * c.stride;
        for (unsigned x = 0; x < c.lineBytes; x += 5) std::copy_n(group, 5, line + x);
    }
    return {IspDomain::LinearAfterBlsBeforeWb, rear ? Sensor::Ov13b10 : Sensor::Hi846,
            768, uint16_t(16 * rgb.red), uint16_t(16 * rgb.green), uint16_t(16 * rgb.blue)};
}

void replay(Backend &b, const dcci::HudStats &hud, bool rear) {
    const auto id = b.camera.startRawHud(hud, rear ? Position::Rear : Position::Front);
    assert(id);
    const auto start = b.mark;
    const auto base = b.delivered;
    Planes out(rear ? 2104 : 1632, rear ? 1560 : 1224);
    b.target = &out.buffer;
    auto submit = [&] { return b.camera.submitRaw(b.publication, out.buffer); };
    auto rejectTime = [&](uint64_t ns) {
        auto bad = b.publication;
        auto proof = b.receipt;
        bad.before.page.frameTimestampNs = bad.after.page.frameTimestampNs =
            proof.published.frameTimestampNs = ns;
        bad.receipt = &proof;
        const auto y = out.y, uv = out.uv;
        const auto n = b.delivered;
        assert(b.camera.submitRaw(bad, out.buffer) == SessionSample::Drop);
        assert(b.camera.id() == id && b.delivered == n);
        assert(y == out.y && uv == out.uv);
    };
    auto accept = [&](Chart rgb, unsigned cap, const IspPlan *filtered = nullptr) {
        const auto stats = chart(b, rgb);
        auto expected = filtered ? *filtered : optimizeIsp(stats.source, &stats);
        assert(expected.kelvin);
        expected.rawBlsQ9 = uint16_t(cap);
        const auto n = b.delivered;
        assert(submit() == (n == base ? SessionSample::First : SessionSample::Next));
        assert(b.delivered == n + 1);
        assert(b.applied.kelvin == expected.kelvin);
        assert(b.applied.rawBlsQ9 == cap);
        assert(b.applied.black14 == expected.black14);
        for (unsigned i = 0; i < 3; ++i) assert(b.applied.gainQ7[i] == expected.gainQ7[i]);
        for (unsigned i = 0; i < 9; ++i) assert(b.applied.ccmQ9[i] == expected.ccmQ9[i]);
        const auto &c = b.publication.before.page;
        Raw10View src{stats.source, RawPacking::Csi2Raw10, c.bayerOrder, b.bytes.data(),
                      b.bytes.size(), c.width, c.height, c.lineBytes, c.stride, c.frameBytes};
        Planes reference(out.w, out.h);
        assert(renderRaw10(src, reference.buffer, &expected, rear));
        assert(reference.y == out.y && reference.uv == out.uv);
        return expected.kelvin;
    };

    // Both the control page and the receipt agree, so only time can reject.
    b.frame(0);
    b.mark = start + 3;
    b.publication.before.observedNs = start + 2;
    b.publication.after.observedNs = b.mark;
    b.publication.before.page.frameTimestampNs = b.publication.after.page.frameTimestampNs =
        b.receipt.published.frameTimestampNs = start + 1;
    rejectTime(start - 1);
    rejectTime(start);
    rejectTime(b.publication.before.observedNs + 1);
    const Chart dim{16, 32, rear ? 24u : 16u};
    const auto k = accept(dim, 511);
    b.frame(1);
    assert(accept({20, 40, rear ? 30u : 20u}, 256) == k);
    // A new sequence with a repeated timestamp must leave the last good
    // surface intact. The missed sequence breaks chromaticity smoothing.
    const auto last = b.mark - 2;
    b.frame(0, true);
    rejectTime(last);
    b.frame(1);
    assert(accept({25, 48, rear ? 36u : 24u}, 0) != k);
    b.frame(0, true);
    assert(submit() == SessionSample::Next && !b.applied.kelvin && !b.applied.rawBlsQ9);
    b.frame(1);
    assert(accept(dim, 511) == k);

    // Change illuminant, then double exposure while drifting in colour.
    // Rear B/G goes from 24/32 to 51/64, exactly the inclusive 1/16 limit.
    // Independent interpolation of the CC0 curves at the 3:1 filtered ratios
    // (97,256,166) and (104,256,195). The previous and unfiltered matrices
    // both differ from the expected one. Exposure must follow the new frame.
    constexpr IspPlan frontPlan{5694, 1024, {328, 128, 187},
                               {1003, -554, 64, -6, 599, -79, 163, -606, 955}};
    constexpr IspPlan rearPlan{6962, 1024, {306, 128, 159},
                              {980, -580, 110, 14, 611, -113, 76, -503, 940}};
    b.frame(0);
    assert(accept(rear ? Chart{13, 32, 24} : Chart{12, 32, 21}, 511) == (rear ? 6735 : 5800));
    b.frame(1);
    accept(rear ? Chart{26, 64, 51} : Chart{25, 64, 40}, 0, rear ? &rearPlan : &frontPlan);
    assert(b.delivered == base + 7 && b.camera.stop(id));
    std::printf("%s generation %llu first +1 ns, caps 511/256/drop/0/off/511/511/0, K=%u\n",
                rear ? "OV13B10" : "HI846", (unsigned long long)id, unsigned(k));
}
} // namespace

int main() {
    dcci::HudStats hud{};
    hud.stage = 9;
    hud.front_hi846 = 0x846; hud.front_s5k4h7 = -1;
    hud.rear_ov13b10 = 0x560d42; hud.rear_s5k3l6 = -1;
    Backend b;
    b.camera.setConnected(true);
    b.camera.setAwake(true);
    for (bool rear : {false, true, false}) replay(b, hud, rear);
}
