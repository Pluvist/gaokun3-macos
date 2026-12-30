// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "camera_raw_fixture.h"

static void reopenFront(const dcci::HudStats &hud) {
    Backend b;
    b.camera.setAwake(true);
    b.camera.setConnected(true);
    auto neutral = [&](Position pos, Planes &out) {
        const auto id = b.camera.startRawHud(hud, pos);
        assert(id);
        b.target = &out.buffer;
        b.frame(0);
        assert(b.camera.submitRaw(b.publication, out.buffer) == SessionSample::First);
        assert(b.applied.kelvin && b.camera.stop(id));
    };
    Planes front(1632, 1224), rear(2104, 1560);
    neutral(Position::Front, front);
    // Retain a complete old publication, including the backing copy and receipt.
    Bytes kept;
    kept.swap(b.bytes);
    const auto receipt = b.receipt;
    auto late = b.publication;
    late.receipt = &receipt;
    neutral(Position::Rear, rear);

    const auto id = b.camera.startRawHud(hud, Position::Front);
    assert(id && id > late.before.access.generation);
    Planes out(1632, 1224);
    b.target = &out.buffer;
    assert(b.camera.submitRaw(late, out.buffer) == SessionSample::Drop);
    assert(b.camera.id() == id && b.delivered == 2);
    for (const auto *plane : {&out.y, &out.uv})
        assert(std::all_of(plane->begin(), plane->end(), [](Byte v) { return v == 73; }));

    // All metering patches clip. Place one G=65 at (4,0) in a black
    // neighbourhood. Only the second group's low byte distinguishes it.
    b.frame(0, true);
    const Byte black[] = {16,16,16,16,0, 16,16,16,16,0};
    std::copy_n(black, sizeof(black), b.bytes.data());
    std::copy_n(black, sizeof(black), b.bytes.data() + b.publication.before.page.stride);
    b.bytes[9] = 1;
    // The bottom-right green is lane 7 of the last odd row. Keep RAW
    // padding intact and expose only the minimum valid NV12 capacities.
    const auto &c = b.publication.before.page;
    const size_t end = (c.height - 1) * c.stride + c.lineBytes;
    std::copy_n(black, sizeof(black), b.bytes.data() + end - sizeof(black));
    std::copy_n(black, sizeof(black), b.bytes.data() + end - c.stride - sizeof(black));
    b.bytes[end - 1] = 0x40;
    out.buffer.y.bytes -= out.buffer.y.stride - out.w;
    out.buffer.uv.bytes -= out.buffer.uv.stride - out.w;
    for (unsigned height : {c.height - 1, c.height + 1}) {
        auto bad = b.publication;
        auto proof = b.receipt;
        bad.before.page.height = bad.after.page.height = proof.published.height = height;
        bad.receipt = &proof;
        assert(b.camera.submitRaw(bad, out.buffer) == SessionSample::Drop);
        assert(b.camera.id() == id && b.delivered == 2);
        for (const auto *plane : {&out.y, &out.uv})
            assert(std::all_of(plane->begin(), plane->end(), [](Byte v) { return v == 73; }));
    }
    assert(b.camera.submitRaw(b.publication, out.buffer) == SessionSample::First);
    assert(!b.applied.kelvin && !b.applied.rawBlsQ9 && b.delivered == 3);
    // Linear sRGB toe: round(255 * 12.92 * 0.587 / (1023 - 64)) = 2.
    assert(out.y[0] == 0 && out.y[4] == 2);
    assert(out.y[out.buffer.y.bytes - 1] == 2);
    for (const auto *plane : {&out.buffer.y, &out.buffer.uv}) {
        const size_t rows = plane == &out.buffer.y ? out.h : out.h / 2;
        for (size_t row = 0; row < rows; ++row)
            for (size_t x = out.w; x < plane->stride; ++x)
                assert(plane->data[row * plane->stride + x] == 73);
    }
    assert(b.camera.stop(id));
}

int main() {
    dcci::HudStats hud{};
    hud.stage = 9;
    hud.front_hi846 = 0x846; hud.front_s5k4h7 = -1;
    hud.rear_ov13b10 = 0x560d42; hud.rear_s5k3l6 = -1;
    reopenFront(hud);
    Backend b;
    assert(!b.camera.startRawHud(hud));
    b.camera.setAwake(true);
    b.camera.setConnected(true);
    auto alt = hud;
    alt.front_hi846 = -1;
    alt.front_s5k4h7 = 0x487b;
    assert(!b.camera.startRawHud(alt) && !b.armed);
    b.badGeneration = true;
    assert(!b.camera.startRawHud(hud) && !b.owned && !b.lit && b.stopped == 1);
    b.badGeneration = false;
    b.badProfile = true;
    assert(!b.camera.startRawHud(hud) && !b.owned && !b.lit && b.stopped == 2);
    b.badProfile = false;
    b.exercise(false, hud);
    b.exercise(true, hud);
    auto id = b.camera.startRawHud(hud);
    assert(id);
    Planes out(1632, 1224);
    b.target = &out.buffer;
    // A late frame from the old route cannot close the new one or publish.
    assert(b.camera.submitRaw(b.publication, out.buffer) == SessionSample::Drop && b.camera.id() == id);
    b.frame(0);
    b.allowed = false;
    assert(b.camera.submitRaw(b.publication, out.buffer) == SessionSample::Drop);
    assert(!b.camera.id() && !b.owned && !b.lit && b.delivered == 4);
    assert(std::all_of(out.y.begin(), out.y.end(), [](Byte x) { return x == 73; }));
    b.allowed = true;
    assert(b.camera.startRawHud(hud));
    b.frame(0);
    b.reject = true;
    assert(b.camera.submitRaw(b.publication, out.buffer) == SessionSample::Drop);
    assert(!b.camera.id() && !b.owned && !b.lit && b.delivered == 4);
    assert(b.camera.startRawHud(hud));
    b.camera.setAwake(false);
    assert(!b.camera.id() && !b.owned && !b.lit);
    std::puts("RAW pipeline rejects wrong sensors, stale/reused slots, bad packing, revoked leases and denied sinks");
}
