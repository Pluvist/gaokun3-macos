// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/CameraPipeline.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace gkcam;

struct Receiver {
    bool permission = true, lease = false, light = false, busy = false, refuse = false;
    unsigned frames = 0;
    CameraPipeline *stream = nullptr;
    const IfeImage *nested = nullptr;
    const uint8_t *expected = nullptr;
    struct Handoff {
        const Nv12Buffer &target;
        const std::vector<uint8_t> &y, &uv;
    };
    const Handoff *handoff = nullptr;
    uint16_t temperature = 0;

    static bool operation(void *ctx, const SessionRoute &r, const Mode &mode, SessionOp op) {
        auto &self = *static_cast<Receiver *>(ctx);
        assert(mode.width && mode.height && mode.lanes == 4);
        assert(r.phy == (r.camera ? 0 : 3));
        assert(positionIndex(identityFor(r.module)->position) == r.camera);
        switch (op) {
        case SessionOp::Allowed: return self.permission;
        case SessionOp::Claim: assert(!self.lease); self.lease = true; return true;
        case SessionOp::Owned: return self.lease;
        case SessionOp::LedOn: self.light = true; return true;
        case SessionOp::LedLit: return self.light;
        case SessionOp::PowerOn:
        case SessionOp::Start: return self.lease && self.light && self.permission;
        case SessionOp::Drain: return !self.busy;
        case SessionOp::LedOff: self.light = false; return true;
        case SessionOp::Release: assert(!self.light); self.lease = false; return true;
        case SessionOp::Stop:
        case SessionOp::PowerOff: return true;
        case SessionOp::None: return false;
        }
        return false;
    }

    static bool accept(void *ctx, const SessionRoute &r, const CameraOutput &out) {
        auto &self = *static_cast<Receiver *>(ctx);
        assert(out.image.y.data == self.expected && r.id == out.key.generation);
        assert(out.key.sensor == r.module && self.light && self.lease && self.permission);
        if (self.handoff) {
            assert(self.nested);
            const auto &d = self.handoff->target;
            const auto &k = self.nested->key;
            assert(out.key.generation == k.generation && out.key.sensor == k.sensor &&
                   out.key.sequence == k.sequence && out.key.hostNs == k.hostNs);
            assert(out.image.width == d.width && out.image.height == d.height &&
                   out.image.y.stride == d.y.stride && out.image.y.bytes == d.y.bytes &&
                   out.image.uv.data == d.uv.data && out.image.uv.stride == d.uv.stride &&
                   out.image.uv.bytes == d.uv.bytes);
            assert(out.sample == (k.sequence ? SessionSample::Next : SessionSample::First));
            // Both planes must already match at delivery, even if submit()
            // would leave the right pixels in the buffer when it returns.
            assert(!std::memcmp(out.image.y.data, self.handoff->y.data(), d.y.bytes));
            assert(!std::memcmp(out.image.uv.data, self.handoff->uv.data(), d.uv.bytes));
        }
        if (self.nested) assert(self.stream->submit(*self.nested) == SessionSample::Drop);
        if (self.refuse) return false;
        self.temperature = out.next.kelvin;
        ++self.frames;
        return true;
    }
};

static void exercise(const CciSample &probe, Sensor s, size_t mode, bool rear, bool rotate, bool mirror) {
    const auto *m = modeAt(s, mode);
    const size_t w = m->width, h = m->height, n = w*h;
    Receiver recv;
    CameraPipeline camera({&recv, Receiver::operation, Receiver::accept}, 8);
    recv.stream = &camera;
    const CameraRequest request{rear ? Position::Rear : Position::Front, mode, rotate, mirror};
    assert(!camera.start(&probe, 1, request));
    camera.setAwake(true);
    camera.setConnected(true);
    if (rear) {
        assert(!camera.start(&probe, 1));
        assert(!camera.start(&probe, 1, {Position::Rear, mode, rotate, true}));
    }
    assert(!camera.start(&probe, 1, {request.position, SIZE_MAX}));
    const CciSample conflict[] = {probe, probe};
    assert(!camera.start(conflict, 2, request));
    const auto token = camera.start(&probe, 1, request);
    assert(token == 9 && !camera.start(&probe, 1, request));
    std::vector<uint8_t> src(n+n/2), dst(n+n/2, 255);
    src[0] = 73; src[n-1] = 31; src[w-1] = 9;
    src[n] = 6; src[n+1] = 44;
    const bool needsRotation = rear != rotate;
    const Nv12Buffer target{w, h, {dst.data(), w, n}, {dst.data()+n, w, n/2}};
    const auto *out = needsRotation || mirror ? &target : nullptr;
    recv.expected = out ? dst.data() : src.data();
    const auto &k = isp_detail::profiles[unsigned(s)-1].gains[3];
    IspObservation obs{token, 0, {IspDomain::LinearAfterBlsBeforeWb, s, 32,
        uint16_t(80000000u/k.red), 8000, uint16_t(80000000u/k.blue)}};
    IfeImage frame{{token, 0, 87, s}, true, IspDomain::Nv12Full601,
                   src.data(), src.size(), w, h, w, &obs};
    recv.nested = &frame;
    const auto drop = [&](const IfeImage &bad) {
        assert(camera.submit(bad, out) == SessionSample::Drop);
    };
    auto bad = frame; bad.bytes--; drop(bad);
    bad = frame; bad.key.sensor = Sensor::None; drop(bad);
    bad = frame; bad.stride = SIZE_MAX; drop(bad);
    bad = frame; bad.format = IspDomain::LinearAfterBlsBeforeWb; drop(bad);
    bad = frame; bad.completedAndCoherent = false; drop(bad);
    bad = frame; bad.width -= 2; drop(bad);
    assert(!recv.frames && dst[0] == 255);
    assert(camera.submit(frame, out) == SessionSample::First);
    assert(recv.frames == 1 && recv.temperature);
    if (out) {
        assert(dst[0] == (needsRotation ? 31 : 9));
        const size_t pos = needsRotation ? n + n/2 - 2 : n + w - 2;
        assert(dst[pos] == 6 && dst[pos+1] == 44);
    }
    frame.key.hostNs++;
    drop(frame); // repeated sequence
    frame.key.sequence++;
    frame.key.hostNs--;
    drop(frame); // repeated timestamp
    frame.key.hostNs++;
    assert(camera.submit(frame, out) == SessionSample::Next);
    assert(recv.frames == 2 && !recv.temperature); // stale statistics
    recv.permission = false;
    recv.busy = true;
    drop(frame);
    assert(recv.light && recv.lease && camera.id() == token);
    recv.busy = false;
    assert(camera.stop(token) && !recv.light && !recv.lease);
    recv.permission = true;
    dcci::HudStats hud{};
    hud.front_hi846 = s == Sensor::Hi846 ? 0x846 : -1;
    hud.front_s5k4h7 = s == Sensor::S5k4h7 ? 0x487b0000 : -1;
    hud.rear_ov13b10 = s == Sensor::Ov13b10 ? 0x560d42 : -1;
    hud.rear_s5k3l6 = s == Sensor::S5k3l6 ? 0x30c60000 : -1;
    assert(!camera.startHud(hud, request)); // not yet published
    hud.stage = 9;
    if (rear) assert(!camera.startHud(hud)); // no implicit rear
    auto second = camera.startHud(hud, request);
    assert(second == token + 1 && !camera.stop(token));
    drop(frame);
    frame.key.generation = second;
    frame.key.sequence = 0;
    frame.key.hostNs = 1;
    assert(camera.submit(frame, out) == SessionSample::First);
    assert(!recv.temperature && recv.frames == 3);
    GridConfig cfg{GridFormat::AwbBgRecordsLE, GridPath::Single,
                   IspDomain::LinearAfterBlsBeforeWb, true,
                   uint16_t(w), uint16_t(h), 0, 4, 2, {16000, 16000, 16000, 16000}, 0};
    const auto layout = cameraGridLayout(cfg);
    assert(layout.cells == 8);
    uint8_t raw[8 * 24]{};
    const auto &st = obs.stats;
    const uint16_t means[4] = {st.red, st.blue, st.green, st.green};
    for (size_t cell = 0; cell < 8; ++cell) {
        for (unsigned channel = 0; channel < 4; ++channel) {
            const auto n = layout.leftSamples;
            const auto sum = means[channel] * n;
            uint8_t *p = raw + cell * 24;
            for (unsigned j = 0; j < 4; ++j) p[channel*4+j] = uint8_t(sum >> (j*8));
            p[16+channel*2] = uint8_t(n);
            p[17+channel*2] = uint8_t(n >> 8);
        }
    }
    GridCapture grid{{s, second, 1}, cfg, raw, sizeof raw};
    frame.grid = &grid;
    frame.statistics = nullptr;
    auto pushNext = [&] {
        frame.key.sequence++;
        frame.key.hostNs++;
        assert(camera.submit(frame, out) == SessionSample::Next);
    };
    pushNext();
    assert(recv.temperature);
    pushNext(); // stale grid
    assert(!recv.temperature);
    grid.frame.sequence = 3;
    raw[sizeof raw - 1] = 0xff; // malformed final cell invalidates the entire grid
    pushNext();
    assert(!recv.temperature);
    grid.frame.sequence = 4;
    raw[sizeof raw - 1] = uint8_t(layout.leftSamples >> 8);
    frame.statistics = &obs; // contradictory producers
    pushNext();
    assert(!recv.temperature);
    frame.grid = nullptr;
    recv.refuse = true;
    frame.key.sequence++; frame.key.hostNs++;
    drop(frame);
    assert(!camera.id() && !recv.light && !recv.lease && recv.frames == 7);
    assert(camera.start(&probe, 1, request));
    camera.setAwake(false);
    assert(!camera.id() && !recv.light);
    camera.setAwake(true);
    camera.setConnected(false);
    assert(!camera.start(&probe, 1, request) && camera.lastId() == second + 1);
}

// Reuse one IFE across switches. Scatter complete 2x2 cells to the expected
// orientation so a stale plane, reversed V,U or mismatched pitch is observable.
static void switches() {
    Receiver recv;
    CameraPipeline camera({&recv, Receiver::operation, Receiver::accept});
    recv.stream = &camera;
    camera.setAwake(true);
    camera.setConnected(true);
    dcci::HudStats hud{};
    hud.stage = 9;
    hud.front_hi846 = 0x846; hud.front_s5k4h7 = -1;
    hud.rear_ov13b10 = 0x560d42; hud.rear_s5k3l6 = -1;
    IfeImage late{};
    std::vector<uint8_t> kept;
    const auto play = [&](bool rear, bool hardware, bool mirror, bool flipX, bool flipY) {
        const auto sensor = rear ? Sensor::Ov13b10 : Sensor::Hi846;
        const size_t w = rear ? 2104 : 1632, h = rear ? 1560 : 1224;
        const size_t pitch = w + 3, ys = w + 7, us = w + 13;
        const auto id = camera.startHud(hud, {rear ? Position::Rear : Position::Front,
                                              rear ? 3u : 0u, hardware, mirror});
        assert(id);
        std::vector<uint8_t> src((h + h / 2 - 1) * pitch + w);
        std::vector<uint8_t> y((h - 1) * ys + w, 0xac), uv((h / 2 - 1) * us + w, 0x35);
        auto expectedY = y, expectedUV = uv;
        const Nv12Buffer dst{w, h, {y.data(), ys, y.size()}, {uv.data(), us, uv.size()}};
        const Receiver::Handoff handoff{dst, expectedY, expectedUV};
        recv.expected = y.data();
        recv.handoff = &handoff;
        IfeImage f{{id, 0, 100, sensor}, true, IspDomain::Nv12Full601,
                   src.data(), src.size(), w, h, pitch, nullptr};
        recv.nested = &f;
        const auto count = recv.frames;
        if (late.mapping) {
            assert(camera.submit(late, &dst) == SessionSample::Drop);
            assert(recv.frames == count && y == expectedY && uv == expectedUV);
        }
        for (unsigned seq = 0; seq < 2; ++seq) {
            f.key.sequence = seq;
            f.key.hostNs = 100 + seq;
            uint32_t state = uint32_t(id * 17 + seq);
            for (auto &v : src) {
                state = 1664525u * state + 1013904223u;
                v = uint8_t(state >> 24);
            }
            auto shortUV = f;
            --shortUV.bytes;
            assert(camera.submit(shortUV, &dst) == SessionSample::Drop);
            assert(recv.frames == count + seq && y == expectedY && uv == expectedUV);
            for (size_t j = 0; j < h; ++j) for (size_t i = 0; i < w; ++i) {
                const size_t x = flipX ? w - 1 - i : i, row = flipY ? h - 1 - j : j;
                expectedY[row * ys + x] = src[j * pitch + i];
                if ((i | j) & 1) continue;
                const size_t from = (h + j / 2) * pitch + i;
                const size_t to = (row / 2) * us + (x / 2) * 2;
                expectedUV[to] = src[from];
                expectedUV[to + 1] = src[from + 1];
            }
            assert(camera.submit(f, &dst) == (seq ? SessionSample::Next : SessionSample::First));
            assert(recv.frames == count + seq + 1 && y == expectedY && uv == expectedUV);
        }
        if (rear && !hardware) {
            // A short destination closes this stream. Catch partial luma
            // writes even if the previous frame used the same destination.
            auto bad = dst;
            --bad.uv.bytes;
            ++f.key.sequence;
            ++f.key.hostNs;
            src[0] ^= 0xff;
            src[h * pitch] ^= 0xff;
            assert(camera.submit(f, &bad) == SessionSample::Drop);
            assert(!camera.id() && !recv.lease && !recv.light);
            assert(recv.frames == count + 2 && y == expectedY && uv == expectedUV);
        } else {
            assert(camera.stop(id));
        }
        recv.handoff = nullptr;
        recv.nested = nullptr;
        recv.expected = nullptr;
        if (!late.mapping) { kept.swap(src); late = f; }
    };
    play(false, false, true,  true,  false); // front mirror
    play(true,  true,  false, false, false); // rear already corrected
    play(false, true,  true,  false, true);  // 180 then mirror
    play(true,  false, false, true,  true);  // rear software rotation
    play(false, false, false, false, false); // must clear rear rotation
    play(false, true,  false, true,  true);  // same sensor, hardware now flipped
    assert(recv.frames == 12);
    std::puts("PASS IFE switches: 12 synchronous Y/UV handoffs, stale generations, short input/output UV");
}

int main() {
    switches();
    const uint8_t hi[] = {0x46, 8}, s4[] = {0x48, 0x7b}, ov[] = {0x56, 0x0d, 0x42}, s3[] = {0x30, 0xc6};
    exercise({2,1,0x20,0xf16,2,hi,0}, Sensor::Hi846, 0, false, false, false);
    exercise({2,1,0x2d,0,2,s4,0}, Sensor::S5k4h7, 2, false, false, true);
    exercise({1,0,0x36,0x300a,3,ov,0}, Sensor::Ov13b10, 5, true, false, false);
    exercise({1,0,0x10,0,2,s3,0}, Sensor::S5k3l6, 3, true, true, false);
    std::puts("PASS four camera variants, ownership, orientation, zero-copy, ISP, stale frames, revocation");
}
