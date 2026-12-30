// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "Camera/CameraPipeline.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <vector>

using namespace gkcam;
using Byte = uint8_t;
using Bytes = std::vector<Byte>;

namespace {
struct Planes {
    size_t w, h;
    Bytes y, uv;
    Nv12Buffer buffer;
    Planes(size_t width, size_t height)
        : w(width), h(height), y((w + 7) * h, 73), uv((w + 19) * h / 2, 73),
          buffer{w, h, {y.data(), w + 7, y.size()}, {uv.data(), w + 19, uv.size()}} {}
    Nv12View view() const {
        return {w, h, {y.data(), w + 7, y.size()}, {uv.data(), w + 19, uv.size()}};
    }
};

struct Backend {
    CameraPipeline camera{{this, call, deliver, arm}};
    bool allowed = true, lit = false, owned = false, draining = false;
    bool reject = false, badProfile = false, badGeneration = false;
    unsigned armed = 0, delivered = 0, stopped = 0;
    uint64_t sequence = 0, mark = 100;
    slots::Access access{};
    RawPublication publication{};
    slots::Receipt receipt{};
    IspPlan applied{};
    Bytes bytes;
    const Nv12Buffer *target = nullptr;

    static bool call(void *ctx, const SessionRoute &, const Mode &, SessionOp op) {
        auto &b = *static_cast<Backend *>(ctx);
        switch (op) {
        case SessionOp::Allowed: return b.allowed;
        case SessionOp::Claim: assert(!b.owned); return b.owned = true;
        case SessionOp::Owned: return b.owned;
        case SessionOp::LedOn: b.lit = true; return true;
        case SessionOp::LedLit: return b.lit;
        case SessionOp::PowerOn: return b.lit && b.owned;
        case SessionOp::Start: assert(false); return false;
        case SessionOp::Stop: ++b.stopped; return true;
        case SessionOp::Drain: return !b.draining;
        case SessionOp::PowerOff: return true;
        case SessionOp::LedOff: b.lit = false; return true;
        case SessionOp::Release: assert(!b.lit); b.owned = false; return true;
        case SessionOp::None: return false;
        }
        return false;
    }

    static bool arm(void *ctx, const SessionRoute &route, const Mode &mode, RawBoundary &out) {
        auto &b = *static_cast<Backend *>(ctx);
        assert(b.owned && b.allowed && b.lit);
        ++b.armed;
        assert(mode.width == (route.camera ? 2104 : 1632) && mode.height == (route.camera ? 1560 : 1224));
        b.access = {route.id, route.id + 13, unsigned(route.camera + 1), true, true, true};
        out = {b.access, b.sequence, b.mark, b.badProfile ? RawPacking::Unknown : RawPacking::Csi2Raw10};
        if (b.badGeneration) ++out.access.generation;
        return true;
    }

    static bool deliver(void *ctx, const SessionRoute &route, const CameraOutput &out) {
        auto &b = *static_cast<Backend *>(ctx);
        assert(b.lit && b.owned && b.allowed);
        assert(out.key.generation == route.id && out.key.sequence == b.sequence &&
               out.key.hostNs == b.mark - 2 && out.key.sensor == route.module);
        assert(out.image.y.data == b.target->y.data && out.image.uv.data == b.target->uv.data);
        assert(!out.next.kelvin);
        assert(b.camera.submitRaw(b.publication, *b.target) == SessionSample::Drop);
        if (b.reject) return false;
        b.applied = out.applied;
        ++b.delivered;
        return true;
    }

    void frame(unsigned slot, bool clipped = false) {
        const bool rear = access.camera == 2;
        const auto sensor = rear ? Sensor::Ov13b10 : Sensor::Hi846;
        const auto &profile = isp_detail::profiles[unsigned(sensor) - 1];
        const auto &illum = profile.gains[3];
        unsigned w = rear ? 2104 : 1632, h = rear ? 1560 : 1224;
        unsigned line = w / 4 * 5, stride = (line + 15) & ~15u;
        mark += 100;
        slots::Control c{slots::kMagic, slots::kVersion, 3, access.camera, access.camera,
                         w, h, line, stride, stride * h, rear, rear, 0,
                         ++sequence, mark - 2, slot, 0, 0, 0, 0, 0, 0, 0};
        bytes.assign(c.frameBytes, 0xcd);
        // Independently pack a neutral chart, varying both axes to expose
        // orientation errors. The two models have opposite red/blue rows.
        for (unsigned j = 0; j < h; ++j) for (unsigned i = 0; i < w; i += 4) {
            auto *p = bytes.data() + j * stride + i / 4 * 5;
            p[4] = 0;
            for (unsigned s = 0; s < 4; ++s) {
                unsigned g = 200 + i / 16 + j / 8;
                bool green = (j & 1) == (s & 1);
                const unsigned gain = (bool(j & 1) != rear) ? illum.red : illum.blue;
                unsigned v = clipped ? 1023 : (profile.black14 >> 4) +
                    (green ? g : (g * 10000 + gain / 2) / gain);
                assert(v <= 1023);
                p[s] = Byte(v >> 2);
                p[4] |= Byte((v & 3) << (2 * s));
            }
        }
        slots::RawCopy copy{bytes.data(), bytes.size()};
        receipt = {access.generation, access.lease, c, copy, true, true, true, true};
        publication = {{access, mark - 1, c}, {access, mark, c}, copy, &receipt};
    }

    void exercise(bool rear, const dcci::HudStats &hud) {
        auto pos = rear ? Position::Rear : Position::Front;
        auto id = camera.startRawHud(hud, pos);
        assert(id && !camera.startRawHud(hud));
        frame(0);
        const auto &c = publication.before.page;
        Planes dst(c.width, c.height), upright(c.width, c.height), expected(c.width, c.height);
        target = &dst.buffer;
        const auto submit = [&]() { return camera.submitRaw(publication, dst.buffer); };
        const auto drop = [&]() { assert(submit() == SessionSample::Drop && camera.id() == id); };
        const unsigned base = delivered;
        receipt.dmaComplete = false;
        drop();
        receipt.dmaComplete = true;
        receipt.heldThroughCopy = false;
        drop();
        receipt.heldThroughCopy = true;
        publication.receipt = nullptr;
        drop();
        publication.receipt = &receipt;
        ++publication.after.page.frameSeq;
        drop();
        --publication.after.page.frameSeq;
        receipt.destination.data++;
        drop();
        receipt.destination.data--;
        assert(delivered == base && dst.y == upright.y && dst.uv == upright.uv);
        assert(submit() == SessionSample::First);
        assert(delivered == base + 1);
        const auto sensor = rear ? Sensor::Ov13b10 : Sensor::Hi846;
        const auto refK = isp_detail::profiles[unsigned(sensor) - 1].gains[3].kelvin;
        assert(applied.kelvin + 30 >= refK && applied.kelvin <= refK + 30);
        Raw10View src{sensor, RawPacking::Csi2Raw10, rear, bytes.data(), bytes.size(),
                      c.width, c.height, c.lineBytes, c.stride, c.frameBytes};
        assert(renderRaw10(src, upright.buffer, &applied));
        Nv12View view{};
        assert(nv12Orient(upright.view(), rear ? 180 : 0, false, &expected.buffer, view));
        assert(expected.y == dst.y && expected.uv == dst.uv);
        drop();
        frame(0); // second frame must use slot 1
        drop();
        frame(0, true);
        assert(submit() == SessionSample::Next && !applied.kelvin && delivered == base + 2);
        frame(1);
        receipt.interlocked = false;
        draining = true;
        drop();
        assert(lit && owned && !camera.startRawHud(hud));
        draining = false;
        assert(camera.stop(id) && !lit && !owned && !camera.id());
        std::printf("RAW pipeline %s, neutral chart %u K, both planes and padding verified\n",
                    rear ? "OV13B10" : "HI846", refK);
    }
};
} // namespace
