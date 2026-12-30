// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host-only differential tests. Link the actual pinned C implementations.
#include "GaokunFastRpc.h"
#include "X1ECdspCore.h"
#include "X1EFastRpcCore.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <thread>
#include <type_traits>

using namespace gkcdsp;
static_assert(sizeof(X1ECdspMsg) == kMessageBytes && sizeof(X1EFrpcMsg) == kMessageBytes);
static_assert(!std::is_copy_constructible<FastRpc>::value && !std::is_move_constructible<FastRpc>::value);
constexpr Application app{43, 0x1234, 11};
constexpr int32_t tid = 101;
static uint8_t ctrl[kControlLimit + 2], cd[kControlLimit + 2], fr[kControlLimit + 2];
static uint8_t source[kControlLimit], actual[kControlLimit], expectC[kControlLimit], expectF[kControlLimit];
static unsigned compared;

static uint64_t context(const FastRpc &rpc) {
    const auto m = rpc.message();
    assert(m.size == 40 && m.data);
    uint64_t ctx;
    std::memcpy(&ctx, m.data + 8, 8); // reference structs have little-endian host layout
    assert((ctx & 0xffff) == ((app.slot << 8) | 1) && (ctx >> 16));
    return ctx;
}

static void compare(const Method &m) {
    FastRpc rpc(app);
    Bytes in[kMaxBuffers]{};
    Buffer out[kMaxBuffers]{};
    X1ECdspPackArg ca[kMaxBuffers]{};
    X1EFrpcArg fa[kMaxBuffers]{};
    size_t input = 0, output = 0;
    for (size_t i = 0; i < m.inputs + m.outputs; ++i) {
        const auto n = m.lengths[i];
        ca[i].len = fa[i].len = uint32_t(n);
        if (i < m.inputs) {
            in[i] = {source + input, n};
            ca[i].ptr = fa[i].ptr = source + input;
            input += n;
        } else {
            out[i - m.inputs] = {actual + output, n};
            ca[i].ptr = expectC + output;
            fa[i].ptr = expectF + output;
            output += n;
        }
    }
    std::memset(ctrl, 0xcc, sizeof(ctrl));
    std::memset(cd, 0xcc, sizeof(cd));
    std::memset(fr, 0xcc, sizeof(fr));
    assert(rpc.begin(tid, m, m.inputs ? in : nullptr, m.inputs, {ctrl + 1, kControlLimit}) == Status::Ok);
    const auto id = context(rpc);
    const auto sc = x1e_cdsp_scalars(0, m.number, m.inputs, m.outputs, 0, 0);
    assert(sc == x1e_frpc_scalars(m.number, m.inputs, m.outputs));
    X1ECdspPackLayout cl{};
    X1EFrpcLayout fl{};
    X1ECdspMsg cm{};
    X1EFrpcMsg fm{};
    assert(!x1e_cdsp_pack_invoke(cd + 1, 0, kControlLimit, app.client, tid, id, app.module,
                                 sc, ca, &cl, &cm));
    assert(!x1e_frpc_pack_invoke(fr + 1, 0, kControlLimit, app.client, tid, id, app.module,
                                 sc, fa, &fl, &fm));
    assert(!std::memcmp(rpc.message().data, &cm, sizeof(cm)));
    assert(!std::memcmp(rpc.message().data, &fm, sizeof(fm)));
    assert(!std::memcmp(ctrl, cd, sizeof(ctrl)) && !std::memcmp(ctrl, fr, sizeof(ctrl)));
    assert(cl.pkt_size == fl.pkt_size && cl.aligned_size == fl.aligned_size);
    for (size_t i = m.inputs; i < m.inputs + m.outputs; ++i) {
        assert(cl.arg_off[i] == fl.arg_off[i]);
        for (size_t j = 0; j < m.lengths[i]; ++j) {
            const auto p = 1 + cl.arg_off[i] + j;
            ctrl[p] = cd[p] = fr[p] = uint8_t(19 * i + j + 1);
        }
    }
    x1e_cdsp_unpack_outputs(cd + 1, &cl, ca);
    x1e_frpc_unpack_outputs(fr + 1, &fl, fa);
    X1ECdspRsp wire{id, 0, 0}, cr{};
    X1EFrpcRsp rr{};
    const auto n = (++compared % 2) ? 12u : 16u;
    uint8_t unaligned[17];
    std::memcpy(unaligned + 1, &wire, sizeof(wire));
    assert(!x1e_cdsp_parse_rsp(unaligned + 1, n, &cr));
    assert(!x1e_frpc_parse_rsp(unaligned + 1, n, &rr));
    const auto result = rpc.finish({unaligned + 1, n}, m.outputs ? out : nullptr, m.outputs);
    assert(result.status == Status::Ok && !rpc.message().data);
    assert(cr.ctx == id && rr.ctx == id && cr.retval == result.retval && rr.retval == result.retval);
    assert(!std::memcmp(actual, expectC, output) && !std::memcmp(actual, expectF, output));
    assert(rpc.finish({unaligned + 1, n}, m.outputs ? out : nullptr, m.outputs).status == Status::Idle);
}

// With a nonzero synthetic base, both reference packers must differ from
// our image only in the three address fields. Normalize the oracles, never
// relocate or submit our image. This is not a Gaokun address assignment.
static void referenceBaseCheck() {
    constexpr uint64_t base = 0x12345000;
    constexpr Method m{2, 1, 2, {4096, 128, 4097}};
    FastRpc rpc(app);
    const Bytes in{source, 4096};
    assert(rpc.begin(tid, m, &in, 1, {ctrl, sizeof(ctrl)}) == Status::Ok);
    X1ECdspPackArg ca[3]{};
    X1EFrpcArg fa[3]{};
    ca[0].ptr = fa[0].ptr = source;
    for (size_t i = 0; i < 3; ++i) ca[i].len = fa[i].len = uint32_t(m.lengths[i]);
    X1ECdspPackLayout cl{};
    X1EFrpcLayout fl{};
    X1ECdspMsg cm{};
    X1EFrpcMsg fm{};
    const auto sc = x1e_frpc_scalars(2, 1, 2);
    assert(!x1e_cdsp_pack_invoke(cd, base, kControlLimit, app.client, tid, context(rpc),
                                 app.module, sc, ca, &cl, &cm));
    assert(!x1e_frpc_pack_invoke(fr, base, kControlLimit, app.client, tid, context(rpc),
                                 app.module, sc, fa, &fl, &fm));
    assert(cm.addr == base && fm.addr == base && cm.size == fm.size && cm.size == 12288);
    cm.addr = fm.addr = 0;
    assert(!std::memcmp(rpc.message().data, &cm, sizeof(cm)));
    assert(!std::memcmp(rpc.message().data, &fm, sizeof(fm)));
    for (uint8_t *image : {cd, fr}) {
        for (size_t i = 0; i < 3; ++i) {
            for (size_t offset : {16 * i, 24 * 3 + 16 * i}) {
                uint64_t v;
                std::memcpy(&v, image + offset, 8);
                assert(v >= base && v - base < cm.size);
                v -= base;
                std::memcpy(image + offset, &v, 8);
            }
        }
        assert(!std::memcmp(ctrl, image, cm.size));
    }
    const auto id = rpc.pendingId();
    assert(rpc.cancel(id) && rpc.resetAfterDrain(id));
}

static void differential() {
    for (size_t i = 0; i < sizeof(source); ++i) source[i] = uint8_t(i * 13 + 7);
    compare({0, 1, 1, {1, 1}});
    compare({31, 1, 0, {kControlLimit - 512}});
    compare({3, 0, 1, {kControlLimit - 512}});
    compare({7, 4, 4, {1, 127, 128, 129, 4095, 4096, 4097, 31}});
    compare({1, 1, 1, {3584, 4096}});
    for (size_t n : {1, 127, 128, 129, 3583, 3584, 3585, 4095, 4096, 4097, 65023, 65024}) {
        compare({5, 0, 1, {n}});
        compare({5, 1, 0, {n}});
    }
    uint32_t seed = 287888;
    for (uint32_t method = 0; method <= 31; ++method)
        for (size_t n = 1; n <= kMaxBuffers; ++n)
            for (size_t inputs = 0; inputs <= n; ++inputs) {
                Method m{method, inputs, n - inputs, {}};
                for (size_t i = 0; i < n; ++i) {
                    seed = seed * 1664525u + 1013904223u;
                    m.lengths[i] = 1 + (seed % 7000);
                }
                compare(m);
            }
}

// Both oracles allow empty calls and zero-size arguments. Keep these
// ambiguous forms out of the fixed, nonempty application profile.
static void emptyReferenceCheck() {
    for (uint32_t n : {0u, 1u}) {
        X1ECdspPackArg ca{};
        X1EFrpcArg fa{};
        X1ECdspPackLayout cl{};
        X1EFrpcLayout fl{};
        X1ECdspMsg cm{};
        X1EFrpcMsg fm{};
        const auto sc = x1e_frpc_scalars(2, 0, n);
        assert(!x1e_cdsp_pack_invoke(cd, 0, 4096, app.client, tid, 0x10b01, app.module,
                                     sc, n ? &ca : nullptr, &cl, &cm));
        assert(!x1e_frpc_pack_invoke(fr, 0, 4096, app.client, tid, 0x10b01, app.module,
                                     sc, n ? &fa : nullptr, &fl, &fm));
        assert(cm.size == 4096 && !std::memcmp(&cm, &fm, 40) && !std::memcmp(cd, fr, 4096));
        FastRpc rpc(app);
        assert(rpc.begin(tid, {2, 0, n, {}}, nullptr, 0, {ctrl, 4096}) == Status::Unsupported);
    }
}

static void negative() {
    const Method m{4, 1, 2, {3, 4, 2}};
    const Bytes in{source, 3};
    const Buffer control{ctrl, 4096};
    Buffer out[2]{{actual, 4}, {actual + 4, 2}};
    std::memset(ctrl, 0x55, sizeof(ctrl));
    for (auto a : {Application{1, app.module, 1}, Application{-1, app.module, 1},
                   Application{3, app.module, 0}, Application{3, app.module, 65}})
        assert(FastRpc(a).begin(tid, m, &in, 1, control) == Status::Unsupported);
    for (uint32_t h : {0u, 1u, 2u, 3u, 7u, 255u, UINT32_MAX})
        assert(FastRpc({3, h, 1}).begin(tid, m, &in, 1, control) == Status::Unsupported);
    FastRpc rpc(app);
    assert(rpc.begin(0, m, &in, 1, control) == Status::Unsupported);
    for (auto bad : {Method{32, 1, 0, {3}}, Method{2, 0, 0, {}}, Method{4, 1, 1, {3, 0}},
                     Method{4, SIZE_MAX, 2, {}}, Method{4, 1, SIZE_MAX, {}}})
        assert(rpc.begin(tid, bad, &in, 1, control) == Status::Unsupported);
    for (auto n : {SIZE_MAX, kControlLimit - 511})
        assert(rpc.begin(tid, {0, 0, 1, {n}}, nullptr, 0, control) == Status::NoSpace);
    assert(rpc.begin(tid, m, &in, 1, {ctrl, 4095}) == Status::NoSpace);
    assert(rpc.begin(tid, m, &in, 1, {nullptr, 4096}) == Status::InvalidBuffer);
    assert(rpc.begin(tid, m, nullptr, 1, control) == Status::InvalidBuffer);
    assert(rpc.begin(tid, m, &in, SIZE_MAX, control) == Status::InvalidBuffer);
    for (auto b : {Bytes{nullptr, 3}, Bytes{source, 2}, Bytes{ctrl + 4000, 3}})
        assert(rpc.begin(tid, m, &b, 1, control) == Status::InvalidBuffer);
    assert(!rpc.message().data && std::all_of(ctrl, ctrl + sizeof(ctrl), [](auto v){ return v == 0x55; }));

    auto start = [&] {
        assert(rpc.begin(tid, m, &in, 1, control) == Status::Ok);
        assert(rpc.begin(tid, m, &in, 1, control) == Status::Busy);
        return X1ECdspRsp{context(rpc), 0, 0};
    };
    auto finish = [&](const X1ECdspRsp &rsp, size_t n = 16) {
        return rpc.finish({reinterpret_cast<const uint8_t *>(&rsp), n}, out, 2);
    };
    auto old = start();
    assert(rpc.cancel(old.ctx));
    assert(finish(old).status == Status::Idle);
    assert(rpc.resetAfterDrain(old.ctx));
    auto r = start();
    assert(old.ctx != r.ctx && finish(old).status == Status::Mismatch);
    for (unsigned bit = 0; bit < 64; ++bit)
        assert(finish({r.ctx ^ (uint64_t(1) << bit), 0, 0}).status == Status::Mismatch);
    for (size_t n : {0u, 8u, 11u, 13u, 14u, 15u, 17u, 24u})
        assert(finish(r, n).status == Status::Malformed);
    assert(rpc.finish({nullptr, 12}, out, 2).status == Status::Malformed);
    assert(finish({r.ctx, 0, 1}).status == Status::Malformed);
    std::memset(actual, 0x99, 6);
    for (int32_t rc : {INT32_MIN, -71, 1, INT32_MAX}) {
        auto v = finish({r.ctx, rc, 0});
        assert(v.status == Status::RemoteError && v.retval == rc);
        assert(finish(r).status == Status::Idle);
        r = start();
    }
    // Check every descriptor, reserved field and padding byte independently.
    for (size_t i = 0; i < 512; ++i) {
        ctrl[i] ^= 1;
        assert(finish(r).status == Status::BadMetadata);
        r = start();
    }
    for (auto b : {Buffer{nullptr, 2}, Buffer{actual + 4, 1}, Buffer{actual + 3, 2},
                   Buffer{ctrl + 20, 2}, Buffer{reinterpret_cast<uint8_t *>(out), 2}}) {
        out[1] = b;
        assert(finish(r).status == Status::InvalidBuffer);
        r = start();
    }
    assert(rpc.finish({reinterpret_cast<const uint8_t *>(&r), 12}, nullptr, 2).status ==
           Status::InvalidBuffer);
    assert(std::all_of(actual, actual + 6, [](auto v){ return v == 0x99; }));
}

static void sequences() {
    detail::Sequence nearEnd(detail::kLastSequence - 1);
    assert(nearEnd.take() == detail::kLastSequence - 1);
    assert(nearEnd.take() == detail::kLastSequence);
    assert(!nearEnd.take() && !nearEnd.take());
    constexpr size_t workers = 8, iterations = 1024;
    static uint64_t ids[workers * iterations];
    std::thread threads[workers];
    for (size_t w = 0; w < workers; ++w)
        threads[w] = std::thread([w] {
            uint8_t c[4096];
            for (size_t i = 0; i < iterations; ++i) {
                FastRpc rpc({app.client, app.module, uint32_t(w + 1)});
                assert(rpc.begin(tid, {1, 0, 1, {8}}, nullptr, 0, {c, sizeof(c)}) == Status::Ok);
                uint64_t id;
                std::memcpy(&id, rpc.message().data + 8, sizeof(id));
                assert((id & 65535) == (((w + 1) << 8) | 1));
                ids[w * iterations + i] = id >> 16;
                assert(rpc.cancel(id) && rpc.resetAfterDrain(id));
            }
        });
    for (auto &t : threads) t.join();
    std::sort(ids, ids + workers * iterations);
    assert(ids[0] && std::adjacent_find(ids, ids + workers * iterations) == ids + workers * iterations);
}

int main() {
    differential();
    referenceBaseCheck();
    emptyReferenceCheck();
    negative();
    sequences();
    std::printf("PASS: %u dual-reference calls + nonzero base check, rejection/metadata, 8192 concurrent IDs, saturation\n", compared);
}
