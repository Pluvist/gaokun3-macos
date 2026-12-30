// SPDX-License-Identifier: BSD-2-Clause-Patent
// Independent of the reference libraries and the codec's internal helpers.
#include "GaokunFastRpc.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <new>

using namespace gkcdsp;
bool codecExample(uint8_t (&page)[4096]);
constexpr Application app{42, 0x1234, 64};
constexpr Method readOne{31, 0, 1, {1}};

struct Reply {
    uint8_t bytes[16]{};
    explicit Reply(uint64_t id) {
        for (unsigned i = 0; i < 8; ++i) bytes[i] = uint8_t(id >> (8 * i));
    }
    Bytes view(size_t length = 12) const { return {bytes, length}; }
};

static void goldenAndDrain() {
    FastRpc rpc(app);
    auto *storage = new uint8_t[4098];
    std::memset(storage, 0xa5, 4098);
    const Buffer page{storage + 1, 4096};
    assert(rpc.begin(7, readOne, nullptr, 0, page) == Status::Ok);
    constexpr uint8_t request[40] = {
        42,0,0,0, 7,0,0,0, 1,64,1,0,0,0,0,0, 0x34,0x12,0,0, 0,1,0,31,
        0,0,0,0,0,0,0,0, 0,16,0,0,0,0,0,0
    };
    assert(rpc.message().size == 40 && !std::memcmp(rpc.message().data, request, 40));
    for (size_t i = 0; i < 4096; ++i) {
        const unsigned want = i == 1 ? 2 : i == 8 || i == 16 ? 1 : i == 33 ? 16 : 0;
        assert(page.data[i] == want);
    }
    assert(storage[0] == 0xa5 && storage[4097] == 0xa5);
    const auto old = rpc.pendingId();
    Reply reply(old);
    uint8_t result = 0x77;
    const Buffer out{&result, 1};
    assert(!rpc.resetAfterDrain(old) && !rpc.cancel(0) && !rpc.cancel(old + 1));
    assert(rpc.cancel(old) && !rpc.cancel(old));
    assert(!rpc.pendingId() && !rpc.message().data);
    page.data[512] = 0xaa; // simulated late writer still holds this page
    assert(rpc.finish(reply.view(), &out, 1).status == Status::Idle && result == 0x77);
    assert(!rpc.resetAfterDrain(0) && !rpc.resetAfterDrain(old + 1));
    assert(rpc.begin(7, readOne, nullptr, 0, page) == Status::Busy && page.data[512] == 0xaa);
    assert(rpc.resetAfterDrain(old) && !rpc.resetAfterDrain(old));
    delete[] storage; // no subsequent operation may read this retired page
    assert(rpc.finish(reply.view(), &out, 1).status == Status::Idle);

    auto *fresh = new uint8_t[4096];
    assert(rpc.begin(7, readOne, nullptr, 0, {fresh, 4096}) == Status::Ok);
    const auto now = rpc.pendingId();
    assert(now != old && !rpc.cancel(old) && !rpc.resetAfterDrain(old));
    assert(rpc.finish(reply.view(), &out, 1).status == Status::Mismatch);
    assert(result == 0x77 && rpc.pendingId() == now);
    Reply current(now);
    fresh[512] = 0x19;
    assert(rpc.finish(current.view(16), &out, 1).status == Status::Ok && result == 0x19);
    delete[] fresh;
    result = 0x88;
    assert(rpc.finish(current.view(), &out, 1).status == Status::Idle && result == 0x88);
    assert(!rpc.cancel(now) && !rpc.resetAfterDrain(now));
}

static void boundaries() {
    FastRpc rpc(app);
    uint8_t page[8194];
    std::memset(page, 0xad, sizeof(page));
    const Buffer control{page + 1, 8192};
    const Method m{0, 0, 4, {127, 128, 129, 3072}};
    constexpr size_t insufficient[] = {1, 4095, 4096, 8191};
    for (size_t n : insufficient)
        assert(rpc.begin(1, m, nullptr, 0, {control.data, n}) == Status::NoSpace);
    assert(rpc.begin(1, {0, 0, 1, {SIZE_MAX}}, nullptr, 0, control) == Status::NoSpace);
    assert(rpc.begin(1, {0, 0, 1, {65025}}, nullptr, 0, control) == Status::NoSpace);
    assert(rpc.begin(1, {0, 0, 2, {65024, 1}}, nullptr, 0, control) == Status::NoSpace);
    assert(rpc.begin(1, {0, 0, 1, {0}}, nullptr, 0, control) == Status::Unsupported);
    assert(rpc.begin(1, {0, 0, 0, {}}, nullptr, 0, control) == Status::Unsupported);
    for (auto v : page) assert(v == 0xad);
    assert(rpc.begin(1, m, nullptr, 0, control) == Status::Ok);
    constexpr size_t off[] = {640, 768, 896, 1152};
    for (size_t i = 0; i < 4; ++i) {
        uint64_t start, length, span;
        std::memcpy(&start, control.data + 16 * i, 8);
        std::memcpy(&length, control.data + 16 * i + 8, 8);
        std::memcpy(&span, control.data + 96 + 16 * i + 8, 8);
        assert(start == off[i] && !(start % 128) && length == m.lengths[i]);
        assert(span == (i == 3 ? 8192 : 4096));
    }
    assert(page[0] == 0xad && page[8193] == 0xad);
    Reply reply(rpc.pendingId());
    assert(rpc.finish(reply.view(), nullptr, SIZE_MAX).status == Status::InvalidBuffer);
    assert(rpc.finish(reply.view(), nullptr, 0).status == Status::Idle);
}

static void recycledImage() {
    FastRpc rpc(app);
    uint8_t storage[8194], source[129];
    std::memset(storage, 0xa5, sizeof(storage));
    for (size_t i = 0; i < sizeof(source); ++i) source[i] = uint8_t(i + 1);
    const Buffer page{storage + 1, 8192};
    constexpr Method m{1, 4, 1, {1, 127, 128, 129, 4096}};
    constexpr size_t offsets[] = {640, 768, 896, 1024};
    const Bytes in[] = {{source,1}, {source,127}, {source,128}, {source,129}};
    assert(rpc.begin(7, m, in, 4, page) == Status::Ok);
    // Independent literal layout. Every byte after the five descriptors
    // must be fresh input or zero, including inter-argument alignment gaps.
    for (size_t i = 200; i < page.size; ++i) {
        uint8_t expected = 0;
        for (size_t j = 0; j < 4; ++j)
            if (i >= offsets[j] && i - offsets[j] < in[j].size)
                expected = source[i - offsets[j]];
        assert(page.data[i] == expected);
    }
    assert(storage[0] == 0xa5 && storage[8193] == 0xa5);
    const auto id = rpc.pendingId();
    assert(rpc.cancel(id) && rpc.resetAfterDrain(id));
    // No outputs and no tail after the final input. Leave the next page alone.
    uint8_t full[3584];
    std::memset(full, 0x39, sizeof(full));
    const Bytes input{full, sizeof(full)};
    page.data[4096] = 0x77;
    assert(rpc.begin(7, {1,1,0,{3584}}, &input, 1, page) == Status::Ok);
    assert(!std::memcmp(page.data + 512, full, sizeof(full)) && page.data[4096] == 0x77);
    assert(rpc.finish(Reply(rpc.pendingId()).view(), nullptr, 0).status == Status::Ok);
}

static void disjointStorage() {
    FastRpc rpc(app);
    alignas(Buffer) uint8_t page[4096];
    uint8_t result = 0xaa;
    Buffer out{&result, 1};
    auto start = [&] {
        assert(rpc.begin(1, readOne, nullptr, 0, {page, 4096}) == Status::Ok);
        return Reply(rpc.pendingId());
    };
    auto r = start();
    std::memcpy(page + 1024, r.bytes, 12);
    assert(rpc.finish({page + 1024, 12}, &out, 1).status == Status::Malformed);
    assert(rpc.finish({rpc.message().data + 8, 12}, &out, 1).status == Status::Malformed);
    const auto *embedded = new (page + 2048) Buffer{&result, 1};
    assert(rpc.finish(r.view(), embedded, 1).status == Status::InvalidBuffer);
    assert(result == 0xaa && !rpc.pendingId());
    r = start();
    Buffer alias{r.bytes, 1};
    assert(rpc.finish(r.view(), &alias, 1).status == Status::InvalidBuffer);
    r = start();
    page[8] ^= 2;
    assert(rpc.finish(r.view(), &out, 1).status == Status::BadMetadata);
    assert(rpc.finish(r.view(), &out, 1).status == Status::Idle && result == 0xaa);
    r = start();
    r.bytes[11] = 0x80;
    auto rc = rpc.finish(r.view(), &out, 1);
    assert(rc.status == Status::RemoteError && rc.retval == INT32_MIN);
    assert(rpc.finish(r.view(), &out, 1).status == Status::Idle && result == 0xaa);
}

static void snapshotLifetime() {
    FastRpc rpc(app);
    uint8_t page[4096];
    auto *input = new uint8_t[3]{0x12, 0x34, 0x56};
    auto *in = new Bytes{input, 3};
    auto *signature = new Method{4, 1, 1, {3, 1}};
    assert(rpc.begin(7, *signature, in, 1, {page, sizeof(page)}) == Status::Ok);
    delete signature;
    delete in;
    delete[] input;
    assert(page[512] == 0x12 && page[513] == 0x34 && page[514] == 0x56);
    Reply reply(rpc.pendingId());
    uint8_t value = 0;
    const Buffer out{&value, 1};
    for (size_t len = 0; len <= 17; ++len) {
        if (len == 12 || len == 16) continue;
        assert(rpc.finish(reply.view(len), &out, 1).status == Status::Malformed);
    }
    page[640] = 0xc3;
    assert(rpc.finish(reply.view(), &out, 1).status == Status::Ok && value == 0xc3);
}

static void generationRollover() {
    uint8_t page[4096];
    uint64_t first = 0;
    for (unsigned i = 0; i <= 65536; ++i) {
        FastRpc rpc(app);
        assert(rpc.begin(7, readOne, nullptr, 0, {page, 4096}) == Status::Ok);
        const auto id = rpc.pendingId();
        if (!i) first = id;
        if (i == 65536) {
            assert(id - first == (uint64_t(1) << 32) && uint32_t(id) == uint32_t(first));
            assert(rpc.finish(Reply(first).view(), nullptr, 0).status == Status::Mismatch);
            assert(!rpc.cancel(first) && rpc.pendingId() == id);
        }
        assert(rpc.cancel(id) && rpc.resetAfterDrain(id));
    }
}

extern "C" int main() {
    goldenAndDrain();
    boundaries();
    recycledImage();
    disjointStorage();
    snapshotLifetime();
    generationRollover();
    uint8_t page[4096];
    assert(codecExample(page));
    std::puts("PASS: literal SMQ, standalone negatives, cancel/drain, duplicate callbacks, 65537 generations, example");
    return 0;
}
