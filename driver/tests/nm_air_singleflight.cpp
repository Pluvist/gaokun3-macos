// SPDX-License-Identifier: BSD-2-Clause-Patent
// The builder extracts the actual cache and single-flight block from the
// staged ObjC++ driver and the native clone/free and cache path helpers.
// AIR keys, file contents, compiler work and device services are simulated.
#include "air_to_nir/air_cache_cabi.h"
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <unistd.h>

#define CHECK(x) do { if (!(x)) { \
    std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); \
    std::fflush(nullptr); std::_Exit(1); \
} } while (0)
#define AWAIT(event) CHECK((event).get_future().wait_for(std::chrono::seconds(5)) == std::future_status::ready)
using BOOL = bool;
constexpr bool YES = true, NO = false;
constexpr uint32_t chip = 0x06090000;
struct NmAirCompiler {};
#include "air_flight_helpers.inc"
#include "air_flight_types.inc"

struct Device {
#include "air_flight_fields.inc"
    struct { uint32_t chip_id = chip; } _devInfo;
    unsigned acquired = 0, released = 0, relief = 0;
    std::shared_ptr<NmAirCompiler> acquire() { ++acquired; return std::make_shared<NmAirCompiler>(); }
    void release(std::shared_ptr<NmAirCompiler>) { ++released; }
    void relieve() { ++relief; }
} device;

// Synthetic keys vary in both the first and last byte. Use byte count as a
// result tag so a wrong-key hit or lost waiter result cannot pass unnoticed.
using Key = std::array<uint8_t, 32>;
static Key keyOf(unsigned id) {
    Key key{};
    key.front() = uint8_t(id);
    key.back() = uint8_t(id >> 8);
    return key;
}
struct Entry { Key key; unsigned id; };
static std::unordered_map<std::string, Entry> disk;
static thread_local std::function<void()> afterMiss, beforePublish;
static thread_local std::promise<void> *enteringWait;
static void beforeAirWait(NMV2AirInFlightCompile &slot) {
    CHECK(enteringWait && !slot.done);
    enteringWait->set_value();
}
static unsigned reads, stores, compiles, mismatches, logChecks;
static std::atomic<unsigned> clones{};
static thread_local bool failNextClone;
static bool flat, cacheOnly, failStore, failCompile, corrupt, writable = true;
static std::shared_ptr<NMV2AirInFlightCompile> waiter;
static bool joinRetry;

static void fillShader(NmAirCompiledShader *out, unsigned id) {
    out->ir3_byte_count = id;
    out->ir3_bytes = static_cast<uint8_t *>(std::malloc(id));
    out->reflection.imm_words = static_cast<uint32_t *>(std::calloc(4, sizeof(uint32_t)));
    CHECK(out->ir3_bytes && out->reflection.imm_words);
    std::memset(out->ir3_bytes, 0xa5, id);
    out->reflection.imm_word_count = 4;
    out->reflection.imm_words[3] = id;
}
static void checkShader(const NmAirCompiledShader &shader, unsigned id) {
    CHECK(shader.ir3_byte_count == id && shader.ir3_bytes && shader.ir3_bytes[id - 1] == 0xa5);
    CHECK(shader.reflection.imm_word_count == 4 && shader.reflection.imm_words);
    CHECK(shader.reflection.imm_words[3] == id);
}
NmAirStatus nm_air_cache_compute_key(uint32_t c, const NmAirCompileRequest *req, NmAirCacheKey *key) {
    CHECK(c == chip);
    auto bytes = keyOf(req->local_size_override[0]);
    std::memcpy(key->bytes, bytes.data(), bytes.size());
    for (size_t i = 0; i < bytes.size(); ++i)
        std::snprintf(key->hex + 2 * i, 3, "%02x", unsigned(bytes[i]));
    return NM_AIR_OK;
}
static Key unpack(const NmAirCacheKey *key) {
    Key bytes;
    std::memcpy(bytes.data(), key->bytes, bytes.size());
    return bytes;
}
NmAirCacheStatus nm_air_cache_load_ex(const char *dir, uint32_t c, const NmAirCacheKey *key,
                                      int layout, NmAirCompiledShader *out) {
    CHECK(c == chip && layout == flat && !std::strcmp(dir, "writable"));
    ++reads;
    const Key bytes = unpack(key);
    if (joinRetry) {
        // Register a waiter just as the leader re-reads the published entry.
        std::lock_guard guard(device._airInFlightMu);
        waiter = device._airInFlight.at(bytes);
        ++waiter->waiters;
        joinRetry = false;
    }
    if (corrupt) return NM_AIR_CACHE_ERR_CORRUPT;
    auto it = disk.find(cache_entry_path(dir, *key, layout));
    if (it != disk.end()) {
        // Same file name need not mean the embedded 32-byte key matches.
        if (it->second.key != bytes) {
            ++mismatches;
            return NM_AIR_CACHE_ERR_MISMATCH;
        }
        fillShader(out, it->second.id);
        return NM_AIR_CACHE_HIT;
    }
    // A has observed ENOENT. Let B finish, including table removal, before A
    // resumes. No sleeps, timing assumptions, or concurrent access to mocks.
    if (afterMiss) std::exchange(afterMiss, {})();
    return NM_AIR_CACHE_MISS;
}
NmAirCacheStatus nm_air_cache_store_ex(const char *dir, const NmAirCacheKey *key,
                                       int layout, const NmAirCompiledShader *shader) {
    CHECK(layout == flat && !std::strcmp(dir, "writable"));
    {
        // The leader must still own this slot, but must not lock out joiners
        // during file I/O. A recursive lock here would trip the test timeout.
        std::lock_guard guard(device._airInFlightMu);
        CHECK(device._airInFlight.count(unpack(key)) == 1);
    }
    ++stores;
    if (beforePublish) beforePublish();
    if (failStore) return NM_AIR_CACHE_ERR_IO;
    disk[cache_entry_path(dir, *key, layout)] = {unpack(key), unsigned(shader->ir3_byte_count)};
    return NM_AIR_CACHE_STORED;
}
NmAirStatus nm_air_compile(NmAirCompiler *, const NmAirCompileRequest *req, NmAirCompiledShader *out) {
    ++compiles;
    if (failCompile) {
        if (beforePublish) beforePublish();
        out->error_detail_utf8 = strdup("mock IR3 failure");
        return NM_AIR_ERR_IR3_COMPILE_FAILED;
    }
    fillShader(out, req->local_size_override[0]);
    return NM_AIR_OK;
}
static NmAirStatus countedClone(const NmAirCompiledShader *src, NmAirCompiledShader *out) {
    ++clones;
    if (std::exchange(failNextClone, false)) return NM_AIR_ERR_OUT_OF_MEMORY;
    return nm_air_shader_clone(src, out);
}
NmAirCacheStatus nm_air_cache_load(const char *, uint32_t, const NmAirCacheKey *, NmAirCompiledShader *) {
    return NM_AIR_CACHE_MISS;
}
NmAirCacheStatus nm_air_cache_load_pack_ex(const char *, uint32_t, const NmAirCacheKey *, int, NmAirCompiledShader *) {
    return NM_AIR_CACHE_MISS;
}
static const char *nm_v2_air_cache_dir_ex(BOOL *layout) { *layout = flat; return writable ? "writable" : nullptr; }
static const char *nm_v2_system_air_cache_dir() { return nullptr; }
static const char *nm_v2_bundle_air_seed_cache_dir() { return nullptr; }
static const char *nm_v2_bundle_air_seed_pack_path(BOOL *) { return nullptr; }
static bool nm_v2_log_cache_enabled() { ++logChecks; return false; }

static NmAirStatus runRequest(unsigned id, uint32_t flags, NmAirCompiledShader &compiled) {
    Device *st = &device;
    NmAirCompileRequest req{};
    req.flags = flags;
    req.local_size_override[0] = id;
    NmAirStatus ast = NM_AIR_ERR_BACKEND_UNAVAILABLE;
#define os_log(...) ((void)0)
#define nm_v2_oslog_err(...) ((void)0)
#define nm_air_shader_clone countedClone
#define getenv(name) ((cacheOnly && !std::strcmp(name, "NATIVE_METAL_AIR_CACHE_ONLY")) ? "1" : nullptr)
#include "air_flight_body.inc"
#undef getenv
#undef nm_air_shader_clone
#undef nm_v2_oslog_err
#undef os_log
    return ast;
}

static void request(unsigned id, uint32_t flags = 0, NmAirStatus expected = NM_AIR_OK) {
    NmAirCompiledShader compiled{};
    const auto ast = runRequest(id, flags, compiled);
    CHECK(ast == expected);
    CHECK(compiled.ir3_byte_count == (expected == NM_AIR_OK ? id : 0u));
    if (ast == NM_AIR_OK) checkShader(compiled, id);
    if (waiter) {
        CHECK(waiter->result.ir3_bytes != compiled.ir3_bytes);
        CHECK(waiter->result.reflection.imm_words != compiled.reflection.imm_words);
        compiled.ir3_bytes[id - 1] = 0;
        compiled.reflection.imm_words[3] = 0;
    }
    nm_air_shader_free(&compiled);
    CHECK(device.acquired == device.released && device.acquired == compiles);
    CHECK(device._airInFlight.empty());
}

// Admit one reader at a time while the leader is in the mock store or
// failing compiler. Each reader must have released the real lock in cv.wait
// before the leader continues. Two simultaneous waiters exercise notify_all.
enum class Outcome { Stored, StoreError, CompileError, PublishError };
template<unsigned Count = 1>
static void testWaiter(unsigned id, Outcome outcome) {
    static_assert(Count == 1 || Count == 2);
    const auto r = reads, c = compiles, s = stores, n = clones.load(), l = logChecks, relief = device.relief;
    failStore = outcome == Outcome::StoreError;
    failCompile = outcome == Outcome::CompileError;
    const bool publishError = outcome == Outcome::PublishError;
    const auto leaderStatus = failCompile ? NM_AIR_ERR_IR3_COMPILE_FAILED : NM_AIR_OK;
    const auto waiterStatus = publishError ? NM_AIR_ERR_OUT_OF_MEMORY : leaderStatus;
    NmAirCompiledShader leader{};
    struct Peer {
        std::promise<void> start, entering, returned;
        NmAirStatus status = NM_AIR_ERR_BACKEND_UNAVAILABLE;
        NmAirCompiledShader shader{};
        std::thread thread;
    };
    std::array<Peer, Count> peers{};
    beforePublish = [&] {
        for (unsigned i = 0; i < Count; ++i) {
            peers[i].start.set_value();
            AWAIT(peers[i].entering);
            std::shared_ptr<NMV2AirInFlightCompile> slot;
            {
                std::lock_guard guard(device._airInFlightMu);
                slot = device._airInFlight.at(keyOf(id));
                CHECK(slot->waiters == i + 1);
            }
            std::lock_guard guard(slot->mu);
            CHECK(!slot->done);
        }
        // A failed publication clone leaves the leader's own compiled
        // shader and successfully written disk entry intact.
        failNextClone = publishError;
    };
    for (auto &peer : peers) {
        peer.thread = std::thread([id, p = &peer] {
            AWAIT(p->start);
            enteringWait = &p->entering;
            p->status = runRequest(id, 0, p->shader);
            p->returned.set_value();
        });
    }
    CHECK(runRequest(id, 0, leader) == leaderStatus);
    for (auto &peer : peers) {
        AWAIT(peer.returned);
        peer.thread.join();
    }
    beforePublish = {};
    for (const auto &peer : peers) {
        if (peer.status != waiterStatus)
            std::fprintf(stderr, "AIR id=%u flat=%d waiter status=%d expected=%d\n",
                         id, flat, int(peer.status), int(waiterStatus));
        CHECK(peer.status == waiterStatus);
    }
    CHECK(!failNextClone);
    CHECK(device._airInFlight.empty() && device.acquired == compiles && device.released == compiles);
    const unsigned compiled = failCompile ? 0 : 1;
    const unsigned expectedClones = compiled + (waiterStatus == NM_AIR_OK ? Count : 0);
    CHECK(reads == r + 1 + Count && compiles == c + 1 && stores == s + compiled);
    CHECK(clones == n + expectedClones && device.relief == relief + compiled);
    CHECK(logChecks == l + failStore);
    if (failCompile) {
        CHECK(!leader.ir3_bytes && leader.error_detail_utf8);
        CHECK(!std::strcmp(leader.error_detail_utf8, "mock IR3 failure"));
    } else {
        checkShader(leader, id);
    }
    // Compare live allocations before freeing either side, then verify each
    // result still works after destruction of all earlier results.
    for (unsigned i = 0; i < Count; ++i) {
        const auto &out = peers[i].shader;
        if (waiterStatus != NM_AIR_OK)
            CHECK(!out.ir3_bytes && !out.ir3_byte_count && !out.reflection.imm_words);
        if (failCompile) CHECK(out.error_detail_utf8);
        for (unsigned j = 0; j <= i; ++j) {
            const auto &prior = j == i ? leader : peers[j].shader;
            if (out.ir3_bytes) CHECK(out.ir3_bytes != prior.ir3_bytes);
            if (out.reflection.imm_words) CHECK(out.reflection.imm_words != prior.reflection.imm_words);
            if (out.error_detail_utf8) CHECK(out.error_detail_utf8 != prior.error_detail_utf8);
        }
    }
    nm_air_shader_free(&leader);
    for (auto &peer : peers) {
        if (failCompile) CHECK(!std::strcmp(peer.shader.error_detail_utf8, "mock IR3 failure"));
        if (waiterStatus == NM_AIR_OK) checkShader(peer.shader, id);
        nm_air_shader_free(&peer.shader);
    }
    const bool retry = failCompile || failStore;
    failCompile = failStore = false;
    request(id); // only a successful store can satisfy the next request
    CHECK(reads == r + 2 + Count && compiles == c + 1 + retry);
    CHECK(stores == s + compiled + retry);
}

// Equal first eight bytes collide in the epoch bucket, the in-flight hash
// and the flat filename. Both full keys must still own independent entries.
static void testOverlappingKeys(unsigned id) {
    const unsigned other = id + 256;
    const auto r = reads, c = compiles, s = stores, n = clones.load(), m = mismatches;
    std::promise<void> blocked, returned;
    beforePublish = [&] {
        blocked.set_value();
        AWAIT(returned); // the other store finishes first
    };
    std::thread second([&] {
        AWAIT(blocked);
        beforePublish = [&] {
            std::lock_guard guard(device._airInFlightMu);
            const auto &table = device._airInFlight;
            CHECK(table.size() == 2 && table.at(keyOf(id)) != table.at(keyOf(other)));
        };
        NmAirCompiledShader shader{};
        CHECK(runRequest(other, 0, shader) == NM_AIR_OK);
        checkShader(shader, other);
        nm_air_shader_free(&shader);
        returned.set_value();
    });
    request(id);
    second.join();
    beforePublish = {};
    CHECK(reads == r + 2 && compiles == c + 2 && stores == s + 2 && clones == n);
    request(id);
    CHECK(compiles == c + 2);
    request(other); // only flat naming lets the last writer replace its peer
    CHECK(reads == r + 4 && mismatches == m + flat);
    CHECK(compiles == c + 2 + flat && stores == s + 2 + flat);
}

// A snapshots the epoch and observes a miss. B completes on another
// thread, including removal, before A attempts to become the leader.
static void testLateMiss(unsigned id, unsigned other, bool storeError) {
    const auto r = reads, c = compiles, s = stores, m = mismatches, n = clones.load(), l = logChecks;
    std::promise<void> missed, published, returned;
    std::thread first([&] {
        afterMiss = [&] {
            missed.set_value();
            AWAIT(published);
        };
        request(id);
        returned.set_value();
    });
    AWAIT(missed);
    failStore = storeError;
    request(other);
    failStore = false;
    published.set_value();
    AWAIT(returned);
    first.join();
    const bool recheck = !storeError && keyOf(id).front() == keyOf(other).front();
    const unsigned cold = (storeError || id != other) ? 2 : 1;
    CHECK(reads == r + 2 + recheck && compiles == c + cold && stores == s + cold);
    CHECK(mismatches == m + (recheck && id != other && flat));
    CHECK(clones == n && logChecks == l + storeError);
    request(id);
    CHECK(reads == r + 3 + recheck && compiles == c + cold && stores == s + cold);
}

int main() {
    request(1);
    request(1);
    CHECK(reads == 2 && compiles == 1 && stores == 1 && device.relief == 1);
    for (unsigned id : {2u, 3u}) {
        flat = (id == 3);
        const auto r = reads, c = compiles, s = stores, relief = device.relief, n = clones.load();
        afterMiss = [id] { request(id); joinRetry = true; };
        request(id);
        std::printf("overlapping miss flat=%d: compiles=%u stores=%u reads=%u\n",
                    flat, compiles - c, stores - s, reads - r);
        std::fflush(stdout);
        CHECK(compiles == c + 1 && stores == s + 1 && reads == r + 3 && device.relief == relief + 1);
        CHECK(waiter && waiter->done && waiter->status == NM_AIR_OK && clones == n + 1);
        CHECK(waiter->result.ir3_byte_count == id);
        checkShader(waiter->result, id); // leader's buffers have already been freed
        waiter.reset();
    }
    // A misses, B stores A's key, C stores a different key with the same
    // 64-bit filename prefix. Only the flat layout replaces B's entry.
    for (unsigned id : {11u, 12u}) {
        flat = (id == 12);
        const auto r = reads, c = compiles, s = stores, m = mismatches;
        afterMiss = [id] { request(id); request(id + 256); };
        request(id);
        CHECK(reads == r + 4 && mismatches == m + (flat ? 2 : 0));
        CHECK(compiles == c + (flat ? 3 : 2) && stores - s == compiles - c);
        request(id);
        CHECK(reads == r + 5 && compiles == c + (flat ? 3 : 2) && stores - s == compiles - c);
        std::printf("same prefix flat=%d: mismatches=%u compiles=%u stores=%u warm hit OK\n",
                    flat, mismatches - m, compiles - c, stores - s);
    }
    // Other buckets need no extra read. A colliding bucket can trigger a full
    // key recheck but must never let a different shader satisfy the request.
    for (unsigned other : {5u, 0x106u}) {
        const auto r = reads, c = compiles;
        afterMiss = [other] { request(other); };
        request(other == 5 ? 4 : 6);
        CHECK(compiles == c + 2 && reads == r + (other == 5 ? 2 : 3));
    }
    auto r = reads, c = compiles, s = stores;
    afterMiss = [] { failStore = true; request(7); failStore = false; };
    request(7);
    CHECK(reads == r + 2 && compiles == c + 2 && stores == s + 2);
    CHECK(logChecks == 1); // the one failed store must still reach the upstream diagnostics
    r = reads; c = compiles;
    afterMiss = [] { request(8); corrupt = true; };
    request(8);
    corrupt = false;
    CHECK(reads == r + 3 && compiles == c + 2);
    c = compiles; s = stores;
    failCompile = true;
    request(9, 0, NM_AIR_ERR_IR3_COMPILE_FAILED);
    failCompile = false;
    request(9);
    CHECK(compiles == c + 2 && stores == s + 1);
    cacheOnly = true;
    request(9);
    request(10, 0, NM_AIR_ERR_BACKEND_UNAVAILABLE);
    cacheOnly = false;
    CHECK(compiles == c + 2 && stores == s + 1);
    r = reads; c = compiles;
    request(9, NM_AIR_FLAG_CAPTURE_NIR);
    writable = false;
    request(9);
    CHECK(reads == r && compiles == c + 2 && stores == s + 1);
    CHECK(logChecks == 1);
    std::puts("PASS: AIR single-flight, cache lifecycle and fallbacks");
    writable = true;
    for (unsigned base : {32u, 64u}) {
        flat = base == 64;
        testWaiter(base, Outcome::Stored);
        testWaiter(base + 1, Outcome::StoreError);
        testWaiter(base + 2, Outcome::CompileError);
        testLateMiss(base + 3, base + 3, false);
        testLateMiss(base + 4, base + 4, true);
        testLateMiss(base + 5, base + 5 + 256, false);
        testLateMiss(base + 6, base + 7, false);
        testOverlappingKeys(base + 8);
        std::printf("PASS: two-thread AIR flat=%d: waiter, store/compile errors, late misses and bucket collisions\n", flat);
        testWaiter<2>(base + 9, Outcome::Stored);
        testWaiter<2>(base + 10, Outcome::StoreError);
        testWaiter<2>(base + 11, Outcome::CompileError);
        testWaiter<2>(base + 12, Outcome::PublishError);
        std::printf("PASS: three-thread AIR flat=%d: both waiters, store/compile errors and publish clone failure\n", flat);
    }
}
