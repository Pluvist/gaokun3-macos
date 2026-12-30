// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>

// COFF caps explicit alignment at 8192 bytes. Align the start at runtime
// and preserve the array type for sizeof and page-table inspection.
template <std::size_t Bytes>
auto &hostDmaTables() {
    static_assert(Bytes && Bytes % sizeof(std::uint64_t) == 0);
    constexpr std::size_t alignment = 16384;
    struct Pool { std::uint64_t words[Bytes / sizeof(std::uint64_t)]; };
    static unsigned char storage[sizeof(Pool) + alignment - 1];
    void *p = storage;
    std::size_t available = sizeof(storage);
    static auto *pool = ::new (std::align(alignment, sizeof(Pool), p, available)) Pool{};
    assert(reinterpret_cast<std::uintptr_t>(pool->words) % alignment == 0);
    return pool->words;
}
