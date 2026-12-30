// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef GKCAM_CAMERA_GRID_H
#define GKCAM_CAMERA_GRID_H

#include "CameraIspHistory.h"

namespace gkcam {

// SC8280XP ife17x-config.h (linux-patches/patches/camera/0019, 0029,
// 0039). The first format is an explicitly extracted active record span.
// Neither the recording format nor the applied parameters are self-describing.
enum class GridFormat : uint8_t { Unknown, AwbBgRecordsLE, StatsBuffer0039LE };
enum class GridPath : uint8_t { Unknown, Single, Dual };

struct GridConfig {
    GridFormat format;
    GridPath path;
    IspDomain domain;
    bool enabled;
    uint16_t width, height; // Bayer input, before output scaling
    uint16_t leftWidth;     // actual dual split, zero for single
    uint16_t columns, rows; // applied h_num, v_num
    uint16_t high[4];       // R, B, Gr, Gb
    uint32_t reserved;
};

struct GridLayout {
    uint32_t columns, leftColumns, rows;
    uint32_t leftSamples, rightSamples; // per Bayer channel per region
    uint32_t cells, bytes;
};

namespace grid_detail {

inline constexpr uint32_t recordBytes = 4 * 4 + 4 * 2;
inline constexpr uint32_t maxRecords = 160 * 90;
// 0029: BF header, 178 records of four u64. 0039: two 1024-bin
// u32 histograms aligned to 64. Only active AWB records are inspected.
inline constexpr uint32_t statsBytes =
    ((maxRecords * recordBytes + 8 + 178 * 32 + 63) & ~63u) + 2 * 1024 * 4;

inline uint32_t samples(uint32_t width, uint32_t columns, uint32_t halfHeight)
{
    // 0019/0024 ife_awb_bg_program: even sizes, 6..390 by 2..512.
    // Fail closed if minimum-sized regions would extend past the stripe.
    const uint32_t halfWidth = width / columns / 2;
    if (halfWidth < 3) return 0;
    return (halfWidth > 195 ? 195 : halfWidth) * halfHeight;
}

inline uint32_t read16(const uint8_t *p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8);
}

inline uint32_t read32(const uint8_t *p)
{
    return read16(p) | (read16(p + 2) << 16);
}

// No packed bitfields in ife17x_awb_bg_region. Inspect full integers.
// A smaller nonzero count can result from high-threshold rejection.
// With high == 16383 even a complete count can include a clipped pixel.
inline bool region(const uint8_t *p, const uint16_t *high, uint32_t expected, IspCell &out)
{
    uint32_t sums[4];
    bool usable = true;
    for (unsigned c = 0; c < 4; ++c) {
        sums[c] = read32(p + c * 4);
        const uint32_t n = read16(p + 16 + c * 2);
        if (!n || n > expected || sums[c] > n * high[c]) return false;
        if (n != expected || !sums[c] || (high[c] == 16383 && sums[c] >= 16383))
            usable = false;
    }
    out = {};
    if (usable) {
        // At most 195 * 256 samples/channel. Even both green sums plus
        // the rounding term fit uint32_t. Round once after combining.
        out.red = uint16_t((sums[0] + expected / 2) / expected);
        out.blue = uint16_t((sums[1] + expected / 2) / expected);
        out.green = uint16_t((sums[2] + sums[3] + expected) / (2 * expected));
        out.valid = out.red && out.green && out.blue;
    }
    return true;
}

} // namespace grid_detail

// Zero cells means unsupported, missing or inconsistent capture metadata.
// 0029 UAPI and gaokun-android/docs/dev/camera.md, section IV.3.
// Never derive a split from frame width or a grid from the buffer length.
[[nodiscard]] inline GridLayout cameraGridLayout(const GridConfig &g)
{
    using namespace grid_detail;
    if (!g.enabled || g.reserved || g.domain != IspDomain::LinearAfterBlsBeforeWb ||
        (g.format != GridFormat::AwbBgRecordsLE && g.format != GridFormat::StatsBuffer0039LE) ||
        !g.columns || g.columns > 160 || !g.rows || g.rows > 90 || g.height < 2u * g.rows)
        return {};
    for (const auto h : g.high)
        if (!h || h > 16383) return {};

    const bool dual = g.path == GridPath::Dual;
    if (dual) {
        if (g.width <= 3840 || !g.leftWidth || g.leftWidth > 3840 ||
            g.leftWidth >= g.width || g.width - g.leftWidth > 3840) return {};
    } else if (g.path != GridPath::Single || g.leftWidth || g.width > 3840) {
        return {};
    }

    const uint32_t cols = dual && g.columns == 1 ? 2 : g.columns;
    const uint32_t left = dual ? cols / 2 : cols;
    uint32_t halfHeight = g.height / g.rows / 2;
    if (halfHeight > 256) halfHeight = 256;
    const uint32_t a = samples(dual ? g.leftWidth : g.width, left, halfHeight);
    const uint32_t b = dual ? samples(g.width - g.leftWidth, cols - left, halfHeight) : 0;
    if (!a || (dual && !b)) return {};
    const uint32_t count = cols * g.rows;
    return {cols, left, g.rows, a, b, count,
            g.format == GridFormat::AwbBgRecordsLE ? count * recordBytes : statsBytes};
}

namespace grid_detail {

// Dual IFE stores whole stripes consecutively. Only callers requiring
// random access need to materialize them in row-major order.
template <typename Consume>
inline bool visit(const GridConfig &g, const GridLayout &l, const uint8_t *data,
                  size_t bytes, Consume consume)
{
    if (!l.cells || !data || bytes != l.bytes ||
        bytes > UINTPTR_MAX - reinterpret_cast<uintptr_t>(data)) return false;
    bool any = false;
    for (unsigned side = 0; side < 2; ++side) {
        const uint32_t first = side ? l.leftColumns : 0;
        const uint32_t end = side ? l.columns : l.leftColumns;
        const uint32_t expected = side ? l.rightSamples : l.leftSamples;
        for (uint32_t y = 0; y < l.rows; ++y) {
            for (uint32_t x = first; x < end; ++x) {
                IspCell cell{};
                if (!region(data, g.high, expected, cell)) return false;
                consume(y * l.columns + x, cell);
                any |= cell.valid;
                data += recordBytes;
            }
        }
    }
    return any;
}

} // namespace grid_detail

// Zero rejects the frame. Never consume or reuse output on failure.
[[nodiscard]] inline uint32_t decodeCameraGrid(GridConfig config, const uint8_t *data,
                                              size_t bytes, IspCell *cells, size_t capacity)
{
    const GridLayout l = cameraGridLayout(config);
    if (!l.cells || !data || !cells || bytes != l.bytes || capacity < l.cells) return 0;
    const uintptr_t src = reinterpret_cast<uintptr_t>(data);
    const uintptr_t dst = reinterpret_cast<uintptr_t>(cells);
    const size_t used = l.cells * sizeof(*cells);
    if (dst % alignof(IspCell) || used > UINTPTR_MAX - dst ||
        (dst >= src ? dst - src < bytes : src - dst < used)) return 0;
    if (grid_detail::visit(config, l, data, bytes,
            [cells](uint32_t i, IspCell cell) { cells[i] = cell; })) return l.cells;
    for (uint32_t j = 0; j < l.cells; ++j) cells[j] = {};
    return 0;
}

// Call exactly once per expected frame, including missing statistics.
// Capture metadata must travel with the buffer, independently of the
// scheduler's expected identity. Keep one serialized history per stream.
struct GridCapture {
    IspFrame frame;
    GridConfig config;
    const uint8_t *data;
    size_t bytes;
};

[[nodiscard]] inline IspPlan updateCameraGrid(IspHistory &history, IspFrame expected,
                                              const GridCapture *capture, IspCell *scratch = nullptr,
                                              size_t capacity = 0)
{
    if (!capture || capture->frame.sensor != expected.sensor ||
        capture->frame.generation != expected.generation ||
        capture->frame.sequence != expected.sequence)
        return history.update(expected, nullptr);

    IspStats stats{};
    if (scratch) {
        const auto count = decodeCameraGrid(capture->config, capture->data, capture->bytes,
                                            scratch, capacity);
        stats = selectIspNeutrals(expected.sensor, capture->config.domain, scratch, count);
    } else if (!capacity) {
        history_detail::Neutrals selected(expected.sensor);
        const auto &config = capture->config;
        if (grid_detail::visit(config, cameraGridLayout(config), capture->data, capture->bytes,
                [&](uint32_t, const IspCell &cell) { selected.add(cell); }))
            stats = selected.finish();
    }
    if (!stats.neutralCells) return history.update(expected, nullptr);
    const IspObservation obs{capture->frame.generation, capture->frame.sequence, stats};
    return history.update(expected, &obs);
}

} // namespace gkcam
#endif
