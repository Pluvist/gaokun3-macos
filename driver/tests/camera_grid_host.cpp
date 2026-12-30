// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/CameraGrid.h"
#include <assert.h>
#include <initializer_list>
#include <stdio.h>
#include <string.h>

using namespace gkcam;

static GridConfig single()
{
    return {GridFormat::AwbBgRecordsLE, GridPath::Single,
            IspDomain::LinearAfterBlsBeforeWb, true, 26, 5, 0, 2, 1,
            {16000, 16001, 16002, 16003}, 0};
}

static void put16(uint8_t *p, unsigned value)
{
    p[0] = uint8_t(value);
    p[1] = uint8_t(value >> 8);
}

static void put32(uint8_t *p, unsigned value)
{
    put16(p, value);
    put16(p + 2, value >> 16);
}

static void writeRegion(uint8_t *p, unsigned n, unsigned r, unsigned b, unsigned gr, unsigned gb)
{
    const unsigned channels[] = {r, b, gr, gb};
    for (unsigned c = 0; c != 4; ++c) {
        put32(p + 4 * c, channels[c] * n);
        put16(p + 16 + 2 * c, n);
    }
}

static void boundaries()
{
    const auto cfg = single();
    const auto l = cameraGridLayout(cfg);
    assert(l.cells == 2 && l.bytes == 48 && l.leftSamples == 12 && !l.rightSamples);
    GridConfig g = cfg;
    auto reject = [&]() {
        assert(!cameraGridLayout(g).cells);
        g = cfg;
    };
    g.enabled = false; reject();
    g.reserved = 1; reject();
    g.format = GridFormat::Unknown; reject();
    g.format = GridFormat(255); reject();
    g.domain = IspDomain::Unknown; reject();
    g.domain = IspDomain::Nv12Full601; reject();
    g.path = GridPath::Unknown; reject();
    g.path = GridPath(255); reject();
    g.path = GridPath::Dual; g.leftWidth = 12; reject();
    g.leftWidth = 12; reject();
    g.columns = 0; reject();
    g.columns = 161; reject();
    g.rows = 0; reject();
    g.rows = 91; reject();
    g.width = 11; reject();
    g.width = 3841; reject();
    g.height = 1; reject();
    g.high[3] = 0; reject();
    g.high[1] = 16384; reject();
    g.path = GridPath::Dual; g.width = 4208; reject();
    g.path = GridPath::Dual; g.width = 4208; g.leftWidth = 3841; reject();
    g.path = GridPath::Dual; g.width = 4208; g.leftWidth = 300; reject();
    g.path = GridPath::Dual; g.width = 3841; g.leftWidth = 3840; reject();
    g.width = 3840; g.height = 3120; g.columns = 1;
    assert(cameraGridLayout(g).leftSamples == 49920);
    g.width = 6; g.height = 2;
    assert(cameraGridLayout(g).leftSamples == 3);
}

static void records()
{
    uint8_t raw[49]{};
    uint8_t *p = raw + 1; // Intentionally unaligned, exactly 48 readable bytes.
    const auto cfg = single();
    IspCell cells[3]{{}, {}, {1, 2, 3, true}};
    writeRegion(p, 12, 6000, 10000, 4800, 4801);
    writeRegion(p + 24, 12, 12, 24, 36, 48);
    put32(p, 72006);
    put32(p + 4, 120005);
    put32(p + 8, 57605);
    put32(p + 12, 57606);
    for (size_t i = 0; i < 48; ++i) assert(!decodeCameraGrid(cfg, p, i, cells, 2));
    assert(!decodeCameraGrid(cfg, p, 49, cells, 2));
    assert(!decodeCameraGrid(cfg, p, SIZE_MAX, cells, SIZE_MAX));
    assert(!decodeCameraGrid(cfg, nullptr, 48, cells, 2));
    assert(!decodeCameraGrid(cfg, p, 48, nullptr, 2));
    assert(!decodeCameraGrid(cfg, p, 48, cells, 1));
    alignas(IspCell) uint8_t shared[64]{};
    assert(!decodeCameraGrid(cfg, shared, 48, reinterpret_cast<IspCell *>(shared + 8), 2));
    assert(!decodeCameraGrid(cfg, shared + 8, 48, reinterpret_cast<IspCell *>(shared), 2));
    assert(decodeCameraGrid(cfg, p, 48, cells, 2) == 2);
    assert(cells[0].valid && cells[0].red == 6001 && cells[0].blue == 10000);
    assert(cells[0].green == 4800); // 11/24 rounds down after merging.
    assert(cells[1].valid && cells[1].green == 42 && cells[2].red == 1);
    put32(p + 8, 57606);
    assert(decodeCameraGrid(cfg, p, 48, cells, 2) == 2 && cells[0].green == 4801);

    uint8_t *q = p + 24;
    for (unsigned c = 0; c < 4; ++c) {
        for (unsigned bad : {0u, 13u, 65535u}) {
            writeRegion(q, 12, 1, 1, 1, 1);
            put16(q + 16 + 2 * c, bad);
            assert(!decodeCameraGrid(cfg, p, 48, cells, 2));
            assert(!cells[0].valid && !cells[1].valid && cells[2].valid);
        }
        writeRegion(q, 12, 1, 1, 1, 1);
        put32(q + 4 * c, cfg.high[c] * 12u + 1);
        assert(!decodeCameraGrid(cfg, p, 48, cells, 2));
        put32(q + 4 * c, 0x80000001u);
        assert(!decodeCameraGrid(cfg, p, 48, cells, 2));
        put32(q + 4 * c, 0);
        assert(decodeCameraGrid(cfg, p, 48, cells, 2) == 2 && !cells[1].valid);
        put32(q + 4 * c, 11);
        put16(q + 16 + 2 * c, 11);
        assert(decodeCameraGrid(cfg, p, 48, cells, 2) == 2 && !cells[1].valid);
    }
    GridConfig g = cfg;
    g.high[0] = 16383;
    writeRegion(q, 12, 3000, 2000, 2500, 2500);
    assert(!decodeCameraGrid(g, p, 48, cells, 2)); // Both could include a clipped red.
    put32(q, 16382);
    assert(decodeCameraGrid(g, p, 48, cells, 2) == 2);
    assert(!cells[0].valid && cells[1].valid);
    put32(q, 16383);
    assert(!decodeCameraGrid(g, p, 48, cells, 2));
}

static void stripes()
{
    auto g = single();
    g.path = GridPath::Dual;
    g.width = 4208; g.height = 38; g.leftWidth = 2080;
    g.columns = 11; g.rows = 2;
    auto l = cameraGridLayout(g);
    assert(l.cells == 22 && l.leftColumns == 5 && l.columns == 11);
    assert(l.leftSamples == 195 * 9 && l.rightSamples == 177 * 9);
    uint8_t raw[22 * 24]{};
    IspCell cells[22]{};
    for (unsigned j = 0; j < 22; ++j)
        writeRegion(raw + 24 * j, j < 10 ? 1755 : 1593, 100 + j, 200, 500, 502);
    assert(decodeCameraGrid(g, raw, sizeof raw, cells, 22) == 22);
    for (unsigned y = 0; y < 2; ++y)
        for (unsigned x = 0; x < 11; ++x)
            assert(cells[y * 11 + x].red == 100 + (x < 5 ? 5 * y + x : 10 + 6 * y + x - 5));
    put16(raw + 24 * 10 + 16, 1594);
    assert(!decodeCameraGrid(g, raw, sizeof raw, cells, 22));
    g.columns = 1;
    l = cameraGridLayout(g);
    assert(l.cells == 4 && l.columns == 2 && l.leftColumns == 1 && l.bytes == 96);
    assert(!decodeCameraGrid(g, raw, 48, cells, 22));
    assert(decodeCameraGrid(g, raw, 96, cells, 22) == 4);
    assert(cells[0].red == 100 && cells[1].red == 102 && cells[2].red == 101 && cells[3].red == 103);
}

static void fullBuffer()
{
    static uint8_t raw[359552];
    static IspCell cells[14400];
    auto g = single();
    g.format = GridFormat::StatsBuffer0039LE;
    g.columns = 160; g.rows = 90; g.width = 960; g.height = 180;
    memset(raw, 0xff, sizeof raw);
    for (unsigned j = 0; j < 14400; ++j)
        writeRegion(raw + 24 * j, 3, 1756, 2665, 4095, 4097);
    assert(!decodeCameraGrid(g, raw, 345600, cells, 14400));
    assert(!decodeCameraGrid(g, raw, sizeof raw - 1, cells, 14400));
    assert(decodeCameraGrid(g, raw, sizeof raw, cells, 14400) == 14400);
    const auto s = selectIspNeutrals(Sensor::Hi846, g.domain, cells, 14400);
    assert(s.neutralCells == 14400 && s.red == 1756 && s.green == 4096 && s.blue == 2665);
    assert(optimizeIsp(Sensor::Hi846, &s).kelvin != 0);
    g.columns = g.rows = 1; g.height = 600;
    for (auto &h : g.high) h = 16382;
    memset(raw + 24, 0xff, sizeof raw - 24);
    writeRegion(raw, 49920, 16382, 16382, 16382, 16382);
    assert(decodeCameraGrid(g, raw, sizeof raw, cells, 1) == 1);
    assert(cells[0].valid && cells[0].red == 16382 && cells[0].green == 16382);
}

// Independent oracle. Native little-endian fields model the public record
// without calling writeRegion, the parser, or any geometry helper. Count
// every synthetic Bayer site and compute reference means in RGB directly.
struct TestRecord {
    uint32_t totals[4];
    uint16_t hits[4];
};
struct TestStats {
    TestRecord records[14400];
    uint64_t focusHeader, focusData[178][4];
    alignas(64) uint32_t histograms[2][1024];
};
static_assert(sizeof(TestRecord) == 24 && offsetof(TestRecord, hits) == 16);
static_assert(offsetof(TestStats, focusHeader) == 345600);
static_assert(offsetof(TestStats, histograms) == 351360 && sizeof(TestStats) == 359552);

static void oracle()
{
    static TestStats stats;
    static IspCell reference[14400], decoded[14400];
    // Real mode sizes from camera.md IV.3. Splits, grids and RGGB samples
    // are synthetic. Region dimensions below are independently tabulated.
    struct Scene {
        Sensor sensor;
        uint16_t width, height, split, columns, rows;
        unsigned leftCols, leftPixels, rightPixels, rowPixels;
        unsigned red, blue; // approximately 5000 K at green = 4096
    };
    const Scene scenes[] = {
        {Sensor::Hi846,   3264, 2448,    0, 160, 90, 160, 20,  0, 26, 1756, 2665},
        {Sensor::Ov13b10, 2104, 1560,    0, 159, 89, 159, 12,  0, 16, 2107, 2943},
        {Sensor::Ov13b10, 4208, 3120, 2048, 160, 90,  80, 24, 26, 34, 2107, 2943},
        {Sensor::S5k3l6,  4160, 3120, 2016, 159, 90,  79, 24, 26, 34, 1927, 2781},
    };
    const unsigned bayer[2][2] = {{0, 2}, {3, 1}};
    const unsigned rgb[4] = {0, 2, 1, 1};
    unsigned checked = 0;
    for (const Scene &s : scenes) {
        const GridConfig g{GridFormat::StatsBuffer0039LE,
                           s.split ? GridPath::Dual : GridPath::Single,
                           IspDomain::LinearAfterBlsBeforeWb, true,
                           s.width, s.height, s.split, s.columns, s.rows,
                           {16000, 16000, 16000, 16000}, 0};
        const unsigned base[4] = {s.red, s.blue, 4088, 4104};
        memset(&stats, 0xff, sizeof stats);
        const unsigned count = s.columns * s.rows;
        for (unsigned i = 0; i < count; ++i) {
            const unsigned col = i % s.columns, row = i / s.columns;
            const bool left = col < s.leftCols;
            const unsigned offset = left ? row * s.leftCols + col :
                s.rows * s.leftCols + row * (s.columns - s.leftCols) + col - s.leftCols;
            TestRecord &record = stats.records[offset];
            record = {};
            uint64_t sum[3]{}, n[3]{};
            const unsigned w = left ? s.leftPixels : s.rightPixels;
            for (unsigned y = 0; y < s.rowPixels; ++y) {
                for (unsigned x = 0; x < w; ++x) {
                    const unsigned c = bayer[y % 2][x % 2];
                    const unsigned value = base[c] + (i * (3 + c) % 31) - 15 +
                                           (x + y * 3 + c) % 5 - 2;
                    record.totals[c] += value;
                    ++record.hits[c];
                    sum[rgb[c]] += value;
                    ++n[rgb[c]];
                }
            }
            auto mean = [&](unsigned c) { return uint16_t(double(sum[c]) / double(n[c]) + 0.5); };
            reference[i] = {mean(0), mean(1), mean(2), true};
        }
        const IspFrame expected{s.sensor, 7, 1};
        const GridCapture captured{{s.sensor, 7, 1}, g,
                                   reinterpret_cast<const uint8_t *>(&stats), sizeof stats};
        IspHistory history;
        const auto p = updateCameraGrid(history, expected, &captured, decoded, count);
        IspHistory streamed;
        const auto q = updateCameraGrid(streamed, expected, &captured);
        assert(q.kelvin == p.kelvin && q.black14 == p.black14);
        for (unsigned j = 0; j < 3; ++j) assert(q.gainQ7[j] == p.gainQ7[j]);
        for (unsigned j = 0; j < 9; ++j) assert(q.ccmQ9[j] == p.ccmQ9[j]);
        assert(p.kelvin >= 4950 && p.kelvin <= 5050);
        const auto selected = selectIspNeutrals(s.sensor, g.domain, decoded, count);
        assert(selected.neutralCells == count);
        checked += count;
        for (unsigned i = 0; i < count; ++i) {
            assert(decoded[i].valid && decoded[i].red == reference[i].red);
            assert(decoded[i].green == reference[i].green && decoded[i].blue == reference[i].blue);
        }
    }
    printf("pixel oracle: PASS (%zu modes, %u cells)\n", sizeof scenes / sizeof *scenes, checked);
}

static void stream()
{
    auto g = single();
    g.width = 32; g.height = 16; g.columns = 4; g.rows = 4;
    uint8_t raw[16 * 24]{};
    IspCell scratch[16]{};
    IspHistory h;
    constexpr Sensor id = Sensor::Hi846;
    constexpr IspDomain linear = IspDomain::LinearAfterBlsBeforeWb;
    auto fill = [&](unsigned nr, unsigned r = 1756, unsigned b = 2665) {
        for (unsigned i = 0; i < 16; ++i) {
            if (i < nr) writeRegion(raw + 24 * i, 8, r, b, 4094, 4098);
            else if (i % 2) writeRegion(raw + 24 * i, 8, 15000, 900, 4200, 4200);
            else writeRegion(raw + 24 * i, 8, 900, 15000, 4200, 4200);
        }
    };
    GridCapture c{{id, 2, 1}, g, raw, sizeof raw};
    auto deliver = [&](uint64_t seq) {
        c.frame.sequence = seq;
        return updateCameraGrid(h, {id, 2, seq}, &c, scratch, 16).kelvin;
    };
    fill(8);
    const auto a = deliver(1);
    assert(a >= 4990 && a <= 5010);
    auto selected = selectIspNeutrals(id, linear, scratch, 16);
    assert(selected.neutralCells == 8 && selected.red == 1756 && selected.green == 4096);
    assert(!selectIspNeutrals(id, IspDomain::Nv12Full601, scratch, 16).neutralCells);
    assert(!selectIspNeutrals(id, IspDomain::Unknown, scratch, 16).neutralCells);

    // A close consecutive observation is filtered. A drop invalidates the
    // plan, advances the watermark and clears smoothing before recovery.
    fill(16, 1710, 2710);
    const auto filtered = deliver(2);
    const auto bStats = selectIspNeutrals(id, linear, scratch, 16);
    const auto b = optimizeIsp(id, &bStats).kelvin;
    assert(a < filtered && filtered < b);
    assert(!updateCameraGrid(h, {id, 2, 3}, nullptr, scratch, 16).kelvin);
    assert(deliver(4) == b);
    fill(16);
    assert(deliver(7) == a); // unscheduled gap also restarts the filter
    assert(!deliver(3)); // late observation after loss
    assert(!deliver(6) && !deliver(7));
    assert(!updateCameraGrid(h, {id, 2, 8}, &c, scratch, 16).kelvin); // old buffer
    assert(!deliver(8)); // do not relabel and retry the rejected frame
    c.frame.generation = 1;
    assert(!deliver(9));
    c.frame.generation = 2;
    c.frame.sensor = Sensor::Ov13b10;
    assert(!deliver(10));
    c.frame.sensor = id;
    assert(deliver(11) == a);

    c.config.domain = IspDomain::Nv12Full601;
    assert(!deliver(12));
    c.config.domain = IspDomain::Unknown;
    assert(!deliver(13));
    c.config = g;
    IspObservation mixed{2, 14, selected};
    mixed.stats.domain = IspDomain::Nv12Full601;
    assert(!h.update({id, 2, 14}, &mixed).kelvin);
    assert(deliver(15) == a);

    fill(7);
    assert(!deliver(16)); // seven neutral cells plus nine strongly coloured
    fill(0);
    assert(!deliver(17));
    for (unsigned ch = 0; ch < 4; ++ch) {
        // At quarter exposure every other neutral sum is below 16383,
        // even in the green channels. Only the injected hit is ambiguous.
        fill(8);
        for (unsigned i = 0; i < 8; ++i)
            writeRegion(raw + i * 24, 8, 439, 666, 1023, 1025);
        c.config.high[ch] = 16383;
        assert(decodeCameraGrid(c.config, raw, sizeof raw, scratch, 16) == 16);
        assert(selectIspNeutrals(id, linear, scratch, 16).neutralCells == 8);
        put32(raw + 4 * ch, 16383u * 8);
        assert(!deliver(18 + ch)); // one clipped neutral leaves only seven
        assert(!scratch[0].valid);
        for (unsigned i = 1; i < 8; ++i) assert(scratch[i].valid);
        c.config = g;
    }
    fill(8);
    put16(raw + 16, 7);
    assert(!deliver(22) && !scratch[0].valid); // incomplete neutral
    fill(16);
    put16(raw + 15 * 24 + 22, 0);
    assert(!deliver(23));
    for (const auto &cell : scratch) assert(!cell.valid);
    put16(raw + 15 * 24 + 22, 9);
    assert(!deliver(24));
    fill(16);
    c.bytes--;
    assert(!deliver(25));
    c.bytes++;
    assert(deliver(26) == a);
    assert(!updateCameraGrid(h, {id, 2, 27}, nullptr, scratch, 16).kelvin);
    assert(!deliver(27)); // missing frame is already accounted for
    c.frame = {id, 3, 1};
    assert(updateCameraGrid(h, {id, 3, 1}, &c, scratch, 16).kelvin == a);
    c.frame = {id, 2, 27};
    assert(!updateCameraGrid(h, {id, 2, 27}, &c, scratch, 16).kelvin);
    puts("stream: PASS (colour, counts, domains, sequence, recovery)");
}

int main()
{
    boundaries();
    records();
    stripes();
    fullBuffer();
    oracle();
    stream();
    puts("camera_grid_host: PASS");
}
