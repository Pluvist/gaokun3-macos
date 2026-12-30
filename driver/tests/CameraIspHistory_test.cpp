// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/CameraIspHistory.h"
#include <assert.h>
#include <stdio.h>

using namespace gkcam;
constexpr auto linear = IspDomain::LinearAfterBlsBeforeWb;

static void equal(const IspPlan &a, const IspPlan &b)
{
    assert(a.kelvin == b.kelvin && a.black14 == b.black14);
    for (unsigned i = 0; i < 3; ++i) assert(a.gainQ7[i] == b.gainQ7[i]);
    for (unsigned i = 0; i < 9; ++i) assert(a.ccmQ9[i] == b.ccmQ9[i]);
}

// Generate test stimuli from the fixed curves, without duplicating them.
// The oracle for an unfiltered frame is always the original optimizeIsp.
static IspStats knot(Sensor sensor, unsigned index, uint16_t green = 8192)
{
    const auto &g = isp_detail::profiles[unsigned(sensor) - 1].gains[index];
    auto channel = [green](unsigned gain) { return uint16_t((green * 10000u + gain / 2) / gain); };
    return {linear, sensor, 32, channel(g.red), green, channel(g.blue)};
}

static IspPlan next(IspHistory &h, uint64_t sequence, IspStats stats, uint64_t generation = 1)
{
    IspObservation obs{generation, sequence, stats};
    return h.update({stats.source, generation, sequence}, &obs);
}

struct Motion {
    unsigned k = 0, gain = 0, ccm = 0;
    IspPlan last{};
    void record(IspPlan p)
    {
        assert(p.kelvin);
        if (last.kelvin) {
            auto delta = [](int a, int b) { return unsigned(a > b ? a - b : b - a); };
            k += delta(p.kelvin, last.kelvin);
            for (int i = 0; i < 3; ++i) gain += delta(p.gainQ7[i], last.gainQ7[i]);
            for (int i = 0; i < 9; ++i) ccm += delta(p.ccmQ9[i], last.ccmQ9[i]);
        }
        last = p;
    }
};

static void video(Sensor sensor)
{
    IspHistory h;
    Motion orig, filtered;
    uint32_t seed = 73;
    auto jitter = [&]() {
        seed = seed * 1664525u + 1013904223u;
        return int((seed >> 16) % 81) - 40;
    };
    for (unsigned i = 0; i < 512; ++i) {
        auto s = knot(sensor, 3, i % 2 ? 4096 : 8192);
        s.red += jitter();
        s.blue += jitter();
        orig.record(optimizeIsp(sensor, &s));
        filtered.record(next(h, i, s));
    }
    printf("%s TV K %u/%u, Q7 %u/%u, Q9 %u/%u\n", identityFor(sensor)->canonical,
           orig.k, filtered.k, orig.gain, filtered.gain, orig.ccm, filtered.ccm);
    assert(2 * filtered.k < orig.k && 2 * filtered.gain < orig.gain);
    assert(orig.ccm ? 2 * filtered.ccm < orig.ccm : !filtered.ccm);

    constexpr uint16_t intensities[] = {512, 1024, 4096, 8192, 15000};
    for (unsigned i = 0; i < 6; ++i) {
        for (auto intensity : intensities) {
            const auto s = knot(sensor, i, intensity);
            h.reset();
            equal(next(h, 0, s), optimizeIsp(sensor, &s));
            assert(optimizeIsp(sensor, &s).kelvin);
        }
    }
    for (unsigned i = 1; i <= 4; ++i) {
        const auto s = knot(sensor, i % 2 ? 1 : 4);
        equal(next(h, i, s), optimizeIsp(sensor, &s)); // no lookahead on large steps
    }
    auto small = knot(sensor, 4);
    small.red += 60;
    for (unsigned i = 5; i <= 30; ++i) {
        const auto p = next(h, i, small);
        assert(p.kelvin);
        if (i == 5) assert(p.kelvin != optimizeIsp(sensor, &small).kelvin);
        if (i == 30) equal(p, optimizeIsp(sensor, &small));
    }
}

static void selection(Sensor sensor)
{
    auto cell = [](IspStats s) { return IspCell{s.red, s.green, s.blue, true}; };
    const auto warm = knot(sensor, 1), cool = knot(sensor, 4);
    IspCell cells[32]{};
    auto select = [&](uint32_t n) { return selectIspNeutrals(sensor, linear, cells, n); };
    for (int i = 0; i < 8; ++i) cells[i] = cell(warm);
    for (int i = 8; i < 12; ++i) cells[i] = cell(cool);
    for (int i = 12; i < 16; ++i) cells[i] = {9000, 9000, 9000, true}; // off locus
    for (int i = 16; i < 20; ++i) cells[i] = {11, 5, 1, true};
    for (int i = 20; i < 24; ++i) cells[i] = {16383, 8192, 4970, true};
    for (int i = 24; i < 32; ++i) {
        cells[i] = cell(cool);
        cells[i].valid = false;
    }
    assert(!select(7).neutralCells && !select(14401).neutralCells);
    assert(!selectIspNeutrals(sensor, linear, nullptr, 8).neutralCells);
    assert(!selectIspNeutrals(sensor, IspDomain::Nv12Full601, cells, 8).neutralCells);
    const auto chosen = select(32);
    assert(chosen.neutralCells == 8 && chosen.source == sensor && chosen.domain == linear);
    IspHistory h;
    equal(next(h, 0, chosen), optimizeIsp(sensor, &warm));
    const IspStats mixed{linear, sensor, 12, uint16_t((2 * warm.red + cool.red) / 3),
                         warm.green, uint16_t((2 * warm.blue + cool.blue) / 3)};
    const auto plain = optimizeIsp(sensor, &mixed);
    assert(plain.kelvin > optimizeIsp(sensor, &warm).kelvin + 300);
    printf("%s mixed K %u/%u\n", identityFor(sensor)->canonical, plain.kelvin,
           optimizeIsp(sensor, &chosen).kelvin);
    for (int i = 12; i < 16; ++i) cells[i] = cell(cool);
    assert(!select(32).neutralCells); // 8:8 split
    equal(next(h, 1, select(32)), {});
    static IspCell full[14400];
    for (auto &c : full) c = cell(knot(sensor, 0, 15000));
    const auto maximum = selectIspNeutrals(sensor, linear, full, 14400);
    assert(maximum.neutralCells == 14400 && maximum.red == full[0].red &&
           maximum.green == full[0].green && maximum.blue == full[0].blue);
}

static void invalid(Sensor sensor)
{
    IspHistory h;
    auto good = knot(sensor, 3);
    equal(next(h, 0, good), optimizeIsp(sensor, &good));
    unsigned seq = 1;
    for (; seq <= 64; ++seq) {
        IspStats dark{linear, sensor, 32, uint16_t(seq % 2 ? 1 : 20), 14,
                     uint16_t(seq % 2 ? 20 : 1)};
        assert(optimizeIsp(sensor, &dark).kelvin == (seq % 2 ? 7500 : 2300));
        equal(next(h, seq, dark), {});
    }
    auto dim = knot(sensor, 3, 511);
    equal(next(h, seq++, dim), {});
    dim = knot(sensor, 3, 512);
    equal(next(h, seq++, dim), optimizeIsp(sensor, &dim));
    IspStats bad[] = {
        {linear, sensor, 32, 8192, 8192, 8192}, {linear, sensor, 32, 1, 8192, 8192},
        {linear, sensor, 32, 0, 8192, 8192}, {linear, sensor, 32, 5000, 8192, 16383},
        {linear, sensor, 32, 5000, 65535, 8192}, good, good, good, good, good
    };
    bad[5].neutralCells = 7;
    bad[6].neutralCells = 14401;
    bad[7].domain = IspDomain::Nv12Full601;
    bad[8].domain = IspDomain::Unknown;
    bad[9].neutralCells = 0;
    for (auto s : bad) equal(next(h, seq++, s), {});
    good.red += 50;
    equal(next(h, seq, good), optimizeIsp(sensor, &good));
}

static void ordering()
{
    IspHistory h;
    const auto a = Sensor::Hi846, b = Sensor::Ov13b10;
    const auto first = knot(a, 3);
    auto changed = first;
    changed.red += 50;
    const auto raw = optimizeIsp(a, &changed);
    assert(raw.kelvin != optimizeIsp(a, &first).kelvin);
    equal(next(h, 10, first), optimizeIsp(a, &first));
    equal(next(h, 9, changed), {});
    equal(next(h, 10, changed), {});
    equal(next(h, 11, changed), raw);
    equal(next(h, 13, first), optimizeIsp(a, &first)); // gap
    equal(h.update({a, 1, 14}, nullptr), {});
    equal(next(h, 15, changed), raw);
    auto dark = knot(a, 3, 511);
    equal(next(h, 16, dark), {});
    equal(next(h, 17, first), optimizeIsp(a, &first));
    equal(next(h, 0, changed, 2), raw);
    equal(next(h, 99, first, 1), {});
    equal(next(h, 1, first, 2), optimizeIsp(a, &first));
    const auto other = knot(b, 3);
    equal(next(h, 0, other, 2), optimizeIsp(b, &other));
    equal(next(h, 0, changed, 2), raw);
    IspObservation stale{1, 1, first};
    equal(h.update({a, 2, 1}, &stale), {});
    stale.generation = 2;
    equal(h.update({a, 2, 2}, &stale), {});
    stale = {2, 3, other};
    equal(h.update({a, 2, 3}, &stale), {});
    equal(h.update({a, 2, 4}, nullptr), {});
    equal(next(h, 5, first, 2), optimizeIsp(a, &first));
    equal(h.update({Sensor::None, 2, 6}, &stale), {});
    equal(h.update({Sensor(255), 2, 7}, &stale), {});
    equal(next(h, UINT64_MAX, first, UINT64_MAX), optimizeIsp(a, &first));
    equal(next(h, 0, changed, UINT64_MAX), {});
    h.reset();
    equal(next(h, 0, changed, 0), raw);

    // Ratios close enough to blend if the sensor change is overlooked.
    const auto front = knot(a, 2), rear = knot(Sensor::S5k3l6, 2);
    equal(next(h, 0, front), optimizeIsp(a, &front));
    equal(next(h, 1, rear), optimizeIsp(rear.source, &rear));
    equal(next(h, 2, front), optimizeIsp(a, &front));
}

int main()
{
    for (unsigned i = 1; i <= 4; ++i) {
        video(Sensor(i));
        selection(Sensor(i));
        invalid(Sensor(i));
    }
    ordering();
    puts("CameraIspHistory OK");
}
