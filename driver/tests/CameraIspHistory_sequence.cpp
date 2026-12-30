// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/CameraIspHistory.h"
#include <assert.h>
#include <stdio.h>

using namespace gkcam;
constexpr auto linear = IspDomain::LinearAfterBlsBeforeWb;

// Integration example: the scheduler owns expected, the capture owns tag.
// The producer has already checked buffer extent and decoded channel means.
struct CapturedGrid {
    IspFrame tag;
    IspDomain domain;
    const IspCell *cells;
    uint32_t count;
};

static IspPlan planForGrid(IspHistory &history, IspFrame expected, const CapturedGrid *grid)
{
    if (!grid || grid->tag.sensor != expected.sensor ||
        grid->tag.generation != expected.generation || grid->tag.sequence != expected.sequence)
        return history.update(expected, nullptr);
    const IspObservation obs{grid->tag.generation, grid->tag.sequence,
        selectIspNeutrals(grid->tag.sensor, grid->domain, grid->cells, grid->count)};
    return history.update(expected, &obs);
}

// Hand-chosen off-knot RGB ratios. Neither the stimuli nor the noise generator
// read any ISP tables. Kelvin references are clean-frame estimates, not labels.
struct Light {
    Sensor sensor;
    uint16_t warmR, warmB, coolR, coolB; // G = 8192
    IspStats sample(bool cool, unsigned g = 8192) const
    {
        auto scale = [g](unsigned x) { return uint16_t((x * g + 4096) / 8192); };
        return {linear, sensor, 12, scale(cool ? coolR : warmR), uint16_t(g),
                scale(cool ? coolB : warmB)};
    }
};
constexpr Light lights[] = {
    {Sensor::Hi846,   4850, 3800, 3200, 5600},
    {Sensor::S5k4h7,  5560, 4010, 4096, 5632},
    {Sensor::Ov13b10, 5952, 4200, 3840, 6200},
    {Sensor::S5k3l6,  5000, 3890, 3500, 5900}
};

static void same(const IspPlan &p, const IspPlan &q)
{
    assert(p.kelvin == q.kelvin && p.black14 == q.black14);
    for (unsigned i = 0; i < 3; ++i) assert(p.gainQ7[i] == q.gainQ7[i]);
    for (unsigned i = 0; i < 9; ++i) assert(p.ccmQ9[i] == q.ccmQ9[i]);
}

static IspPlan raw(IspStats s) { return optimizeIsp(s.source, &s); }

static IspPlan send(IspHistory &h, uint64_t seq, IspStats s, uint64_t generation = 1)
{
    const IspObservation obs{generation, seq, s};
    return h.update({s.source, generation, seq}, &obs);
}

struct Error {
    unsigned n = 0, sum = 0, peak = 0, delay = 0;
    void add(IspPlan p, IspPlan clean)
    {
        assert(p.kelvin && clean.kelvin);
        unsigned e = p.kelvin > clean.kelvin ? p.kelvin - clean.kelvin : clean.kelvin - p.kelvin;
        ++n;
        sum += e;
        if (e > peak) peak = e;
        if (e > 10) delay = n; // first index after the last excursion outside +/-10 K
    }
    double mean() const { return double(sum) / n; }
};

static void illumination(const Light &l)
{
    IspHistory h;
    unsigned seq = 0;
    uint32_t state = 0x5a41c9u;
    auto noise = [&](int bound) {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return int(state % (2 * bound + 1)) - bound;
    };
    const auto clean = l.sample(true);
    const auto target = raw(clean);
    auto shifted = clean;
    shifted.red -= clean.red / 40;
    shifted.blue += clean.blue / 40;
    const auto moved = raw(shifted);
    assert(moved.kelvin > target.kelvin + 50);
    same(send(h, seq++, clean), target);
    Error dark, dimRaw, dimNew;
    for (unsigned i = 0; i < 4096; ++i) {
        auto s = l.sample(true, 32 + (i * 73) % 480);
        s.red += noise(10);
        s.blue += noise(10);
        dark.add(raw(s), target);
        same(send(h, seq++, s), {});
    }
    // A small change across the blackout must bypass the old filter state.
    same(send(h, seq++, shifted), moved);
    same(send(h, seq++, l.sample(false)), raw(l.sample(false)));
    for (unsigned i = 0; i < 1024; ++i) {
        auto s = l.sample(true, 512 + (i * 47) % 257);
        s.red += noise(4);
        s.blue += noise(4);
        dimRaw.add(raw(s), target);
        dimNew.add(send(h, seq++, s), target);
    }
    assert(dimNew.sum * 2 < dimRaw.sum);
    Error fast;
    for (unsigned i = 0; i < 64; ++i) {
        const auto s = l.sample(i % 2 != 0, i % 3 ? 8192 : 12288);
        const auto p = send(h, seq++, s);
        same(p, raw(s));
        fast.add(p, raw(s));
    }
    assert(!fast.delay && !fast.peak);
    Error smallRaw, small;
    for (unsigned i = 0; i < 32; ++i) {
        const auto p = send(h, seq++, shifted);
        smallRaw.add(raw(shifted), moved);
        small.add(p, moved);
        if (i == 31) same(p, moved);
    }
    assert(!smallRaw.sum && !smallRaw.delay && small.delay && small.delay < 20);
    printf("%s warm/cool=%u/%u dark=%.2f(skip %u) dim=%.2f/%.2f peak=%u/%u "
           "fast=%u small=%.2f/%.2f delay=%u/%u\n", identityFor(l.sensor)->canonical,
           raw(l.sample(false)).kelvin, target.kelvin, dark.mean(), dark.n, dimRaw.mean(),
           dimNew.mean(), dimRaw.peak, dimNew.peak, fast.delay, smallRaw.mean(), small.mean(),
           smallRaw.delay, small.delay);
}

static void foreground(const Light &l)
{
    IspCell cells[32];
    const auto s = l.sample(true);
    IspHistory h;
    Error all, selected;
    for (unsigned i = 0; i < 128; ++i) {
        const IspCell color = (i / 8) % 2 ? IspCell{15000, 4200, 900, true}
                                          : IspCell{900, 4200, 15000, true};
        for (unsigned j = 0; j < 32; ++j)
            cells[(j + i) % 32] = j < 12 ? IspCell{s.red, s.green, s.blue, true} : color;
        const auto mean = [](unsigned a, unsigned b) { return uint16_t((12*a + 20*b + 16) / 32); };
        const IspStats scene{linear, l.sensor, 32, mean(s.red, color.red),
                             mean(s.green, color.green), mean(s.blue, color.blue)};
        const CapturedGrid frame{{l.sensor, 7, i}, linear, cells, 32};
        const auto p = planForGrid(h, {l.sensor, 7, i}, &frame);
        all.add(raw(scene), raw(s));
        selected.add(p, raw(s));
        same(p, raw(s));
    }
    assert(!selected.peak && all.mean() > 500);
    for (auto &c : cells) c = {15000, 4200, 900, true};
    CapturedGrid frame{{l.sensor, 7, 128}, linear, cells, 32};
    same(planForGrid(h, frame.tag, &frame), {});
    for (auto &c : cells) c = {s.red, s.green, s.blue, true};
    same(planForGrid(h, {l.sensor, 8, 0}, &frame), {}); // late data after reopen
    frame.tag = {l.sensor, 8, 1};
    same(planForGrid(h, frame.tag, &frame), raw(s));
    frame.tag.sequence = 2;
    frame.domain = IspDomain::Nv12Full601;
    same(planForGrid(h, frame.tag, &frame), {});

    // Diagnostic, not a quality target: a material mimicking a different
    // illuminant is indistinguishable from that light on a neutral patch.
    const auto mimic = l.sample(false);
    for (unsigned j = 0; j < 24; ++j) cells[j] = {mimic.red, mimic.green, mimic.blue, true};
    frame = {{l.sensor, 8, 3}, linear, cells, 32};
    const auto ambiguous = planForGrid(h, frame.tag, &frame);
    printf("foreground all/selected=%.2f/%.2f mimic=%u expected=%u\n",
           all.mean(), selected.mean(), ambiguous.kelvin, raw(s).kelvin);
}

static void arithmetic(const Light &l)
{
    const auto high = l.sample(true, 16382);
    static IspCell cells[14400];
    uint64_t red = 0, green = 0, blue = 0;
    for (unsigned i = 0; i < 14400; ++i) {
        auto &c = cells[i];
        c = {uint16_t(high.red + (i < 7200)), uint16_t(high.green - (i < 7201)),
             uint16_t(high.blue - (i < 7199)), true};
        red += c.red;
        green += c.green;
        blue += c.blue;
    }
    const auto result = selectIspNeutrals(l.sensor, linear, cells, 14400);
    assert(result.neutralCells == 14400 && result.red == (red + 7200) / 14400 &&
           result.green == (green + 7200) / 14400 && result.blue == (blue + 7200) / 14400);
    IspHistory h;
    unsigned seq = 0;
    same(send(h, seq++, result), raw(result));
    constexpr uint32_t sizes[] = {0, 1, 7, 8, 14399, 14400, 14401, UINT32_MAX};
    for (auto count : sizes) {
        auto s = high;
        s.neutralCells = count;
        bool ok = count >= 8 && count <= 14400;
        assert(selectIspNeutrals(l.sensor, linear, cells, count).neutralCells == (ok ? count : 0));
        same(send(h, seq++, s), ok ? raw(s) : IspPlan{});
    }
    constexpr uint16_t bad[] = {0, 1, 16383, 16384, UINT16_MAX};
    for (auto value : bad) {
        auto r = high, g = high, b = high;
        r.red = g.green = b.blue = value;
        same(send(h, seq++, r), {});
        same(send(h, seq++, g), {});
        same(send(h, seq++, b), {});
    }
}

static void rebuild(const Light &l)
{
    const auto a = l.sample(false);
    auto b = a;
    b.red += 90;
    assert(raw(a).kelvin != raw(b).kelvin);
    IspHistory h;
    for (uint64_t gen = 1; gen <= 128; ++gen) {
        same(send(h, 0, a, gen), raw(a));
        same(send(h, 9, b, gen), raw(b)); // gap, no smoothing
        same(send(h, 3, a, gen), {});
        same(send(h, 9, a, gen), {}); // high-water mark survived
        same(send(h, 10, a, gen), raw(a));
        const IspObservation old{gen - 1, 11, a};
        same(h.update({l.sensor, gen, 11}, &old), {});
        same(send(h, 11, b, gen), {}); // already consumed
        same(send(h, 12, b, gen), raw(b));
        same(send(h, UINT64_MAX - 1, a, gen), raw(a));
        same(send(h, UINT64_MAX, a, gen), raw(a));
        same(send(h, 0, a, gen), {});
    }
    same(send(h, 0, a, UINT64_MAX), raw(a));
    same(send(h, 0, b, 0), {});
    h.reset();
    same(send(h, 0, b, 0), raw(b));
}

static void ratioBounds()
{
    IspHistory h;
    const auto a = lights[0].sample(true, 12288); // R = 4800
    auto b = a;
    b.red += 300; // exactly 1/16
    same(send(h, 0, a), raw(a));
    const auto filtered = send(h, 1, b);
    assert(raw(b).kelvin < filtered.kelvin && filtered.kelvin < raw(a).kelvin);
    ++b.red; // one code over the threshold
    h.reset();
    same(send(h, 0, a), raw(a));
    assert(raw(b).kelvin);
    same(send(h, 1, b), raw(b));

    // Largest valid red and a near-limit R/G ratio at the lowest Q7 gain.
    IspStats edge{linear, Sensor::Ov13b10, 14400, 16382, 14496, 5800};
    assert(raw(edge).gainQ7[0] == 120);
    same(send(h, 2, edge), raw(edge));
    edge.red -= 22;
    same(send(h, 3, edge), raw(edge));
}

int main()
{
    for (const auto &l : lights) {
        illumination(l);
        foreground(l);
        arithmetic(l);
        rebuild(l);
    }
    ratioBounds();
    puts("CameraIspHistory sequences OK");
}
