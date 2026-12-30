// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/CameraIsp.h"
#include <assert.h>
#include <stdio.h>

using namespace gkcam;

// Synthetic neutral means at the six source illuminants. Q7 expectations
// computed directly from the CC0 gains. No production tables used as oracle.
struct Vector {
    uint16_t r, g, b, k, redGain, blueGain;
};
static constexpr Vector knots[4][6] = {
    {{12702,14998,5529,2300,151,347}, {10061,14995,6638,2856,191,289},
     {7144,14985,7591,4000,268,253}, {6432,15000,9761,5000,299,197},
     {5308,14995,10883,6500,362,176}, {5127,14996,10944,7500,374,175}},
    {{14097,14996,5671,2300,136,338}, {11627,14998,6627,2856,165,290},
     {8386,15000,8469,4000,229,227}, {7911,14997,9839,5000,243,195},
     {7048,14999,11030,6500,272,174}, {6628,15000,12077,7500,290,159}},
    {{15941,14999,6056,2300,120,317}, {12624,14992,7269,2856,152,264},
     {8915,14999,8332,4000,215,230}, {7714,14998,10774,5000,249,178},
     {6369,14999,12018,6500,301,160}, {6151,14998,12084,7500,312,159}},
    {{13055,14999,5650,2300,147,340}, {10662,15000,6733,2856,180,285},
     {7435,14997,7786,4000,258,247}, {7058,15000,10183,5000,272,189},
     {5869,14996,11637,6500,327,165}, {5670,14999,12548,7500,339,153}}
};
static constexpr int16_t at5000[4][9] = {
    {797,-339,54,-111,643,-20,52,-347,807},
    {1081,-645,77,-102,749,-136,4,-572,1080},
    {878,-433,67,-14,621,-96,53,-476,935},
    {880,-458,91,-118,684,-54,56,-624,1080}
};
static constexpr auto linear = IspDomain::LinearAfterBlsBeforeWb;

static void disabled(IspPlan p)
{
    assert(!p.kelvin && !p.black14);
    for (auto g : p.gainQ7) assert(!g);
    for (auto c : p.ccmQ9) assert(!c);
}

static void equalPlans(const IspPlan &a, const IspPlan &b)
{
    assert(a.kelvin == b.kelvin && a.black14 == b.black14);
    for (unsigned i = 0; i < 3; ++i) assert(a.gainQ7[i] == b.gainQ7[i]);
    for (unsigned i = 0; i < 9; ++i) assert(a.ccmQ9[i] == b.ccmQ9[i]);
}

static void transitions(Sensor sensor)
{
    // 1x -> 16x -> 1x simulated linear intensity change with identical chromaticity.
    const IspStats dim{linear, sensor, 1, 400, 832, 520};
    const IspStats bright{linear, sensor, 1, 6400, 13312, 8320};
    const IspStats tiny{linear, sensor, 1, 1, 1, 1};
    const IspStats nearClip{linear, sensor, 1, 16382, 16382, 16382};
    const auto first = optimizeIsp(sensor, &dim);
    assert(first.kelvin && optimizeIsp(sensor, &tiny).kelvin);
    equalPlans(first, optimizeIsp(sensor, &bright));
    equalPlans(first, optimizeIsp(sensor, &dim));
    equalPlans(optimizeIsp(sensor, &tiny), optimizeIsp(sensor, &nearClip));
    for (unsigned other = 1; other <= 4; ++other) {
        const auto next = static_cast<Sensor>(other);
        if (sensor == next) continue;
        disabled(optimizeIsp(next, &dim)); // stale statistics across a switch
        IspStats fresh = dim;
        fresh.source = next;
        const auto switched = optimizeIsp(next, &fresh);
        assert(switched.kelvin && switched.kelvin != first.kelvin);
        disabled(optimizeIsp(sensor, &fresh));
        equalPlans(first, optimizeIsp(sensor, &dim));
    }
}

int main()
{
    constexpr IspStats valid{linear, static_cast<Sensor>(1), 1, 6952, 14991, 8039};
    for (unsigned id = 0; id < 256; ++id) {
        const Sensor sensor = static_cast<Sensor>(id);
        disabled(optimizeIsp(sensor, nullptr));
        if (!id || id > 4) {
            auto unknown = valid;
            unknown.source = sensor;
            disabled(optimizeIsp(sensor, &unknown));
            continue;
        }
        transitions(sensor);
        const IspStats invalid[] = {
            {}, {IspDomain::Nv12Full601, sensor, 1, 100, 200, 100},
            {static_cast<IspDomain>(255), sensor, 1, 100, 200, 100},
            {linear, sensor, 0, 1, 2, 1}, {linear, sensor, 1, 0, 2, 1},
            {linear, sensor, 1, 1, 0, 1}, {linear, sensor, 1, 1, 2, 0},
            {linear, sensor, 1, 16383, 2, 1}, {linear, sensor, 1, 1, 16383, 1},
            {linear, sensor, 1, 1, 2, 16383}, {linear, sensor, 1, 65535, 65535, 65535},
            {linear, sensor, 14401, 6952, 14991, 8039},
            {linear, sensor, UINT32_MAX, 6952, 14991, 8039}
        };
        for (const auto &s : invalid) disabled(optimizeIsp(sensor, &s));
        for (const auto &v : knots[id - 1]) {
            const IspStats s{linear, sensor, 10, v.r, v.g, v.b};
            const auto p = optimizeIsp(sensor, &s);
            assert(p.kelvin == v.k && p.black14 == 1024 && p.gainQ7[1] == 128);
            assert(p.gainQ7[0] == v.redGain && p.gainQ7[2] == v.blueGain);
            if (v.k == 5000)
                for (unsigned n = 0; n < 9; ++n)
                    assert(p.ccmQ9[n] == at5000[id - 1][n]);
        }
        // Exercise the extrema of both division operands and both end clamps.
        const IspStats warm{linear, sensor, 14400, 16382, 16382, 1};
        const IspStats cool{linear, sensor, 14400, 1, 16382, 16382};
        assert(optimizeIsp(sensor, &warm).kelvin == 2300);
        assert(optimizeIsp(sensor, &cool).kelvin == 7500);
        unsigned previous = 7500;
        for (uint16_t red = 1; red <= 16382; ++red) {
            const IspStats s{linear, sensor, 1, red, 12000, uint16_t(16383 - red)};
            const auto p = optimizeIsp(sensor, &s);
            assert(p.kelvin >= 2300 && p.kelvin <= previous);
            previous = p.kelvin;
            for (auto g : p.gainQ7) assert(g && g <= 4095);
            for (auto c : p.ccmQ9) assert(c >= -2048 && c <= 2047);
        }
        assert(previous == 2300);
    }
    const auto mid = optimizeIsp(static_cast<Sensor>(1), &valid);
    disabled(optimizeIsp(static_cast<Sensor>(2), &valid));
    assert(mid.kelvin == 4250 && mid.gainQ7[0] == 276 && mid.gainQ7[2] == 239);
    constexpr int16_t expected[] = {789,-366,89,-121,700,-67,4,-442,950};
    for (unsigned n = 0; n < 9; ++n) assert(mid.ccmQ9[n] == expected[n]);
    puts("CAMISP passed: 24 knots, midpoint, 65528 sweep cases, dark/bright, "
         "16x step, 12 sensor switches, invalid inputs");
}
