// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../gpu/native/GaokunDcvs.h"
#include <cassert>
#include <cstdio>

using namespace gaokun::dcvs;

int main() {
    unsigned pct = 0;
    const auto gmu=[](const Reading &a,const Reading &b,unsigned &out) {
        return loadPct(a,b,out,false);
    };
    const Reading a{{10000000,0,123456,0,0,0,20},1000000};
    const Reading b{{a.c.xo+307200,0,a.c.busy+153600,0,0,0,20},1016000};
    assert(gmu(a, b, pct) && pct == 50);
    assert(!gmu({}, b, pct) && !gmu(b, a, pct));
    auto v = b;
    v.c.xo += 10000;
    assert(!gmu(a, v, pct));
    v = b;
    v.c.busy = a.c.busy - 1;
    assert(!gmu(a, v, pct));
    v.c.busy = a.c.busy + 307214;
    assert(gmu(a, v, pct) && pct == 100);
    v.c.busy += 100;
    assert(!gmu(a, v, pct));
    v = b;
    v.c.skew = 19201;
    assert(!gmu(a, v, pct));
    v = b;
    v.us = UINT64_MAX;
    assert(!gmu(a, v, pct));

    Policy p{};
    uint64_t time = 1;
    unsigned level = floorLevel;
    auto tick = [&](bool demand, int temp=350, unsigned mask=255, bool valid=true,
                    unsigned busy=55) {
        time += 16000;
        auto d = p.step(level, time, {demand ? time : 0,0}, busy, mask, temp, valid);
        level = d.level;
        return d.reason;
    };
    assert(tick(false) == Quiet);
    // Moderate submit (25..59%) wakes to Level 4, >=52% steps up to 5, >=75% reaches 6.
    assert(tick(true) == Demand && level == 4);
    assert(tick(true) == Load && level == 5);
    assert(tick(true,350,255,true,90) == Load && level == 6);
    // Missing telemetry used to permanently terminate the HFI owner
    // after three misses (#142779). Stay at the floor through any gap.
    for (int i=0; i<1000; ++i)
        assert(tick(true, 350, 255, false) == Invalid && level == floorLevel);
    assert(tick(true) == Cooling);
    assert(tick(true) == Cooling);
    assert(tick(true, 350, 127) == Invalid && level == floorLevel);
    assert(tick(true) == Cooling);
    assert(tick(true, cool+1) == Cooling);
    assert(tick(true) == Cooling && tick(true) == Cooling);
    assert(tick(true) == Demand && level == 4);
    assert(tick(true) == Load && tick(true,350,255,true,90) == Load && level == 6);
    assert(tick(true, warm) == Warm && level == 4);
    assert(tick(true, warmMid) == Warm && level == 3);
    assert(tick(true, hot) == Cooling && level == floorLevel);
    assert(tick(true, cool+1) == Cooling);
    assert(tick(true, cool) == Demand && level == 4);
    assert(tick(false) == Hold);
    time += idleUs;
    assert(tick(false) == Quiet && level == floorLevel);
    assert(tick(true, 1260) == Invalid && tick(true, 0) == Invalid);
    assert(tick(true, 360, 255, true, 101) == Invalid);

    // A valid counter window can span a scheduler delay longer than idleUs.
    // Timestamp expiry applies to each source independently, even at 100% busy.
    Policy lag{};
    assert(lag.step(1,210000,{1000,90000},100,255,410,true).reason == Quiet);
    assert(lag.step(1,226000,{226001,0},100,255,410,true).reason == Quiet);
    assert(lag.step(1,242000,{0,122001},100,255,410,true).level == 5);
    assert(lag.step(5,258000,{},100,255,410,true).reason == Quiet);
    assert(lag.step(1,274000,{272000,240000},70,255,410,true).level == 5);
    assert(lag.step(5,290000,{275000,289000},70,255,410,true).level == 6);
    assert(lag.step(6,408999,{},70,255,410,true).level == 6);
    auto timeout = lag;
    assert(timeout.step(6,409000,{},70,255,410,true).level == floorLevel);
    // A new, small job after an unobserved idle interval starts at L2.
    assert(lag.step(6,425000,{425000,0},5,255,410,true).level == 2);
    assert(lag.step(2,441000,{441000,0},5,255,410,true).level == 2);
    assert(lag.step(2,457000,{457000,0},5,255,410,true).level == 2);
    assert(lag.step(2,473000,{473000,353000},5,255,410,true).level == floorLevel);
    assert(lag.step(1,489000,{300000,489000},5,255,410,true).level == 2);
    assert(lag.step(2,505000,{505000,505000},95,255,hot,true).reason == Cooling);
    std::puts("PASS A690 GMU load, invalid samples, rearm, thermal hysteresis and idle");
}
