// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run via tdrag_peer.py. Synthetic post-tracker SPI frames, pointer mode.
#define GK3_MAIN 1
#define GK3_NATIVE_TOUCH 1
#include "GaokunTouchPointer.h"
#include "Himax/GaokunHimaxFilter.h"
#include "Himax/GaokunTouchPitchPalm.h"
#include "Himax/HimaxFrame.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

GaokunTouchStats gTouch{};
namespace pianotouch {
constexpr unsigned kScreenSlots=10;
struct NativeContact { uint8_t id; bool palm; int x,y,rawX,rawY; };
}
namespace ego_pen { bool palmActive() { return false; } }
void gaokun_input_activity() {}
void absolutetime_to_nanoseconds(uint64_t t,uint64_t *ns) { *ns=t; }

namespace {
struct Replay {
    gaokun::TouchPointer pointer{};
    gaokun::touch_opt::StylusPalmFilter palmFilter{};
    gaokun::himax::TrackFilter filters[10]{};
    bool active=false, inFanWindow=false, native=false;
    unsigned filterOn=0, hz, tick=0, reject=0, reports=0, left=0, right=0, up=0;
    int x=-1, y=-1, wheel=0, pan=0;
    uint8_t last=0;

    explicit Replay(unsigned rate) : hz(rate) { pointer.configure(true); }
    uint64_t mach_absolute_time() const { return uint64_t(tick)*1000000000/hz; }
    bool isNative() const { return native; }
    bool keepHeldTip(int) const { assert(false); return false; } // No HX misses in this fixture.
    void direct(const pianotouch::NativeContact *,unsigned,bool,bool=false) { std::abort(); }
    bool send(const uint8_t *b,unsigned len) {
        assert(len==7 && b[0]<=2);
        if (reject) { --reject; return false; }
        ++reports;
        if (last!=b[0]) {
            assert(!last || !b[0]);
            left+=b[0]==1;
            right+=b[0]==2;
            up+=b[0]==0;
        }
        last=b[0];
        x=b[1]+256*b[2];
        y=b[3]+256*b[4];
        assert(!last || (!b[5] && !b[6]));
        wheel+=int8_t(b[5]);
        pan+=int8_t(b[6]);
        return true;
    }
    bool at(int px,int py) const { return x==px*32767/2559 && y==py*32767/1599; }
    bool flush() {
        return pointer.flushRelease([this](const uint8_t *b,unsigned n){return send(b,n);});
    }
#include "frame.inc"
    void scan(std::initializer_list<GkContact> input) {
        assert(input.size()<=10);
        flush(); // worker wakeup before the checked scan
        gTouch.scanStart=mach_absolute_time(); // SPI read starts before routing the report
        auto *touch=this;
        const auto *track=input.begin();
        const int count=int(input.size());
#include "route.inc"
        ++tick;
    }
    void released() {
        assert(flush() && !last && !reject && up==left+right && !pointer.waitingForLift());
    }
};

void controls(unsigned hz) {
    const GkContact a{400,600,1,false}, b{900,600,10,false}, c{800,600,2,false};
    for (int d : {10,31,32,33,48}) {
        Replay r(hz);
        for (int i=0;i<=d;++i) r.scan({{400+i,600,1,false}});
        r.scan({b,{400+d,600,1,false}});
        assert(r.at(400+d,600) && r.last==(d>32));
        r.scan({{400+d,552,1,false},{900,552,10,false}});
        if (d>32) {
            assert(r.last && r.at(400+d,552) && !r.wheel);
            r.scan({a});
            assert(r.last && r.at(400,600));
        } else {
            assert(!r.last && r.at(400+d,600) && r.wheel==12);
            r.scan({a});
            assert(r.pointer.waitingForLift());
        }
        r.scan({});
        r.released();
        assert(r.left==1 && !r.right && !r.pan);
    }
    for (bool replaceBoth : {false,true}) {
        Replay r(hz);
        r.scan({a});
        r.scan({{451,600,1,false}});
        r.scan({b,{452,600,1,false}});
        if (replaceBoth) r.scan({c,{720,580,3,false}});
        else r.scan({b,c});
        assert(!r.last && r.pointer.waitingForLift() && r.at(452,600));
        r.scan({c});
        r.scan({});
        r.released();
        assert(r.left==1 && !r.right && !r.wheel && !r.pan);
    }
    Replay pair(hz);
    pair.scan({a,b});
    pair.scan({b,a});
    pair.scan({b});
    pair.scan({});
    pair.released();
    assert(pair.right==1 && !pair.left && pair.at(650,600));

    // The old peer really lifted. A later, unrelated palm with its recycled
    // ID must not prevent a fresh tap while the palm rests on the panel.
    Replay separate(hz);
    const GkContact palm{900,600,10,true};
    separate.scan({a});
    separate.scan({{453,600,1,false}});
    separate.scan({b,a});
    separate.scan({a});
    separate.scan({palm});
    separate.scan({palm,c});
    separate.scan({});
    separate.released();
    assert(separate.left==2 && !separate.right && separate.at(800,600));
}

unsigned peerLift(unsigned hz) {
    unsigned cases=0, extra=0, missedGuard=0, droppedFresh=0;
    for (int owner=1;owner<=10;++owner)
    for (int peer=1;peer<=10;++peer)
    for (bool early : {false,true})
    for (bool rejectUp : {false,true}) {
        if (owner==peer) continue;
        const GkContact a{449,600,owner,false}, b{900,600,peer,false}, palm{900,600,peer,true};
        Replay r(hz);
        r.scan({{400,600,owner,false}});
        r.scan({{448,600,owner,false}});
        if (peer<owner) r.scan({b,a});
        else r.scan({a,b});
        if (early) r.scan({palm,a});
        assert(r.last==1 && r.at(449,600) && r.left==1 && !r.up);
        r.reject=rejectUp?3:0; // UP, immediate retry, next worker flush
        r.scan({palm});
        missedGuard+=!r.pointer.waitingForLift();
        assert(r.last==rejectUp);
        r.scan({palm});
        assert(r.last==rejectUp);
        r.scan({palm});
        assert(!r.last && r.up==1 && r.at(449,600));
        const unsigned before=r.reports;
        r.scan({b}); // no intervening physical lift
        r.scan({{968,600,peer,false}});
        r.scan({});
        r.released();
        assert(!r.wheel && !r.pan && !r.right);
        extra+=r.left-1;
        if (r.left==1) assert(r.reports==before && r.at(449,600));
        const unsigned prior=r.left;
        r.scan({b});
        r.scan({});
        r.released();
        droppedFresh+=r.left!=prior+1 || !r.at(900,600);
        ++cases;
    }
    std::printf("%u Hz: cases=%u missing lift guards=%u extra left downs=%u missed fresh taps=%u\n",
                hz,cases,missedGuard,extra,droppedFresh);
    return missedGuard+extra+droppedFresh;
}

// A palm is omitted from the tip list, so another tip can join without
// triggering three-finger cancellation. Keep track of the earlier peer.
unsigned rollingPeers(unsigned hz) {
    unsigned cases=0, extra=0, blocked=0;
    for (int first=1;first<=10;++first)
    for (int second=1;second<=10;++second)
    for (bool retainFirst : {false,true}) {
        if (first==second) continue;
        const int owner=first!=1 && second!=1 ? 1 : first!=2 && second!=2 ? 2 : 3;
        const GkContact a{450,600,owner,false}, b{900,600,first,false}, c{1100,600,second,false};
        const GkContact palmB{900,600,first,true}, palmC{1100,600,second,true};
        Replay r(hz);
        r.scan({{400,600,owner,false}});
        r.scan({a});
        r.scan({a,b});
        r.scan({c,palmB,a});
        r.scan({palmB,a,palmC});
        assert(r.last==1 && !r.up && r.at(450,600));
        r.scan({retainFirst?palmB:palmC});
        assert(!r.last && r.up==1);
        const unsigned before=r.reports;
        r.scan({retainFirst?b:c});
        r.scan({});
        r.released();
        assert(!r.wheel && !r.pan && !r.right);
        extra+=r.left-1;
        if (r.left==1) assert(r.reports==before && r.at(450,600));

        // A wrist was never a tip in this drag. Once the actual peer
        // lifts, the resting wrist must not eat the next independent tap.
        Replay wrist(hz);
        wrist.scan({{400,600,owner,false},palmC});
        wrist.scan({palmC,a});
        wrist.scan({a,b,palmC});
        wrist.scan({palmB,palmC});
        assert(!wrist.last && wrist.left==1 && wrist.up==1);
        wrist.scan({palmC});
        const GkContact fresh=retainFirst?b:a;
        wrist.scan({palmC,fresh});
        wrist.scan({palmC});
        wrist.scan({});
        wrist.released();
        assert(!wrist.right && !wrist.wheel && !wrist.pan);
        blocked+=wrist.left!=2 || !wrist.at(fresh.x,fresh.y);
        ++cases;
    }
    std::printf("%u Hz: rolling peers=%u extra left downs=%u resting wrist=%u blocked taps=%u\n",
                hz,cases,extra,cases,blocked);
    return extra+blocked;
}

unsigned liftScope(unsigned hz) {
    const GkContact a{450,600,1,false}, b{900,600,10,false}, c{1200,600,2,false};
    const GkContact palmA{450,600,1,true}, palmB{900,600,10,true}, palmC{1200,600,2,true};
    // The narrower guard applies only to an ordinary owner lift with
    // no tips. A cancellation or visible survivor still waits for all.
    for (int mode : {0,1,2,3}) {
        Replay r(hz);
        r.scan({{400,600,1,false}});
        r.scan({a});
        r.scan({a,b});
        if (mode==0) r.scan({palmA,palmB});
        if (mode==1) r.scan({a,b,c});
        if (mode==2) r.scan({a,a});
        if (mode==3) r.scan({b});
        assert(!r.last && r.up==1 && r.pointer.waitingForLift());
        const unsigned before=r.reports;
        r.scan({palmC});
        r.scan({c});
        r.scan({});
        r.released();
        assert(r.reports==before && r.at(450,600));
    }
    // Both peers are palms at owner lift. B vanishes for a complete scan,
    // then its slot is reused for an unrelated wrist as C finally lifts.
    Replay r(hz);
    r.scan({{400,600,1,false}});
    r.scan({a});
    r.scan({a,b});
    r.scan({palmB,c,a});
    r.scan({palmB,palmC});
    r.scan({palmC});
    assert(r.up==1 && !r.last);
    const unsigned missed=!r.pointer.waitingForLift();
    const GkContact wrist{1950,1200,10,true};
    r.scan({wrist});
    r.scan({a,wrist});
    r.scan({});
    r.released();
    const unsigned blocked=r.left!=2 || !r.at(450,600);
    std::printf("%u Hz: full lift controls=4 recycled slot missing guard=%u blocked taps=%u\n",
                hz,missed,blocked);
    return missed+blocked;
}
} // namespace

int main() {
    unsigned errors=0;
    for (unsigned hz : {60u,120u}) {
        controls(hz);
        errors+=peerLift(hz);
        errors+=rollingPeers(hz);
        errors+=liftScope(hz);
    }
    return errors ? 1 : 0;
}
