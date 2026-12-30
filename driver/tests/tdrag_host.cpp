// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -Iboard/gaokun3/native tests/tdrag_host.cpp -o tdrag
#include "GaokunTouchPointer.h"
#include "GaokunLidStandby.h"
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

GaokunTouchStats gTouch{};

namespace {
unsigned failures;
#define CHECK(expr) do { if (!(expr)) { \
    std::printf("FAIL line %d: %s\n", __LINE__, #expr); ++failures; \
} } while (0)

struct Finger { int id, x, y; };

struct Replay {
    gaokun::TouchPointer pointer{};
    unsigned hz, tick=0, attempts=0, reject=0, rejectAt=0, accepted=0;
    unsigned left=0, right=0, up=0, buttons=0;
    int x=0, y=0, wheel=0, pan=0;

    explicit Replay(unsigned rate) : hz(rate) { pointer.configure(true); }
    bool send(const uint8_t *b, unsigned n) {
        if (n!=7 || b[0]>2 || (b[2]&128) || (b[4]&128)) std::abort();
        ++attempts;
        if (attempts==rejectAt) return false;
        if (reject) { --reject; return false; }
        ++accepted;
        if (b[0]!=buttons) {
            if (b[0]==1) ++left;
            else if (b[0]==2) ++right;
            else ++up;
        }
        buttons=b[0];
        x=b[1]+256*b[2];
        y=b[3]+256*b[4];
        wheel+=int8_t(b[5]);
        pan+=int8_t(b[6]);
        return true;
    }
    void frame(std::initializer_list<Finger> fingers, bool cancel=false, unsigned palms=0) {
        int ids[10], xs[10], ys[10];
        unsigned n=0;
        for (const auto &f : fingers) {
            ids[n]=f.id;
            // The SPI branch of GaokunTouch.cpp maps panel pixels into the I2C bridge.
            xs[n]=gaokun::project(f.x,2559,30480);
            ys[n]=gaokun::project(f.y,1599,20320);
            ++n;
        }
        // Common timebase keeps elapsed time monotonic across rate changes.
        pointer.frame(n,ids,xs,ys,uint64_t(tick)*1000/120,cancel,
                      [this](const uint8_t *b,unsigned len){return send(b,len);},palms);
        tick+=120/hz;
    }
    void flush() {
        pointer.flushRelease([this](const uint8_t *b,unsigned len){return send(b,len);});
    }
    bool at(int px,int py) const {
        return x==px*32767/2559 && y==py*32767/1599;
    }
};

void precision(unsigned hz) {
    Replay r(hz);
    r.frame({{0,2559,1599}});
    unsigned badX=0, badY=0, missed=0;
    for (int i=0; i<2560; ++i) {
        int y=i<1600 ? i : 1599;
        const unsigned before=r.accepted;
        r.frame({{0,i,y}});
        badX+=r.x!=i*32767/2559;
        if (i<1600) badY+=r.y!=i*32767/1599;
        missed+=r.accepted==before;
    }
    r.frame({});
    std::printf("%u Hz drag: incorrect X=%u/2560 Y=%u/1600 missing moves=%u\n",hz,badX,badY,missed);
    CHECK(!badX && !badY && !missed);
    CHECK(r.left==1 && r.up==1 && !r.right && r.at(2559,1599));

    Replay tap(hz);
    tap.frame({{0,0,0}});
    CHECK(tap.accepted==2 && tap.buttons==1 && tap.at(0,0));
    tap.frame({});
    CHECK(tap.accepted==3 && tap.up==1 && !tap.buttons);
    tap.frame({{0,0,0}});
    for (unsigned i=0; i<hz*2; ++i) tap.frame({{0,32,0}});
    CHECK(tap.accepted==5 && tap.buttons==1 && tap.at(0,0));
    tap.frame({{0,33,0}});
    CHECK(tap.buttons==1 && tap.at(33,0));
    tap.frame({{0,32,0}});
    tap.frame({});
    CHECK(tap.left==2 && tap.up==2 && !tap.right && tap.at(32,0));
}

void fineDrag(unsigned hz) {
    unsigned started=0, errors=0;
    for (int dx : {-1,0,1}) for (int dy : {-1,0,1}) {
        if (!dx && !dy) continue;
        Replay r(hz);
        for (int i=0; i<=16; ++i) {
            const Finger f{9,800+i*dx,600+i*dy};
            r.frame({f});
            if (i<10 && !r.at(800,600)) ++errors;
            if (i==10 && r.at(f.x,f.y)) ++started;
            if (i>=10 && (!r.at(f.x,f.y) || r.buttons!=1)) ++errors;
            const unsigned before=r.accepted;
            r.frame({f});
            CHECK(before==r.accepted);
        }
        r.frame({{9,800+15*dx,600+15*dy}});
        r.frame({});
        if (!r.at(800+15*dx,600+15*dy)) ++errors;
        CHECK(r.left==1 && r.up==1 && !r.right && !r.buttons);
    }
    std::printf("%u Hz fine drag: started by 10 px=%u/8, tracking/lift errors=%u\n",
                hz,started,errors);
    CHECK(started==8 && !errors);

    // Reversals, a long pause and a lift spike must not add up to a drag.
    Replay tap(hz);
    for (int x : {0,3,6,9,6,9,12,9,6,3,0,3,6,9}) tap.frame({{0,400+x,600}});
    for (unsigned i=0; i<hz/4; ++i) tap.frame({{0,409,600}});
    for (int x : {10,11,12,32,32,32}) tap.frame({{0,400+x,600}});
    tap.frame({});
    CHECK(tap.at(400,600) && tap.accepted==3 && tap.up==1);

    // Jitter on one axis must not keep a paused run on the other alive.
    Replay paused(hz);
    for (int i=0; i<=9; ++i) paused.frame({{0,400,600-i}});
    for (unsigned i=0; i<hz/4; ++i) paused.frame({{0,400+int(i%2),591}});
    paused.frame({{0,400,590}});
    paused.frame({});
    CHECK(paused.accepted==3 && paused.at(400,600));

    // A single jump or two large steps inside the normal slop are not
    // evidence of continued movement. Nor is a last-scan sideways spike.
    Replay spike(hz);
    for (int x : {0,5,10,0,3,6,9}) spike.frame({{0,400+x,600}});
    spike.frame({{0,410,630}});
    spike.frame({});
    CHECK(spike.accepted==3 && spike.at(400,600));

    Replay edge(hz);
    for (int x : {0,4,8}) edge.frame({{0,x,0}});
    CHECK(edge.at(0,0) && edge.accepted==2);
    edge.frame({{0,10,0}});
    CHECK(edge.at(10,0) && edge.buttons==1);
    edge.frame({{9,2000,1200}});
    edge.frame({});
    CHECK(edge.at(10,0) && edge.up==1 && edge.left==1);

    Replay failed(hz);
    failed.rejectAt=3; // first fine move
    for (int i=0; i<=16; ++i) failed.frame({{0,400+i,600}});
    CHECK(failed.pointer.waitingForLift() && failed.up==1 && !failed.buttons);
    failed.frame({});
    CHECK(!failed.pointer.waitingForLift() && failed.left==1);
}

void scroll(unsigned hz,int dx,int dy) {
    Replay r(hz);
    const unsigned steps=hz/10;
    for (unsigned i=0; i<=steps; ++i) {
        const int x=800+dx*int(i)/int(steps), y=600+dy*int(i)/int(steps);
        const Finger a{0,x,y}, b{1,x+200,y};
        if (i%2) r.frame({b,a});
        else r.frame({a,b});
    }
    r.frame({{1,1000+dx,600+dy}});
    r.frame({});
    std::printf("%u Hz scroll (%d,%d): wheel=%d pan=%d\n",hz,dx,dy,r.wheel,r.pan);
    CHECK(r.wheel==-dy/4 && r.pan==dx/4);
    CHECK(!r.left && !r.right && r.at(900,600));
}

void scrollLift(unsigned hz) {
    // A later second finger must not retarget the scroll to another window.
    const Finger a{0,400,600}, b{9,2000,600};
    Replay r(hz);
    r.frame({a});
    r.frame({b,a});
    CHECK(r.at(400,600) && r.accepted==3 && r.up==1 && !r.buttons);
    r.frame({{0,402,552},{9,2002,552}});
    r.frame({{9,2002,548},{0,402,548}});
    CHECK(r.wheel==13 && !r.pan && r.at(400,600));
    const unsigned before=r.accepted;
    r.frame({b});
    CHECK(r.pointer.waitingForLift());
    // The surviving contact disappears from the finger list for one scan.
    // It is still physically present in the palm mask.
    r.frame({},false,1u<<10);
    r.frame({b});
    r.frame({a,b});
    r.frame({});
    std::printf("%u Hz joined scroll: extra reports after first lift=%u, anchored=%d\n",
                hz,r.accepted-before,int(r.at(400,600)));
    CHECK(r.accepted==before && r.at(400,600) && !r.pointer.waitingForLift());
    r.frame({b});
    r.frame({});
    CHECK(r.left==2 && r.up==2 && !r.right && r.at(2000,600));
}

void fineDragToScroll(unsigned hz) {
    // Sweep both sides of the fine threshold up to the original slop.
    // The second finger lands as the panel rate changes. Reverse input order
    // on the next scan and verify that the first wheel delta survives.
    unsigned released=0, scrolled=0, anchored=0;
    for (int d=9; d<=32; ++d) {
        Replay r(hz);
        const int dir=d%2 ? 1 : -1;
        for (int i=0; i<=d; ++i) r.frame({{0,400+dir*i,600}});
        const int x=r.x, y=r.y;
        const Finger a{0,400+dir*d,600}, b{9,2000,600};
        r.hz=hz==60 ? 120 : 60;
        r.frame({b,a});
        released+=!r.buttons && r.up==1;
        const bool still=r.x==x && r.y==y;
        r.frame({{0,a.x,600-48*dir},{9,b.x,600-48*dir}});
        scrolled+=r.wheel==12*dir && !r.pan && !r.buttons;
        r.frame({b});
        r.frame({});
        anchored+=still && r.x==x && r.y==y;
        CHECK(r.left==1 && r.up==1 && !r.right && !r.buttons);
    }
    std::printf("%u Hz fine to scroll: released=%u/24 wheel=%u/24 anchored=%u/24\n",
                hz,released,scrolled,anchored);
    CHECK(released==24 && scrolled==24 && anchored==24);

    // Backpressure rejects the UP and its immediate retry during handoff.
    // The worker must drain it at the last fine position before horizontal pan.
    Replay queued(hz);
    for (int i=0; i<=10; ++i) queued.frame({{0,400+i,600}});
    queued.reject=2;
    queued.frame({{9,2000,600},{0,410,600}});
    const bool pending=queued.buttons==1 && !queued.reject && !queued.up;
    queued.flush();
    const bool drained=!queued.buttons && queued.up==1 && queued.at(410,600);
    queued.frame({{0,462,600},{9,2052,600}});
    queued.frame({});
    CHECK(pending && drained && queued.pan==13 && !queued.wheel && queued.at(410,600));

    // Crossing the full slop locks the owner even after a reversal back
    // inside the fine range. A second finger must not interrupt this drag.
    Replay locked(hz);
    for (int i=0; i<=33; ++i) locked.frame({{0,400+i,600}});
    locked.frame({{0,402,600}});
    locked.frame({{9,2000,600},{0,403,600}});
    CHECK(locked.buttons==1 && locked.at(403,600) && !locked.up);
    locked.frame({{9,2000,600}});
    locked.frame({});
    CHECK(locked.left==1 && locked.up==1 && !locked.right && locked.at(403,600));
}

void transitions(unsigned hz) {
    const Finger a{0,400,600}, b{9,600,600}, c{2,700,600};
    Replay pair(hz);
    pair.frame({a,b});
    pair.frame({});
    CHECK(!pair.left && pair.right==1 && pair.up==1 && pair.at(500,600));

    Replay joined(hz);
    joined.frame({a});
    joined.frame({b,a});
    joined.frame({a,b});
    joined.frame({});
    CHECK(joined.left==1 && joined.up==1 && !joined.right);

    Replay survivor(hz);
    survivor.frame({a,b});
    for (unsigned i=0; i<hz; ++i) survivor.frame({b});
    survivor.frame({});
    CHECK(!survivor.left && !survivor.right && !survivor.buttons);

    Replay moved(hz);
    moved.frame({a,b});
    moved.frame({b});
    moved.frame({{9,650,600}});
    moved.frame({});
    CHECK(!moved.left && !moved.right);

    Replay returned(hz);
    returned.frame({a,b});
    returned.frame({b});
    returned.frame({a,b});
    returned.frame({});
    CHECK(!returned.left && !returned.right);

    Replay staggeredLift(hz);
    staggeredLift.frame({a,b});
    staggeredLift.frame({b});
    staggeredLift.frame({});
    CHECK(!staggeredLift.left && staggeredLift.right==1 && staggeredLift.up==1);

    Replay pinch(hz);
    pinch.frame({a,b});
    pinch.frame({{0,350,600},{9,650,600}});
    pinch.frame({});
    CHECK(!pinch.left && !pinch.right && !pinch.pan && !pinch.wheel);

    Replay changed(hz);
    changed.frame({a,b});
    changed.frame({c,b});
    changed.frame({c});
    changed.frame({});
    CHECK(!changed.left && !changed.right);

    Replay malformed(hz);
    malformed.frame({a,b});
    malformed.frame({a,a});
    malformed.frame({a});
    malformed.frame({});
    CHECK(!malformed.left && !malformed.right);

    Replay drag(hz);
    drag.frame({a});
    drag.frame({{0,450,600}});
    drag.frame({b,{0,451,600}});
    CHECK(drag.buttons==1 && drag.at(451,600));
    drag.frame({a,b,c});
    CHECK(!drag.buttons && drag.at(451,600));
    drag.frame({c});
    drag.frame({});
    CHECK(drag.left==1 && drag.up==1 && !drag.right);

    Replay palm(hz);
    palm.frame({a,b});
    palm.frame({a},false,1u<<10);
    palm.frame({a});
    CHECK(palm.pointer.waitingForLift() && !palm.left && !palm.right);
    palm.frame({},true);
    palm.frame({a});
    palm.frame({});
    CHECK(palm.left==1 && palm.up==1 && !palm.right);
}

void failuresAndLid(unsigned hz) {
    const Finger a{0,400,500}, move{0,500,500}, next{0,600,500};
    Replay down(hz);
    down.rejectAt=2; // only the initial down
    down.frame({a});
    down.frame({move});
    down.frame({});
    CHECK(!down.left && !down.right && !down.buttons);

    Replay drag(hz);
    drag.frame({a});
    drag.reject=2; // motion and immediate release retry
    drag.frame({move});
    drag.flush();
    drag.frame({next});
    drag.frame({});
    CHECK(drag.left==1 && drag.up==1 && !drag.buttons);

    using namespace gaokun_standby;
    Replay lid(hz);
    TouchLidGate gate{};
    CHECK(gate.step(false)==TouchAction::Pass);
    lid.frame({a});
    lid.frame({move});
    CHECK(gate.step(true)==TouchAction::Release);
    lid.reject=3;
    lid.frame({},true);
    lid.flush();
    CHECK(lid.buttons==1 && gate.step(true)==TouchAction::Drop);
    lid.flush();
    CHECK(!lid.buttons && lid.up==1 && lid.at(500,500));
    CHECK(gate.step(false)==TouchAction::Pass);
    lid.frame({next});
    lid.frame({});
    CHECK(lid.left==2 && lid.up==2 && !lid.right);
}

void mixedRate() {
    // A one-second hold near the top left, then a rapid direction reversal
    // at the slop boundary. Count HID submissions as a work proxy only.
    Replay edge(60);
    edge.frame({{9,0,0}});
    const bool immediate=edge.buttons==1 && edge.at(0,0);
    const unsigned before=edge.attempts;
    for (unsigned hz : {60u,120u}) {
        edge.hz=hz;
        for (unsigned i=0; i<hz/2; ++i) {
            edge.flush();
            edge.frame({{9,int(i%2)*32,0}});
        }
    }
    const unsigned quiet=edge.attempts-before;
    const unsigned crossing=edge.tick;
    int delay=-1;
    unsigned errors=0;
    for (int x : {33,34,33,1,0,1,2,1,0}) {
        const unsigned sample=edge.tick;
        edge.frame({{9,x,0}});
        if (delay<0 && edge.x) delay=int((sample-crossing)*1000/120);
        errors+=!edge.at(x,0);
    }
    edge.hz=60;
    edge.frame({});
    std::printf("Mixed edge: first down same frame=%d, drag delay=%d ms, "
                "position errors=%u/9, stationary HID attempts=%u/90 frames\n",
                int(immediate),delay,errors,quiet);
    CHECK(immediate && !quiet && delay==0 && !errors && edge.up==1 && !edge.buttons);

    // Two IDs exchange positions without moving the centroid or changing
    // spread. Neither a crossed track nor a rapid reversal is a stationary tap.
    const Finger a{0,400,600}, b{9,600,600};
    Replay reorder(60);
    reorder.frame({a,b});
    reorder.hz=120;
    reorder.frame({b,a});
    reorder.frame({});
    CHECK(reorder.right==1 && reorder.up==1 && !reorder.left && reorder.at(500,600));

    Replay swap(60);
    swap.frame({a,b});
    swap.hz=120;
    swap.frame({b,a});
    swap.frame({{9,400,600},{0,600,600}});
    swap.frame({a,b});
    swap.frame({});
    CHECK(!swap.left && !swap.right && !swap.pan && !swap.wheel);

    Replay reverse(60);
    reverse.frame({a,b});
    reverse.tick+=2; // one scan lost before the first movement
    reverse.hz=120;
    reverse.frame({{9,600,552},{0,400,552}});
    CHECK(reverse.wheel==12 && !reverse.pan);
    reverse.frame({{0,400,648},{9,600,648}});
    CHECK(reverse.wheel==-12);
    reverse.hz=60;
    reverse.frame({b,a});
    reverse.frame({},true); // loss or lid closure, physical UP omitted
    CHECK(!reverse.wheel && !reverse.buttons && !reverse.right && !reverse.left);
    reverse.frame({b});
    CHECK(reverse.buttons==1 && reverse.at(600,600));
    reverse.frame({});
    CHECK(reverse.left==1 && reverse.up==1 && !reverse.buttons);

    // Lose the owner and both release attempts. Worker wakeups must drain
    // the UP without handing the drag to an unrelated contact.
    Replay lost(120);
    lost.frame({b});
    lost.frame({{9,700,600}});
    lost.hz=60;
    lost.reject=2;
    lost.frame({a});
    CHECK(lost.buttons==1 && lost.pointer.waitingForLift());
    lost.flush();
    lost.frame({a});
    CHECK(!lost.buttons && lost.left==1 && lost.up==1 && lost.at(700,600));
    lost.frame({},true);
    lost.hz=120;
    lost.frame({a});
    lost.frame({});
    CHECK(lost.left==2 && lost.up==2 && !lost.buttons && !lost.pointer.waitingForLift());
}
} // namespace

int main() {
    for (unsigned hz : {60u,120u}) {
        precision(hz);
        fineDrag(hz);
        scroll(hz,0,-120);
        scroll(hz,0,120);
        scroll(hz,120,0);
        scroll(hz,-120,0);
        scrollLift(hz);
        fineDragToScroll(hz);
        transitions(hz);
        failuresAndLid(hz);
    }
    mixedRate();
    std::printf("tdrag failures=%u\n",failures);
    return failures ? 1 : 0;
}
