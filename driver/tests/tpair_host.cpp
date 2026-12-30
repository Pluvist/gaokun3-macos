// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -Wall -Wextra -Werror -Iboard/gaokun3/native tests/tpair_host.cpp -o tpair
#include "GaokunTouchPointer.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

GaokunTouchStats gTouch{};

namespace {
struct Finger { int id, x, y; };
struct Replay {
    gaokun::TouchPointer pointer{};
    unsigned hz, tick=0, reports=0, left=0, right=0, up=0, held=0, scroll=0;
    int x=-1, y=-1;
    explicit Replay(unsigned rate) : hz(rate) { pointer.configure(true); }

    void frame(std::initializer_list<Finger> fingers, unsigned palms=0, bool cancel=false) {
        int id[10]{}, xs[10]{}, ys[10]{};
        unsigned n=0;
        for (const Finger &f : fingers) {
            assert(n<10);
            id[n]=f.id;
            xs[n]=gaokun::project(f.x,2559,30480);
            ys[n]=gaokun::project(f.y,1599,20320);
            ++n;
        }
        pointer.frame(n,id,xs,ys,uint64_t(tick)*1000/hz,cancel,
            [this](const uint8_t *b,unsigned len) {
                assert(len==7 && b[0]<=2);
                ++reports;
                if (b[0]!=held) {
                    left+=b[0]==1;
                    right+=b[0]==2;
                    up+=b[0]==0;
                    held=b[0];
                }
                x=b[1]+256*b[2];
                y=b[3]+256*b[4];
                scroll+=bool(b[5] || b[6]);
                return true;
            },palms);
        ++tick;
    }
    bool at(int px,int py) const { return x==px*32767/2559 && y==py*32767/1599; }
    void released() const { assert(!held && up==left+right && !pointer.waitingForLift()); }
};

void controls(unsigned hz) {
    const Finger a{0,800,600}, b{9,1000,600};
    for (int d : {0,1,8,16,17,24,31,32,33,100,200}) {
        Replay tap(hz);
        tap.frame({a,{9,800+d,600}});
        tap.frame({{9,800+d+4,603},{0,804,603}});
        tap.frame({{9,800+d,600}});
        tap.frame({});
        tap.released();
        assert(tap.right==1 && !tap.left && !tap.scroll && tap.at(800+d/2,600));
    }
    // Keep small jitter, parallel translation, one moving contact and
    // perpendicular motion ending on the bisector inside the tap envelope.
    for (int i=0;i<4;++i) {
        Replay tap(hz);
        tap.frame({a,{9,816,600}});
        if (i==0) tap.frame({{9,800,600},{0,816,600}});
        if (i==1) tap.frame({{9,846,600},{0,830,600}});
        if (i==2) tap.frame({{9,816,600},{0,825,600}});
        if (i==3) tap.frame({{9,808,618},{0,808,582}});
        tap.frame({});
        tap.released();
        assert(tap.right==1 && !tap.left && !tap.scroll && tap.at(808,600));
    }
    // The projection must also handle a zero-length axis and the longest
    // possible diagonal, including contacts in reversed report order.
    for (int edge : {0,1}) {
        Replay diagonal(hz);
        const Finger p{0,0,0}, q{254,2559*edge,1599*edge};
        diagonal.frame({p,q});
        diagonal.frame({q,{0,12,16}});
        diagonal.frame({});
        diagonal.released();
        assert(diagonal.right==1 && !diagonal.left && !diagonal.scroll);
        assert(diagonal.at(q.x/2,q.y/2));
    }
    Replay scroll(hz);
    scroll.frame({a,{9,824,600}});
    scroll.frame({{9,802,601},{0,823,599}});
    scroll.frame({{0,823,551},{9,802,553}});
    scroll.frame({});
    scroll.released();
    assert(scroll.scroll && !scroll.left && !scroll.right && scroll.at(812,600));
    // A stationary thumb and moving peer should neither steer the cursor
    // nor convert a pinch to a click, whichever contact lifts first.
    for (bool thumbFirst : {false,true}) {
        Replay pinch(hz);
        pinch.frame({a,b});
        for (int x : {1004,1016,1033,1050,1096}) pinch.frame({{9,x,600},a});
        pinch.frame({thumbFirst?Finger{9,1096,600}:a});
        pinch.frame({});
        pinch.released();
        assert(!pinch.left && !pinch.right && !pinch.scroll && pinch.at(900,600));
    }
    for (int d : {17,32,33,100,1200}) {
        Replay drag(hz);
        drag.frame({a});
        drag.frame({{0,840,600}});
        const Finger follower{9,840+d,600};
        drag.frame({follower,{0,841,600}});
        assert(drag.held==1 && drag.at(841,600));
        drag.frame({follower});
        assert(!drag.held && drag.up==1 && drag.pointer.waitingForLift());
        const unsigned before=drag.reports;
        drag.frame({{9,840+d,650}});
        drag.frame({},1u<<10);
        drag.frame({follower});
        drag.frame({});
        drag.released();
        assert(drag.reports==before && drag.at(841,600) && drag.left==1 && !drag.right);
        drag.frame({follower});
        drag.frame({});
        drag.released();
        assert(drag.left==2 && !drag.right && drag.at(follower.x,follower.y));
    }
    Replay palm(hz);
    palm.frame({a,b});
    palm.frame({a},1u<<10);
    palm.frame({a});
    palm.frame({});
    palm.released();
    assert(!palm.left && !palm.right);
    Replay pen(hz);
    pen.frame({a,b});
    pen.frame({},0,true);
    pen.released();
    assert(!pen.left && !pen.right);
}

unsigned crossing(unsigned hz) {
    unsigned cases=0, clicks=0;
    for (int d : {17,20,24,28,31,32,33,48,96,200})
    for (bool vertical : {false,true})
    for (bool reorder : {false,true})
    for (bool reverse : {false,true})
    for (bool split : {false,true}) {
        Replay r(hz);
        const int dx=vertical?0:d, dy=vertical?d:0;
        const Finger a{0,800,600}, b{9,800+dx,600+dy};
        const Finger c{0,b.x,b.y}, e{9,a.x,a.y};
        r.frame({a,b});
        if (reorder) r.frame({e,c});
        else r.frame({c,e});
        if (reverse) r.frame({b,a});
        if (split) r.frame({reverse?a:c});
        r.frame({});
        r.released();
        assert(!r.left && !r.scroll && r.at(800+dx/2,600+dy/2));
        clicks+=r.right;
        ++cases;
    }
    std::printf("%u Hz: pair exchanges=%u unintended right clicks=%u\n",hz,cases,clicks);
    return clicks;
}

// The same exchange can have a small common drift. Adding a one-pixel
// perpendicular shift to a 16 px exchange must not turn jitter into a
// gesture. Moving the midpoint along a 20 px exchange must not arm a tap.
unsigned drift(unsigned hz) {
    unsigned cases=0, missed=0, extra=0;
    for (int d : {8,12,16,17,20,24})
    for (int offset : {-6,-4,0,4,6})
    for (int normal : {-12,-1,0,1,12})
    for (bool vertical : {false,true})
    for (bool split : {false,true}) {
        // Only pairs that each pass the original bisector, with both
        // tracks still inside their own 32 px landing radius.
        if (2*offset>=d || -2*offset>=d) continue;
        if ((d+offset)*(d+offset)+normal*normal>32*32 ||
            (d-offset)*(d-offset)+normal*normal>32*32) continue;
        auto point=[vertical](int id,int along,int across) {
            return Finger{id,800+(vertical?across:along),600+(vertical?along:across)};
        };
        Replay r(hz);
        r.frame({point(9,d,0),point(0,0,0)});
        const Finger a=point(0,d+offset,normal), b=point(9,offset,normal);
        r.frame({a,b});
        if (split) r.frame({b});
        r.frame({});
        r.released();
        assert(!r.left && !r.scroll && r.right<=1);
        assert(r.at(800+(vertical?0:d/2),600+(vertical?d/2:0)));
        if (d<=16) missed+=r.right!=1;
        else extra+=r.right;
        ++cases;
    }
    std::printf("%u Hz: translated pairs=%u missed taps=%u extra clicks=%u\n",hz,cases,missed,extra);
    return missed+extra;
}
} // namespace

int main() {
    unsigned clicks=0;
    for (unsigned hz : {60u,120u}) {
        controls(hz);
        clicks+=crossing(hz);
        clicks+=drift(hz);
    }
    return clicks?1:0;
}
