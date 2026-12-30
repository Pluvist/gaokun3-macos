// SPDX-License-Identifier: BSD-2-Clause-Patent
// Production SPI projection, TouchPointer and seven-byte HID delivery. A
// synthetic title-bar drag may run much longer than a tap or long press.
#include "GaokunTouchPointer.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
GaokunTouchStats gTouch{};
namespace {
struct Tip { int id,x,y; };
struct Trace {
    gaokun::TouchPointer pointer{};
    unsigned hz, reports=0, downs=0, ups=0, lose=0;
    int x=-1,y=-1;
    uint64_t nanos=(uint64_t(1)<<32)*1000000-120000000;
    bool left=false;
    explicit Trace(unsigned rate,bool recovery=true) : hz(rate) { pointer.configure(true,recovery); }
    bool send(const uint8_t *p,unsigned n) {
        if(lose){--lose;return false;}
        assert(n==pianotouch::kPointerBytes && p[0]<=1 && !p[5] && !p[6]);
        if(p[0]!=left){if(p[0])++downs;else ++ups;}
        left=p[0];
        x=((p[1]+256*p[2])*2559+16383)/32767;
        y=((p[3]+256*p[4])*1599+16383)/32767;
        ++reports;
        return true;
    }
    void sample(std::initializer_list<Tip> tips,unsigned palms=0,bool cancel=false) {
        int ids[3]{},xs[3]{},ys[3]{};
        unsigned n=0;
        for(const auto &t:tips) {
            assert(n<3);
            ids[n]=t.id;
            xs[n]=gaokun::project(t.x,2559,30480);
            ys[n]=gaokun::project(t.y,1599,20320);
            ++n;
        }
        pointer.frame(n,ids,xs,ys,nanos/1000000,cancel,
            [this](const uint8_t *p,unsigned len){return send(p,len);},palms);
        nanos+=1000000000/hz;
    }
    void check(int xx,int yy) const {
        assert(left && downs==1 && !ups && x==xx && y==yy);
    }
};
void drag(unsigned rate,int dx,int dy) {
    Trace t(rate);
    const int x=dx<0?2559:0,y=dy<0?1599:32;
    t.sample({{2,x,y}});
    t.check(x,y);
    for(unsigned i=0;i<rate*3;++i)t.sample({{2,x,y}});
    assert(t.reports==2);
    t.sample({{2,x+dx*3,y+dy*3}});
    t.check(x,y);
    // The moving owner changes list index on the same report a peer joins.
    t.sample({{8,555,548},{2,x+dx*9,y+dy*9}});
    t.check(x+dx*9,y+dy*9);
    for(int i=10;i<=1500;++i) {
        t.sample({{2,x+i*dx,y+i*dy}});
        t.check(x+i*dx,y+i*dy);
    }
    for(int i=1500;i>=0;--i) {
        t.sample({{2,x+i*dx,y+i*dy}});
        t.check(x+i*dx,y+i*dy);
    }
    t.sample({});
    assert(!t.left && t.ups==1 && t.downs==1 && t.x==x && t.y==y);
}
}
int main() {
    for(unsigned rate:{60U,120U}) {
        for(int dx:{-1,0,1})for(int dy:{-1,0,1})if(dx||dy)drag(rate,dx,dy);
        // Round-trip every pixel on both axes, including all four corners.
        for(int p=0;p<2560;++p) {
            const int y=p%1600;
            Trace t(rate);
            t.sample({{9,p,y}});
            t.check(p,y);
            t.sample({{9,2559-p,1599-y}});
            t.check(2559-p,1599-y);
            t.sample({});
            assert(t.ups==1 && !t.left);
        }
        Trace old(rate,false);
        old.sample({{0,100,100}});old.sample({{0,110,100}});
        old.check(100,100); // original path kept its old slop
        old.sample({});
        Trace lost(rate);
        lost.sample({{0,100,100}});
        lost.sample({{0,110,100}});
        lost.check(110,100);
        lost.lose=2;
        lost.sample({});
        assert(lost.pointer.flushRelease([&](const uint8_t *p,unsigned n){return lost.send(p,n);}));
        assert(!lost.left && lost.ups==1);
        Trace cancel(rate);
        cancel.sample({{0,400,300}});
        cancel.sample({{0,500,300}});
        cancel.sample({{1,800,700}},2);
        assert(!cancel.left && cancel.ups==1 && cancel.pointer.waitingForLift());
        cancel.sample({{1,870,705}});
        assert(!cancel.left && cancel.downs==1);
        cancel.sample({});
        assert(!cancel.pointer.waitingForLift());
    }
    puts("PASS 16 long title-bar drags at 60/120 Hz, 5120 axis round trips, lift retry, palm cancel");
}
