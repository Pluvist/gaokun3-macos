// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run via tnative_spi.py. Inject post-tracker GkContact frames, capture send().
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include "GaokunTouchPointer.h"
#include "Himax/GaokunHimaxFilter.h"
#include "Himax/GaokunTouchPitchPalm.h"
#include "Himax/HimaxFrame.h"

// Only bindPanel needs IOKit. It is compiled but never invoked.
struct OSString { const char *getCStringNoCopy(); void release(); };
struct IOService {
    static IOService *serviceMatching(const char *), *getMatchingServices(IOService *);
    IOService *getNextObject();
    OSString *copyProperty(const char *);
    bool setProperty(const char *, OSString *);
    void release();
};
#define OSDynamicCast(T,p) static_cast<T *>(p)
#define OSSafeReleaseNULL(p) do { if(p) (p)->release(); (p)=nullptr; } while(0)
#include "GaokunDigitizer.h"

GaokunTouchStats gTouch{};
static unsigned scans, reports, pointerReports, failed, activity;
static FILE *trace;
void gaokun_input_activity() { ++activity; }
void absolutetime_to_nanoseconds(uint64_t t,uint64_t *ns) { *ns=t; }
#define EGO_PEN_HAS_PALM_SNAPSHOT 1
namespace ego_pen {
gaokun::touch_opt::StylusPalmState pen{};
void notePalmBlocked() {}
void palmSnapshot(gaokun::touch_opt::StylusPalmState &s) { s=pen; }
}

namespace {
static_assert(gaokun::himax::kPanelSizeX==2560 && gaokun::himax::kPanelSizeY==1600);
static_assert(gaokun::touch_opt::kPanelWidthPx==2560 && gaokun::touch_opt::kPanelHeightPx==1600);
static_assert(pianotouch::kScreenSlots==10 && pianotouch::kScreenReportBytes==61);
static_assert(pianotouch::kScreenPhysW==2660 && pianotouch::kScreenPhysH==1663);

// Independent integer reference anchored at the left edge, center and right edge.
int pixelX(int x) {
    x=x<0?0:x>2559?2559:x;
    if(!gTouch.panelPitch)return x;
    const bool boe=gTouch.panelPitch==1;
    const int origin=x<=426?0:x>=2134?2560:1280;
    const int pitch=origin==1280?(boe?126:129):(boe?132:126);
    return (origin*128+(x-origin)*pitch+64)/128;
}

struct Replay {
    gaokun::Digitizer digitizer{};
    gaokun::TouchPointer pointer{};
    gaokun::touch_opt::StylusPalmFilter palmFilter{};
    gaokun::himax::TrackFilter filters[10]{};
    bool active=false, inFanWindow=false;
    const bool native;
    unsigned filterOn=0, sent=0, reject=0, attempts=0;
    unsigned left=0, right=0, up=0;
    uint8_t last=0, hid[61]{}, previous[61]{};
    explicit Replay(bool mode=true) : native(mode) { pointer.configure(true); }
    uint64_t mach_absolute_time() const { return uint64_t(scans)*1000000000/120; }

    bool send(const uint8_t *b,unsigned len) {
        assert(native ? (len==61 && b[0]==1) : (len==7 && b[0]<=2));
        for(unsigned i=0;native && i<10;++i) {
            const auto *p=b+1+6*i;
            if(!p[1])assert(!p[0] && !p[2] && !p[3] && !p[4] && !p[5]);
            else assert(p[1]==i+1 && (p[0]==4 || p[0]==7 || p[0]==15) && p[3]<128 && p[5]<128);
        }
        // Zero starts a scan. A nonzero tag records length and failed attempts.
        ++attempts;
        assert(std::fputc(int(len)|(reject?128:0),trace)!=EOF);
        assert(std::fwrite(b,1,len,trace)==len);
        if(reject) { --reject; ++failed; return false; }
        std::memcpy(previous,hid,len);
        std::memcpy(hid,b,len);
        if(native)++reports;
        else {
            if(last!=b[0]) {
                assert(!last || !b[0]);
                left+=b[0]==1;
                right+=b[0]==2;
                up+=!b[0];
            }
            last=b[0];
            ++pointerReports;
        }
        ++sent;
        return true;
    }
#include "dispatch.inc"
    unsigned scan(const GkContact *track=nullptr,int count=0) {
        assert(count>=0 && count<=10 && (track || !count));
        assert(std::fputc(0,trace)==0);
        ++scans;
        sent=attempts=0;
        gTouch.scanStart=mach_absolute_time();
        flushRelease(); // worker wakeup, including when no tips remain
        auto *touch=this;
#include "route.inc"
        return sent;
    }
    void check(unsigned slot,int flags,int x,int y,const uint8_t *report=nullptr) const {
        const auto *p=(report?report:hid)+1+slot*6;
        assert(p[0]==flags && p[1]==slot+1);
        assert(p[2]+256*p[3]==pixelX(x)*32767/2559);
        assert(p[4]+256*p[5]==(y<0?0:y>1599?1599:y)*32767/1599);
    }
    void checkPointer(int buttons,int x,int y) const {
        assert(!native && hid[0]==buttons && !hid[5] && !hid[6]);
        assert(hid[1]+256*hid[2]==pixelX(x)*32767/2559);
        assert(hid[3]+256*hid[4]==y*32767/1599);
    }
};

void perimeter(bool panelAxes) {
    Replay r;
    r.digitizer.router.panelAxes=panelAxes;
    int lastX=-1,lastY=-1;
    auto step=[&](int x,int y) {
        const GkContact p{x,y,10,false};
        const unsigned expected=unsigned(pixelX(x)!=lastX || y!=lastY);
        const unsigned prior=activity;
        assert(r.scan(&p,1)==expected && activity==prior+expected);
        r.check(0,7,x,y);
        lastX=pixelX(x);
        lastY=y;
    };
    for(int x=0;x<2560;++x)step(x,0);
    for(int y=1;y<1600;++y)step(2559,y);
    for(int x=2558;x>=0;--x)step(x,1599);
    for(int y=1598;y>=0;--y)step(0,y);
    const GkContact same{0,0,10,false};
    for(unsigned n=1;n<=16;++n)assert(r.scan(&same,1)==unsigned(n%8==0));
    assert(r.scan()==1);
    r.check(0,4,0,0);
    assert(!r.active && r.scan()==0 && pianotouch::nativeIdle(r.digitizer.router));
    // Defensive clamp only. Real HX solver output is already in range.
    const GkContact lo{-1,1600,1,false}, hi{2560,-1,1,false};
    assert(r.scan(&lo,1)==1);
    r.check(0,7,0,1599);
    assert(r.scan(&hi,1)==1);
    r.check(0,7,2559,0);
    assert(r.scan()==1);
    r.check(0,4,2559,0);
}

void reorder() {
    Replay r;
    GkContact c[10]{};
    for(int i=0;i<10;++i)c[i]={64+250*i,50+150*i,10-i,false};
    assert(r.scan(c,10)==1);
    for(int i=0;i<5;++i) {
        auto tmp=c[i]; c[i]=c[9-i]; c[9-i]=tmp;
    }
    assert(r.scan(c,10)==0);
    for(int i=0;i<10;++i) {
        ++c[i].y;
        assert(r.scan(c,10)==1);
        for(int j=0;j<10;++j)r.check(9-j,7,c[j].x,c[j].y);
    }
    assert(r.scan(c+1,9)==1);
    r.check(9,4,c[0].x,c[0].y);
    c[0]={0,1599,1,false};
    assert(r.scan(c,10)==1);
    r.check(9,7,0,1599);
    // The first nine slots lift together. The only surviving tip is still in
    // slot 10, even though the next frame contains a single contact.
    assert(r.scan(c,1)==1);
    for(int i=1;i<10;++i)r.check(9-i,4,c[i].x,c[i].y);
    r.check(9,7,0,1599);
    for(int i=1;i<=8;++i)assert(r.scan(c,1)==unsigned(i==8));
    for(int i=0;i<9;++i)assert(!r.hid[2+i*6]);
    r.check(9,7,0,1599);
    --c[0].y;
    assert(r.scan(c,1)==1);
    r.check(9,7,0,1598);
    assert(r.scan()==1 && r.digitizer.router.downs==11 && r.digitizer.router.ups==11);
    r.check(9,4,0,1598);
}

void slowEdge(int axis,bool high) {
    Replay r;
    r.filterOn=1;
    const int end=high?(axis?1599:2559):0;
    int prior=-1;
    for(int d=80;d>=-128;--d) {
        const int v=end+(high?-1:1)*(d<0?0:d);
        const GkContact p{axis?1280:v,axis?v:800,4,false};
        const unsigned sent=r.scan(&p,1);
        assert(sent<=1 && (d!=80 || sent==1));
        const auto *a=r.hid+3+axis*2;
        const int now=a[0]+256*a[1];
        assert(r.hid[1]==7 && (prior<0 || (high?now>=prior:now<=prior)));
        prior=now;
    }
    r.check(0,7,axis?1280:end,axis?end:800);
    assert(r.scan()==1 && !r.filters[3].active);
    const GkContact fresh{1200,500,4,false};
    assert(r.scan(&fresh,1)==1);
    r.check(0,7,1200,500);
}

void cancellation() {
    for(int mode=0;mode<3;++mode) {
        Replay r;
        GkContact c[]={{0,1599,1,false},{2559,0,9,false}};
        assert(r.scan(c,2)==1);
        if(mode==0)c[1].palm=true;
        else c[1].id=mode==1?1:0;
        assert(r.scan(c,2)==2);
        assert(r.previous[1]==15 && r.previous[7]==15);
        r.check(0,4,0,1599);
        r.check(1,4,2559,0);
        if(mode==0)assert(r.scan(c,1)==0);
        assert(r.scan()==0 && r.scan(c,1)==1);
        r.check(0,7,0,1599);
    }
}

// Reordered tracks, a lost move and an unavailable HID sink during final UP.
// A queued lift must precede resumed tips and keep the missing track's slot.
void retryTen() {
    Replay r;
    GkContact c[10]{};
    for(int i=0;i<10;++i)c[i]={250*i,150*i,i+1,false};
    assert(r.scan(c,10)==1);
    for(int i=0;i<5;++i) {
        auto tmp=c[i]; c[i]=c[9-i]; c[9-i]=tmp;
    }
    const unsigned start=activity;
    ++c[0].y;
    r.reject=1;
    assert(r.scan(c,10)==1 && r.attempts==2 && activity==start+1);
    r.check(9,7,c[0].x,c[0].y);
    ++c[9].y;
    r.reject=3; // move, retry, precautionary lift
    assert(r.scan(c,10)==0 && r.attempts==3 && activity==start+2);
    assert(r.digitizer.delivery.retry && r.digitizer.recovering);
    assert(r.scan(c+1,9)==2 && r.attempts==2 && activity==start+3);
    for(int i=0;i<10;++i) {
        r.check(9-i,4,c[i].x,c[i].y,r.previous);
        if(i)r.check(9-i,7,c[i].x,c[i].y);
    }
    assert(!r.hid[56] && !r.digitizer.delivery.retry && !r.digitizer.recovering);
    r.reject=3; // last UP, immediate retry, first idle wakeup
    assert(r.scan()==0 && r.attempts==2 && !r.active && r.digitizer.delivery.retry);
    const unsigned quiet=activity;
    assert(r.scan()==0 && r.attempts==1 && r.digitizer.delivery.retry);
    assert(r.scan()==1 && r.attempts==1 && !r.digitizer.delivery.retry);
    for(int i=1;i<10;++i)r.check(9-i,4,c[i].x,c[i].y);
    assert(!r.hid[56] && r.scan()==0 && !r.attempts && activity==quiet);
}

#if GK3_MAIN
int thirdId(int a,int b) {
    for(int id=1;;++id) if(id!=a && id!=b) return id;
}

// One established drag peer becomes hidden inside the pen fan. Turning
// palm rejection off while it misses a scan must neither count it as a
// third finger nor let it start another click before a physical lift.
unsigned hiddenPeer() {
    unsigned cases=0, extra=0, premature=0, missedFresh=0;
    for(int peer=1;peer<=10;++peer) for(int owner=1;owner<=10;++owner) {
        if(peer==owner) continue;
        const int third=thirdId(owner,peer);
        const GkContact start{400,600,owner,false}, drag{480,600,owner,false};
        const GkContact b{2100,800,peer,false}, miss{2100,800,peer,false,true};
        const GkContact c{1100,600,third,false}, both[]{drag,b}, rolling[]{miss,c,drag};
        for(bool join : {false,true}) for(bool retry : {false,true}) {
            Replay r(false);
            assert(r.scan(&start,1)==2 && r.scan(&drag,1)==1);
            assert(!r.scan(both,2) && r.left==1 && !r.up);
            auto &pen=ego_pen::pen;
            pen.enabled=pen.poseValid=true;
            pen.stylusX=b.x; pen.stylusY=b.y; pen.sinceRangeMs=0;
            assert(!r.scan(both,2) && r.palmFilter.fanRejects==1 && r.last==1);
            pen={};
            if(join) {
                r.scan(rolling,3);
                premature+=!r.last || r.up!=0;
            }
            const bool pressed=r.last==1;
            r.reject=retry && pressed?3:0; // UP, immediate retry and next wakeup
            r.scan(&miss,1);
            if(pressed) {
                assert(r.attempts==(retry?2u:1u) && r.up==unsigned(!retry));
                r.checkPointer(retry?1:0,480,600);
            }
            r.scan(&b,1);
            r.scan(&b,1);
            r.scan();
            extra+=r.left!=1 || r.right || r.up!=1;
            assert(!r.last && !r.reject && r.left+r.right==r.up);
            const unsigned prior=r.left;
            r.scan(&b,1);
            r.scan();
            missedFresh+=r.left!=prior+1 || r.left!=r.up;
            ++cases;
        }
    }
    std::printf("pitch=%u hidden peers=%u extra clicks=%u premature UP=%u missed fresh=%u\n",
                unsigned(gTouch.panelPitch),cases,extra,premature,missedFresh);
    return extra+premature+missedFresh;
}

// A missed HX slot outlives pen withdrawal. A different slot can make the
// route active again before the old slot times out. Count accepted HID edges.
unsigned pointerHandoff() {
    unsigned cases=0, earlyUp=0, phantom=0, lostPair=0;
    for(int id=1;id<=10;++id) for(int peer=1;peer<=10;++peer) {
        if(id==peer) continue;
        const int third=thirdId(id,peer);
        const GkContact a{400,600,id,false}, held{400,600,id,false,true};
        const GkContact b{900,600,peer,false}, wrist{900,600,peer,true};
        const GkContact c{1300,600,third,false};
        auto withdraw=[&](Replay &r) {
            assert(r.scan(&a,1)==2 && r.left==1);
            ego_pen::pen.enabled=true;
            ego_pen::pen.sinceTipMs=199;
            assert(r.scan(&a,1)==1 && !r.active && r.up==1);
            ego_pen::pen.sinceTipMs=200; // expire withdrawal, keep rejection enabled
        };
        Replay one(false);
        withdraw(one);
        const GkContact first[]{held,b}, next[]{b,held};
        assert(one.scan(first,2)==2 && one.left==2 && one.up==1);
        one.checkPointer(1,900,600);
        one.scan(next,2);
        earlyUp+=one.last!=1 || one.up!=1;
        one.scan();
        assert(one.left==2 && !one.right && one.up==2 && !one.last);

        Replay palm(false);
        withdraw(palm);
        const GkContact rest[]{wrist,held};
        assert(!palm.scan(rest,2) && palm.active);
        palm.scan(rest,2);
        palm.scan();
        phantom+=palm.left!=1 || palm.right || palm.up!=1;
        const unsigned prior=palm.left;
        assert(palm.scan(&a,1)==2 && palm.left==prior+1);
        assert(palm.scan()==1 && palm.left==palm.up);

        Replay pair(false);
        withdraw(pair);
        const GkContact both[]{b,held,c}, reversed[]{c,b,held};
        pair.scan(both,3);
        pair.scan(reversed,3);
        pair.scan(&b,1);
        pair.scan();
        lostPair+=pair.left!=1 || pair.right!=1 || pair.up!=2;
        ++cases;
    }
    ego_pen::pen={};
    // A live owner and its actual peer may both bridge a miss. A held
    // survivor must also keep the three-finger cancellation in force.
    const GkContact a{400,600,1,false}, b{900,600,2,false}, c{1300,600,3,false};
    const GkContact holdA{400,600,1,false,true}, holdB{900,600,2,false,true};
    const GkContact two[]{a,b}, heldPair[]{holdB,holdA}, three[]{a,b,c};
    Replay live(false);
    assert(live.scan(&a,1)==2 && !live.scan(&holdA,1) && live.last==1);
    assert(live.scan()==1 && live.left==1 && live.up==1);
    live.scan(two,2);
    live.scan(heldPair,2);
    live.scan(two,2);
    live.scan();
    assert(live.right==1 && live.up==2);
    live.scan(three,3);
    live.scan(&holdA,1);
    assert(live.pointer.waitingForLift() && !live.scan(&a,1));
    live.scan();
    assert(!live.pointer.waitingForLift() && live.left==1 && live.up==2);
    std::printf("pitch=%u handoffs=%u early UP=%u phantom clicks=%u missing right clicks=%u\n",
                unsigned(gTouch.panelPitch),cases,earlyUp,phantom,lostPair);
    return earlyUp+phantom+lostPair;
}

// Mode is selected at device start. Replay the same sparse tracks through two
// instances to catch either an empty pointer array or a native slot renumber.
void sparseFan(bool native) {
    Replay r(native);
    auto &pen=ego_pen::pen;
    pen.enabled=pen.poseValid=true;
    pen.stylusX=2100; pen.stylusY=800; pen.sinceRangeMs=0;
    const GkContact wrist{2100,800,10,false}, palm{1200,400,5,true};
    const GkContact first[]{wrist,palm,{427,1599,7,false}};
    assert(r.scan(first,3)==(native?1u:2u));
    if(native) {
        r.check(0,7,427,1599);
        assert(!r.hid[8] && r.digitizer.router.maxFingers==1);
    } else r.checkPointer(1,427,1599);
    GkContact moved[]={{0,1599,7,false},wrist,palm};
    for(int y=1599;y>=1598;--y) {
        moved[0].y=y;
        assert(r.scan(moved,3)==1);
        if(native)r.check(0,7,0,y);
        else r.checkPointer(1,0,y);
    }
    // Only the rejected wrist remains. Cancel once, suppress until a real lift.
    const unsigned before=activity;
    assert(r.scan(&wrist,1)==(native?2u:1u));
    if(native) {
        r.check(0,15,0,1598,r.previous);
        r.check(0,4,0,1598);
    } else r.checkPointer(0,0,1598);
    assert(!r.active && !r.scan(&wrist,1) && !r.scan() && activity==before);
    pen={};
    assert(r.scan(&wrist,1)==(native?1u:2u));
    if(native)r.check(0,7,2100,800);
    else r.checkPointer(1,2100,800);
    assert(r.scan()==1 && !r.active);
}

void fan() {
    Replay r;
    const GkContact c[]={{2100,800,8,false},{100,800,2,false}};
    auto &pen=ego_pen::pen;
    pen.enabled=pen.poseValid=true;
    pen.stylusX=2100; pen.stylusY=800; pen.sinceRangeMs=0;
    assert(r.scan(c,2)==1 && !r.hid[8]);
    r.check(0,7,100,800);
    assert(r.scan(c,2)==0);
    pen.sinceRangeMs=800;
    assert(r.scan(c,2)==1 && !r.hid[8]); // refresh survivor, keep wrist withdrawn
    r.check(0,7,100,800);
    pen.tipDown=true;
    assert(r.scan(c,2)==2 && r.previous[1]==15 && !r.active);
    r.check(0,4,100,800);
    pen={};
    assert(r.scan()==0);
}
#endif
} // namespace

int main(int argc,char **argv) {
    assert(argc==2);
    trace=std::fopen(argv[1],"wb");
    assert(trace);
    unsigned errors=0;
    for(unsigned pitch=0;pitch<=(GK3_MAIN?2u:0u);++pitch) {
        gTouch.panelPitch=pitch;
        perimeter(false);
        perimeter(true);
        reorder();
        for(int axis=0;axis<2;++axis) {
            slowEdge(axis,false);
            slowEdge(axis,true);
        }
        cancellation();
        retryTen();
#if GK3_MAIN
        fan();
        sparseFan(true);
        sparseFan(false);
        errors+=pointerHandoff();
        errors+=hiddenPeer();
#endif
    }
    assert(std::fclose(trace)==0);
    if(errors) return 1;
    std::printf("PASS GK3_MAIN=%d scans=%u native=%u pointer=%u rejected=%u activity=%u\n",
                GK3_MAIN,scans,reports,pointerReports,failed,activity);
}
