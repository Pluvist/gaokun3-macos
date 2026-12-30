// SPDX-License-Identifier: GPL-2.0-only
// Synthetic HX83121A frames. Build with the generated solver and HimaxFrame.c.
// Timestamps are scan starts. No wall clock or host sleep is involved.
#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "HimaxFrame.h"
#include "hx-algo.h"

static struct hx_algo a;
static struct GkContact c[10];
static uint64_t now, last, digest;
static unsigned seq, seed;
static int n;
enum { FW = 2 + HX_PIXELS, N = 12 };
static const unsigned irregular[] = {
    7300000, 9300000, 8000000, 8700000, 7800000, 8800000,
    7600000, 9100000, 7100000, 9600000, 8100000, 8550000
};

static unsigned delta(int mode, unsigned i)
{
    if (mode == 4) return irregular[i % N] * ((i / 3) % 2 ? 2 : 1);
    if (mode >= 2) return irregular[i % N] * (mode == 2 ? 1 : 2);
    unsigned hz = mode ? 60 : 120;
    return (unsigned)(((uint64_t)i+1)*1000000000/hz - (uint64_t)i*1000000000/hz);
}

static int noise(void)
{
    seed = 1664525u*seed + 1013904223u;
    return (int)((seed >> 16) % 41) - 20;
}

static void spot(uint16_t *w, int x, int y, int strength)
{
    assert(x >= 0 && x < HX_COLS-1 && y >= 0 && y < HX_ROWS-1);
    for (int i=0; i<4; i++) w[2+(y+i/2)*HX_COLS+x+i%2] += strength-50*i;
}

static int scan_near(unsigned dt, int x, int y, int px, int py, int hint, int weak)
{
    uint16_t w[5132/2] = {0xa55a};
    for (int i=2; i<FW; ++i) w[i] = 0x7ffe + noise();
    if (x >= 0) spot(w,x,y,weak ? 750 : 1800);
    if (px >= 0) spot(w,px,py,1800);
    w[FW+9] = ++seq;
    w[FW+54] = w[FW+55] = (x >= 0 || px >= 0 || hint) ? 0 : 0xffff;
    for (int i=2; i<FW+128; i++) w[1] -= w[i];
    uint64_t hash;
    assert(!gk_hx_frame_hash(w,sizeof(w),&hash) && hash != digest);
    digest = hash;
    now += dt;
    gk_hx_set_interval(&a,last ? now-last : 0);
    n = gk_hx_decode(&a,w,sizeof(w),c);
    assert(n >= 0 && n <= 10);
    last = n ? now : 0;
    unsigned seen=0;
    for (int i=0; i<n; ++i) {
        assert(!c[i].palm && c[i].id >= 1 && c[i].id <= 10);
        assert(!(seen & (1u << c[i].id)));
        seen |= 1u << c[i].id;
        assert(c[i].x >= 0 && c[i].x < 2560 && c[i].y >= 0 && c[i].y < 1600);
    }
    return n;
}

static int scan(unsigned dt, int x, int y, int peer)
{
    return scan_near(dt,x,y,peer ? 54 : -1,35,0,0);
}

static void reset(unsigned key)
{
    seed = key;
    now = last = digest = seq = 0;
    gk_hx_begin(&a);
    assert(!scan(8333333,-1,0,0));
}

// Round the continuous path to the sensor grid at each actual scan start.
static int cells(uint64_t ns, int speed)
{
    return (int)((ns*speed+500000000)/1000000000);
}

static void sweep(int m, int rate, int sx, int sy, int gap, int end, unsigned key)
{
    reset(key+1);
    uint64_t first=0, corner=0, stale_ns=0, dt_sum=0;
    int stale=0, extra=0, absent=0, id=0, fresh=0;
    int x0 = sx > 0 ? 9 : 48, y0 = sy > 0 ? 10 : 28;
    unsigned signature=0, live=0, downs=0;
    for (int i=0; i<N; ++i) {
        unsigned dt = delta(m,i+key);
        uint64_t t=now+dt;
        if (!i) first=t;
        if (i<=7) corner=t;
        int x=x0+sx*cells(corner-first,rate);
        int y=y0+sy*cells(corner-first,rate/2);
        if (end==0) x+=sx*cells(t-corner,rate/2);       // slow corner
        if (end==1) x-=sx*cells(t-corner,rate/2);       // reverse
        if (end==2) {                                   // straight
            x=x0+sx*cells(t-first,rate);
            y=y0+sy*cells(t-first,rate/2);
        }                                               // end 3 stops
        int blank=gap && i==6;
        scan(dt,blank ? -1 : x,y,0);
        assert(a.contact_count == !blank);
        if (!i) assert(!n && gk_hx_starting(&a));
        if (i==1) { assert(n==1); id=c[0].id; }
        if (blank) assert(n==1 && c[0].id==id && a.tracks[id-1].missed==1);
        if (i>=7) {
            int matched=0;
            for (int j=0;j<n;++j)
                if (c[j].id==id && !a.tracks[id-1].missed) matched=1;
            stale+=!matched;
            if (!matched) stale_ns+=dt;
            dt_sum+=dt;
            extra+=n>1;
            absent+=!n;
            fresh+=matched;
        }
        // Count actual DOWN transitions separately from provisional slots.
        unsigned mask=0;
        for (int j=0;j<n;++j) mask|=1u<<(c[j].id-1);
        downs+=__builtin_popcount(mask & ~live);
        live=mask;
        signature=signature*31u+n;
        for (int j=0;j<n;++j)
            signature=signature*31u+c[j].id*4096u*2048u+c[j].x*2048u+c[j].y;
    }
    assert(stale+fresh==5);
    unsigned births=a.stats.tracks_new;
    assert(scan(delta(m,N+key),-1,0,0)>=1);
    assert(!scan(delta(m,N+1+key),-1,0,0) && !gk_hx_starting(&a));
    printf("%d,%d,%d,%d,%d,%d,%u,%u,%d,%d,%d,%" PRIu64 ",%" PRIu64 ",%u,%u\n",
           m,rate,sx,sy,gap,end,key,births,stale,extra,absent,stale_ns,dt_sum,signature,downs);
}

static void controls(int m, unsigned key)
{
    reset(key+10);
    for (int i=0;i<6;i++) assert(!scan(delta(m,i),-1,0,0));
    assert(!scan(delta(m,6),14,14,0) && gk_hx_starting(&a));
    assert(!scan(delta(m,7),-1,0,0) && !gk_hx_starting(&a)); // isolated spike
    assert(!scan(delta(m,8),14,14,0));
    assert(scan(delta(m,9),14,14,0)==1);
    struct GkContact down=c[0];
    for (int i=0;i<16;i++) {
        assert(scan(delta(m,i+key),i%3==1 ? -1 : 14,14,0)==1);
        assert(c[0].id==down.id && c[0].x==down.x && c[0].y==down.y);
    }
    assert(scan(delta(m,0),-1,0,0)==1);
    assert(!scan(delta(m,1),-1,0,0));
    assert(!a.tracks[down.id-1].active && !a.touch_active && !last);
    unsigned births=a.stats.tracks_new;
    assert(!scan(delta(m,2),45,27,0) && gk_hx_starting(&a));
    assert(scan(delta(m,3),45,27,0)==1 && a.stats.tracks_new==births+1);
    assert(c[0].id==down.id && a.tracks[c[0].id-1].age==2 && abs(c[0].x-down.x)>1000);
    // New contact before expiry: the held ID must not be transferred.
    int held=c[0].id;
    assert(scan(delta(m,4),-1,0,0)==1);
    assert(scan(delta(m,5),12,12,0)==2);
    int other=c[0].id==held ? c[1].id : c[0].id;
    assert(other!=held && a.tracks[held-1].missed==2 && a.tracks[other-1].age==1);
    assert(scan(delta(m,6),12,12,0)==2);
    assert(scan(delta(m,7),12,12,0)==1 && c[0].id==other && !a.tracks[held-1].active);
    gk_hx_clear_contacts(&a);
    last=0;
    assert(!scan(delta(m,8),-1,0,0) && !gk_hx_starting(&a));
    // A far landing immediately after a recovered drag must get its own ID.
    reset(key+20);
    for (int i=0;i<6;i++) assert(scan(delta(m,i),10+2*i,10+i,0)==!!i);
    held=c[0].id;
    assert(scan(delta(m,6),-1,0,0)==1);
    assert(scan(delta(m,7),24,17,0)==1 && c[0].id==held);
    assert(scan(delta(m,8),45,28,0)==2);
    other=c[0].id==held ? c[1].id : c[0].id;
    assert(other!=held && a.tracks[held-1].missed==1 && a.tracks[other-1].age==1);
    for (int i=9;i<=11;i++) assert(scan(delta(m,i),45,28,0)==(i==11 ? 1 : 2));
    assert(c[0].id==other && !a.tracks[held-1].active);
    // A continuing bystander must suppress the solo optimization even
    // if its detection also disappears on the reacquisition scan.
    for (int peer=0;peer<=1;peer++) {
        reset(key+30);
        for (int i=0;i<6;i++) assert(scan(delta(m,i),10+2*i,10+i,1)==(i?2:0));
        assert(scan(delta(m,6),-1,0,1)==2);
        assert(scan(delta(m,7),24,17,peer)==2);
        int moving = a.tracks[0].x < a.tracks[1].x ? 0 : 1;
        assert(a.tracks[moving].vx>150 && a.tracks[1-moving].missed==!peer);
    }
}

// Replay quantized paths at the recorded synthetic scan intervals (ns).
// The blank is at index 6. A held ID cannot identify a new finger just
// because the latter continues in the opposite direction for three scans.
struct gap_path {
    unsigned seed_key;
    int px, py;
    int x[10], y[10];     // -1 in x omits the moving contact.
    unsigned dt[10];
};

static void nearby_paths(void)
{
    static const struct gap_path replacements[] = {
        // nearby reverse landing
        { 233, -1, 15, {23,25,26,27,28,29,-1,27,25,23}, {20,19,19,19,19,19,19,18,18,18},
          {15405536,12938505,15669102,8684149,7139043,10148670,7931423,17911202,17548221,9477664} },
        // diagonal landing
        { 1346, -1, 22, {34,33,32,31,30,29,-1,30,30,30}, {24,23,22,21,20,19,20,20,21,23},
          {7939031,10861766,7620311,11209623,7338470,8989893,8019281,13211649,11074085,15252018} },
        // lateral approach
        { 2663, -1, 22, {33,32,31,31,30,29,-1,31,32,33}, {22,22,21,20,20,19,20,18,19,21},
          {17580649,7957846,10761281,10715495,9993089,14443560,9073324,11111802,16304378,11952628} },
        // lateral approach from below
        { 6200, -1, 15, {21,23,25,26,27,29,-1,28,27,26}, {21,21,20,20,19,19,18,20,19,18},
          {8840881,12015618,11497449,7334174,9419325,10401202,9927829,11709580,7678116,10521911} },
    };
    static const struct gap_path turns[] = {
        // 118 degrees, turn before the blank
        { 80, 32, 16, {26,27,28,29,29,27,-1,25,24,23}, {16,17,18,19,19,20,20,20,20,21},
          {9974444,8281677,9953995,12160244,7674862,15283641,12395391,9672815,7952809,13465882} },
        // 151 degrees
        { 83, 33, 18, {28,28,28,28,29,29,-1,29,30,30}, {14,15,16,17,18,19,18,18,17,16},
          {12910027,8701306,11507606,12929314,9488480,12107057,10160231,13413057,12818344,8517293} },
        // 164 degrees, turn after the blank
        { 92, 25, 17, {26,27,27,28,28,28,-1,29,29,29}, {24,23,23,22,21,20,20,19,20,21},
          {10471200,12382981,7345649,7282098,6974907,12131730,8300326,7810995,9769376,6848738} },
        // 103 degrees
        { 104, 28, 23, {35,34,33,32,31,30,-1,29,29,29}, {20,20,20,19,19,19,19,19,18,18},
          {10967955,17707072,11137304,17981168,12674953,7757033,6628047,8371961,7608730,9408808} },
        // 143 degrees
        { 116, 25, 17, {24,25,25,26,27,28,-1,28,27,26}, {27,25,24,23,22,20,19,19,20,20},
          {9041924,10208376,8528957,7903023,11974998,11005123,8932982,14132927,14625297,13191663} },
        // 143 degrees, turn before the blank
        { 125, 30, 23, {33,32,31,30,30,29,-1,30,30,31}, {18,18,18,19,19,19,19,18,18,17},
          {14225884,9912837,10767002,12633022,7038638,12229797,7073076,8530865,12776330,17923109} },
        // 177 degrees
        { 233, 29, 15, {22,23,25,26,27,28,-1,27,25,24}, {20,19,19,19,19,19,19,19,20,20},
          {15405536,12938505,15669102,8684149,7139043,10148670,7931423,17911202,17548221,9477664} },
        // 132 degrees
        { 1346, 26, 22, {34,33,32,31,30,30,-1,29,29,29}, {24,23,22,21,20,20,19,21,23,25},
          {7939031,10861766,7620311,11209623,7338470,8989893,8019281,13211649,11074085,15252018} },
    };

    for (unsigned k=0; k<sizeof(replacements)/sizeof(*replacements); ++k) {
        const struct gap_path *p=&replacements[k];
        for (int hint=0; hint<=1; ++hint) {
            reset(p->seed_key);
            int held=0;
            for (int i=0; i<10; ++i) {
                scan_near(p->dt[i],p->x[i],p->y[i],-1,0,hint && i==6,0);
                if (i<5) continue;
                assert(n==1);
                if (i==5) held=c[0].id;
                if (i<9) {
                    assert(c[0].id==held && a.tracks[held-1].missed==i-5);
                } else {
                    assert(c[0].id!=held && !a.tracks[held-1].active);
                    const struct hx_track *t=&a.tracks[c[0].id-1];
                    assert(!t->missed && !t->debounce);
                    assert(abs(2559-c[0].x-t->x)<=a.track_tap_radius);
                    assert(abs(1599-c[0].y-t->y)<=a.track_tap_radius);
                }
            }
        }
    }

    // A nearby stationary finger stays visible, disappears during
    // scans 6..8, or is absent while one sample of the drag is weak.
    for (unsigned k=0; k<sizeof(turns)/sizeof(*turns); ++k) {
        const struct gap_path *p=&turns[k];
        for (int mode=0; mode<3; ++mode) {
            reset(p->seed_key);
            int moving=0, peer=0;
            for (int i=0; i<10; ++i) {
                int visible=mode==0 || (mode==1 && (i<6 || i==9));
                int weak=mode==2 && i==7+(int)(k%3);
                scan_near(p->dt[i],p->x[i],p->y[i],visible?p->px:-1,p->py,
                          mode==2 && i==6,weak);
                if (i<5) continue;
                assert(n==(mode==2 ? 1 : 2));
                for (int j=0; j<n; ++j) {
                    const struct hx_track *t=&a.tracks[c[j].id-1];
                    int stationary=mode!=2 &&
                        abs(t->x-(p->px+1)*2560/60)<a.track_tap_radius &&
                        abs(t->y-(p->py+1)*40)<a.track_tap_radius;
                    if (i==5) {
                        if (stationary) peer=c[j].id;
                        else moving=c[j].id;
                    }
                    assert(c[j].id==(stationary ? peer : moving));
                    int missed=stationary ? (visible ? 0 : i-5) : (i==6);
                    assert(t->missed==missed);
                }
                assert(moving && (mode==2 || peer));
            }
        }
    }
}

// Feed the tracker directly to isolate signal and eligibility from peak finding.
static void eligibility(void)
{
    for (int which=0; which<10; ++which) {
        gk_hx_begin(&a);
        a.touch_active=true;
        a.fw_finger=true;
        a.contact_count=1;
        a.contacts[0].signal_sum=6200;
        struct hx_track *t=&a.tracks[0];
        t->active=true;
        t->x=800;
        t->y=600;
        t->vx=80;
        t->vy=30;
        t->signal_sum=t->sig_peak=6200;
        t->age=5;
        t->missed=1;
        struct input_mt_pos p={960,660};
        switch (which) {
        case 0: break; // Ordinary two-scan recovery.
        case 1: a.contacts[0].signal_sum=2900; break;
        case 2: t->signal_sum=2900; break;
        case 3: t->sig_peak=15000; break;
        case 4: t->missed=2; break;
        case 5: t->anchored=true; break;
        case 6: t->debounce=1; break;
        case 7: a.fw_finger=false; break;
        case 8: a.track_jump_dist2=10000; break;
        case 9: t->signal_sum=t->sig_peak=15000; break;
        }
        hx_track_contacts(&a,&p,1);
        assert(t->active && !t->missed && t->x==p.x && t->y==p.y);
        if (which==0 && !GK_GAP_BASE)
            assert(t->vx==40 && t->vy==15);
        else
            assert(t->vx==160 && t->vy==60);
    }
}

// Independent directions and speeds. Test turns before and after the
// empty scan. Only score traces with an unambiguous five-scan lead-in.
static void run_stress(unsigned key, int mode, int k, int rate, int dir, int change, int gap)
{
    reset(key+43);
    const int dx[] = {1,1,1,0,-1,-1,-1,0};
    const int dy[] = {0,1,-1,1,0,-1,1,-1};
    int sx=dx[dir],sy=dy[dir],ox=28,oy=19;
    uint64_t first=0, turn=0;
    int id=0, stale=0, extra=0, none=0;
    unsigned live=0, downs=0;
    int cx=0, cy=0;
    for (int i=0; i<11;i++) {
        unsigned dt=delta(mode,i+k);
        uint64_t t=now+dt;
        if(!i)first=t;
        if(i<=((change>=5)?5:7)) turn=t;
        int x=ox+sx*cells(turn-first,rate);
        int y=oy+sy*cells(turn-first,rate*(sx?2:3)/3);
        int step=cells(t-turn,rate);
        int step_y=cells(t-turn,rate*(sx?2:3)/3);
        switch(change) {
           case 0:x+=sx*step;y+=sy*step_y;break;
           case 1:x-=sx*step;y-=sy*step_y;break;
           case 2:case 6:x-=sy*step;y+=sx*step_y;break;
           case 3: x+=sx*cells(t-turn,rate*3/2);y+=sy*cells(t-turn,rate);break;
           case 4:case 5: break;
           case 7:x-=sx*step;y-=sy*step_y;break;
           case 8:x+=sx*cells(t-turn,rate/3);y+=sy*cells(t-turn,rate/4);break;
        }
        if(x<2||x>=57||y<2||y>=37)return;
        if(i==5) {cx=x;cy=y;}
        scan(dt,gap&&i==6?-1:x,y,0);
        unsigned mask=0;
        for(int j=0;j<n;j++) mask|=1u<<(c[j].id-1);
        downs+=__builtin_popcount(mask&~live);
        live=mask;
        if(i==5) { if(n!=1||downs!=1||a.stats.tracks_new!=1||a.tracks[c[0].id-1].missed)return; id=c[0].id;}
        if(i>=7) {
            stale+=!(mask&(1u<<(id-1)))||a.tracks[id-1].missed!=0;
            extra+=n>1;
            none+=!n;
        }
    }
    printf("%u,%d,%d,%d,%d,%d,%d,%d,%d,%u,%d,%d,%d,%u\n",key,mode,k,rate,dir,change,gap,cx,cy,a.stats.tracks_new,stale,extra,none,downs);
}
static void stress(void)
{
    unsigned key=0;
    printf("key,mode,k,rate,dir,change,gap,cx,cy,births,stale,extra,absent,downs\n");
    for(int mode=0;mode<5;mode++)
    for(int k=0;k<12;k+=3)
    for(int v=1;v<=9;v++)
    for(int dir=0;dir<8;dir++)
    for(int change=0;change<9;change++) {
        ++key;
        run_stress(key,mode,k,mode==0||mode==2?30*v:15*v,dir,change,1);
    }
}

int main(int argc, char **argv)
{
    eligibility();
    nearby_paths();
    if (argc==2 && !strcmp(argv[1],"--stress")) {
        stress();
        return 0;
    }
    assert(argc==1);
    puts("mode,rate,sx,sy,gap,end,key,births,stale,extra,absent,stale_ns,span_ns,signature,downs");
    for (int m=0; m<5; ++m)
        for (unsigned k=0; k<N; ++k) {
            controls(m,k);
            for (int v=0; v<2; ++v)
                for (int sx=-1; sx<=1; sx+=2)
                    for (int sy=-1; sy<=1; sy+=2)
                        for (int gap=0;gap<2;gap++)
                            for (int end=0;end<4;end++)
                                sweep(m, v ? 120 : (m%2 || m==4 ? 60 : 240),sx,sy,gap,end,k);
        }
}
