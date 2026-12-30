// SPDX-License-Identifier: BSD-2-Clause-Patent
// Two submitters run the real beforeSubmit() concurrently. The scheduler
// serializes lock ownership and chooses the first runnable thread at each
// virtual instant. Neither wall clock time nor native wake priority is used.
struct Sleeper {
    event_t key=nullptr;
    uint64_t due=0,end=0;
    unsigned waits=0,wakes=0;
    bool parked=false,signaled=false,done=false,admitted=false;
};
Sleeper peers[2];
std::mutex gate;
std::condition_variable changed;
thread_local Sleeper *self;
thread_local std::unique_lock<std::mutex> *owner;
unsigned broadcasts;
void registerPair(event_t key,unsigned us) {
    assert(self && owner->owns_lock() && !self->key && !self->parked);
    assert(key==&livePanel->scanFence.ticket || key==&gkcache::handoff.ticket);
    self->key=key;
    self->due=tick+us;
}
int parkPair() {
    assert(self->key && !locked && owner->owns_lock());
    ++self->waits;
    self->parked=true;
    changed.notify_all();
    changed.wait(*owner,[]{return !self->parked;});
    assert(self->signaled || tick==self->due);
    const bool signaled=self->signaled;
    self->key=nullptr;
    self->signaled=false;
    return signaled?THREAD_AWAKENED:THREAD_TIMED_OUT;
}
void wakePair(event_t key) {
    assert(!*key);
    ++broadcasts;
    for(auto &s:peers)if(s.parked && s.key==key && !s.signaled) {
        s.signaled=true;
        ++s.wakes;
    }
}
void submitPeer(unsigned index,unsigned budget) {
    std::unique_lock<std::mutex> lock(gate);
    owner=&lock;
    self=&peers[index];
    assert(!locked);
    locked=true;
    self->admitted=gkcache::beforeSubmit(budget);
    assert(locked && (!self->admitted || !gkcache::presentationReserved()));
    locked=false;
    self->end=tick;
    self->done=true;
    changed.notify_all();
}

enum Scenario { Cancel, Queued, Expiry, GrantExpiry, Blank, Replace, Short, Shutdown, Fault };
void pairCase(Scenario scenario,unsigned first) {
    LivePanel p;
    reset(p,Scan,0);
    enter(p);
    const auto start=tick;
    const bool grant=scenario==Queued || scenario==GrantExpiry;
    const bool expiry=scenario==Expiry || scenario==GrantExpiry;
    const bool stop=scenario==Shutdown || scenario==Fault;
    const uint32_t target=UINT32_MAX-2;
    assert(!p.scanFence.reserve(UINT32_MAX,tick) && !p.scanFence.reserve(0,tick));
    assert(!gkcache::handoff.begin({UINT32_MAX,gkproof::frameBase},7,tick));
    if(grant)assert(gkcache::handoff.begin({target, gkproof::frameBase},7,tick));
    else assert(p.scanFence.reserve(target,tick));
    paired=true;
    broadcasts=0;
    peers[0]=peers[1]={};
    locked=false;
    std::unique_lock<std::mutex> lock(gate);
    std::thread a(submitPeer,0,scenario==Short?1500:32000), b(submitPeer,1,32000);
    changed.wait(lock,[]{return peers[0].parked && peers[1].parked;});
    assert((grant?gkcache::waiting:p.scanFence.waiters)==2);
    const uint64_t finish=start+(expiry?32000:9250);
    auto event=expiry?UINT64_MAX:start+6250;
    while(!peers[0].done || !peers[1].done) {
        auto next=event;
        for(const auto &s:peers)if(!s.done)next=std::min(next,s.due);
        assert(next>tick && next<=start+32000);
        tick=next;
        if(tick==event) {
            event=UINT64_MAX;
            if(tick!=finish) {
                if(scenario==Fault) {
                    p.halt(5);
                    assert(p.stop==5 && p.ubwcScan.active());
                } else if(scenario==Blank || scenario==Shutdown) {
                    assert(gaokun_live_return(scenario==Shutdown) && !p.ubwcScan.active());
                    if(scenario==Blank)assert(p.scanFence.active()==target);
                } else if(scenario==Replace) {
                    gaokun_release_scan(target);
                    assert(p.scanFence.reserve(target+1,tick));
                    gaokun_release_scan(target);
                    assert(p.scanFence.active()==target+1);
                }
                if(!stop)event=finish;
            } else if(grant) {
                locked=true;
                gkcache::queuedRotation(target,7,gkproof::frameBase);
                locked=false;
            } else gaokun_release_scan(scenario==Replace?target+1:target);
        }
        for(auto i:{first,first^1u}) {
            auto &s=peers[i];
            if(!s.parked || (!s.signaled && tick<s.due))continue;
            s.parked=false;
            changed.notify_all();
            changed.wait(lock,[&]{return s.parked || s.done;});
        }
    }
    lock.unlock();
    a.join();
    b.join();
    paired=false;
    assert(!locked && !p.scanFence.hasWaiters() && !gkcache::waiting);
    assert(peers[0].admitted==(scenario!=Short) && peers[1].admitted);
    assert(peers[0].end==(scenario==Short?start+1500:peers[1].end));
    if(stop) {
        assert(peers[1].end==start+(BASELINE?7000u:6250u));
        assert(broadcasts==unsigned(!BASELINE) && peers[0].wakes==broadcasts && peers[1].wakes==broadcasts);
    } else assert(peers[1].end==finish);
    if(!expiry && !stop) {
        const unsigned n=scenario==Replace?2:1;
        assert(broadcasts==n && peers[1].wakes==n && peers[0].wakes==(scenario==Short?0:n));
    }
    if(expiry)assert(broadcasts==unsigned(grant));
    gaokun_release_scan(target);
    assert(!p.scanFence.active() && !gkcache::handoff.active());
    if(!first) {
        const char *names[]={"cancel","grant","expiry","grant_expiry","blank","replace","short","shutdown","fault"};
        std::printf("pair %s waits=%u/%u wakes=%u/%u end_us=%u/%u\n",names[scenario],
                    peers[0].waits,peers[1].waits,peers[0].wakes,peers[1].wakes,
                    unsigned(peers[0].end-start),unsigned(peers[1].end-start));
    }
}
void checkWaiters() {
    for(auto scenario:{Cancel,Queued,Expiry,GrantExpiry,Blank,Replace,Short,Shutdown,Fault})
        for(auto first:{0u,1u})pairCase(scenario,first);
    unsigned relocks=0,foreignProceed=0;
    for(unsigned reason=1;reason<=3;++reason)for(bool grant:{false,true})for(bool foreign:{false,true}) {
        LivePanel p;
        reset(p,Scan,0);
        enter(p);
        if(grant)assert(gkcache::handoff.begin({42,gkproof::frameBase},7,tick));
        else gaokun_capture_scan(42);
        denied=reason;
        gkcache::SubmitWait wait{250000};
        const bool ok=gkcache::beforeSubmit(32000,foreign?&wait:nullptr);
        assert(!blocks && !queued && locked && gkcache::presentationReserved() && !wait.slept);
        assert(ok==bool(BASELINE && foreign) && retakes==unsigned(BASELINE));
        assert(wait.dropped==bool(BASELINE && foreign) && wait.spare==250000);
        relocks+=retakes;
        foreignProceed+=ok;
        if(grant)gkcache::queuedRotation(42,7,gkproof::frameBase);
        else gaokun_release_scan(42);
        assert(gkcache::beforeSubmit() && !blocks && !p.scanFence.hasWaiters() && !gkcache::waiting);
        denied=0;
    }
    std::printf("nonsleep cases=12 relocks=%u continue_outer=%u\n",relocks,foreignProceed);
}
