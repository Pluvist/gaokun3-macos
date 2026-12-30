// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run with the real query, wait, watch and scanout paths in gwake_host.cpp.
void firstFlip(bool lost) {
    LivePanel p;
    enter(p);
    auto &s=p.ubwcScan;
    ring.tail=done=801;
    assert(ready(0) && submit()==1);
    latch(p);
    assert(s.posts==1 && s.flips==2 && s.activeSlot()==1 && gaokun_live_return(false));
    const auto oldPolls=s.polls, oldCallbacks=callbacks, oldCaptures=captures;
    for(unsigned i=0;i<120;++i) {
        tick();
        if(i%17==0)signalFlush();
    }
    assert(s.polls==oldPolls && !s.active() && !s.held() && callbacks==oldCallbacks);
    ring.tail=802;
    const auto oldBad=gk_query[3];
    auto invalid=[&](uint32_t target) {
        uint32_t issued=0,retired=0,detail[3]{};
        assert(!gaokun_display_query(target,&issued,&retired,detail));
        assert(detail[2]==3 && !retired && !s.active() && s.posts==1 && s.flips==2);
    };
    done=803;
    invalid(0);                         // DMA beyond the last submission
    readFault=true;
    done=802;
    invalid(0);                         // read error despite a matching word
    assert(captures==oldCaptures);
    readFault=false;
    done=801;
    assert(!ready(0) && captures==oldCaptures+1);
    const auto epoch=gaokun_flush_epoch();
    for(unsigned i=0;i<8;++i)signalFlush();
    assert(callbacks==oldCallbacks+1 && gaokun_flush_epoch()-epoch==8);
    done=803;
    invalid(ring.tail);
    done=802;
    readFault=true;
    invalid(ring.tail);
    readFault=false;
    assert(gk_query[3]-oldBad==4);
    // A stale or zero sample is still short of the captured producer.
    for(auto value:{0u,800u,801u}) {
        done=value;
        assert(!ready(ring.tail) && !s.active() && s.posts==1 && !s.held());
    }
    assert(captures==oldCaptures+1 && callbacks==oldCallbacks+1);
    // The mock scheduler either delivers a burst or services the existing
    // 1 ms display timer. Changing the DMA word cannot invoke the callback.
    const unsigned afterArm=callbacks;
    unsigned timer=0,checks=0,observedAt=0;
    for(unsigned t:{124u,125u,150u,999u,1000u,1001u}) {
        if(t==125)done=802;
        if(t==150 && !lost)for(unsigned i=0;i<5;++i)signalFlush();
        if(observedAt)continue;
        if(callbacks==afterArm) {
            if(t<1000)continue;
            ++timer;
        }
        ++checks;
        assert(ready(ring.tail));
        observedAt=t;
    }
    assert(checks==1 && timer==unsigned(lost) && observedAt==(lost?1000u:150u));
    assert(callbacks==oldCallbacks+(lost?1u:2u) && !watch.armed);
    enter(p);
    const auto reentered=s.flips;
    assert(s.activeSlot()==0 && !s.held() && s.posts==1);
    reset(Normal,350);
    assert(gaokun_scan_gate(true,false));
    tracking=true;
    assert(submit()==1);
    tracking=false;
    assert(nowUs==(BASELINE?1000u:350u) && s.posts==2 && s.held() && s.flips==reentered);
    const auto endpoint=callbacks;
    for(unsigned i=0;i<11;++i)signalFlush();
    assert(callbacks==endpoint && !watch.armed && !queued);
    latch(p);
    for(unsigned i=0;i<30;++i)tick();
    assert(s.flips==reentered+1 && !s.held() && s.activeSlot()==1 && s.posts==2);
    assert(gaokun_flush_epoch()-epoch==(lost?19u:24u));
    std::printf("blank first_flip=%u bad_reads=%u captures=%u callbacks=%u irq=%u timer=%u observe_us=%u wait_us=%u late_callbacks=%u\n",
        s.flips-reentered,gk_query[3]-oldBad,captures-oldCaptures,callbacks-oldCallbacks,
        gaokun_flush_epoch()-epoch,timer,observedAt,nowUs,callbacks-endpoint);
    assert(gaokun_live_return(false) && s.restores==2);
}
// Run the release races on the first presentation after blank and re-entry.
unsigned restartRace(Mode how) {
    LivePanel p;
    enter(p);
    auto &s=p.ubwcScan;
    done=ring.tail;
    assert(ready(0) && submit()==1);
    latch(p);
    ++ring.tail;
    uint32_t target=0,seen=0,detail[3]{};
    assert(gaokun_display_query(0,&target,&seen,detail) && target==ring.tail && seen<target);
    const auto polls=s.polls, wakesBefore=callbacks, probes=queries;
    // Cancel during the busy recheck. Completion -> Either must not rearm.
    queryBusy=cancelProbe=true;
    native_adreno_arm_display_watch(0,0,target,false);
    queryBusy=cancelProbe=false;
    assert(!watch.armed && queries==probes+1);
    gaokun_display_gate_released();
    signalFlush();
    assert(gaokun_live_return(false) && !s.active() && s.posts==1);
    native_adreno_register_display_wake(nullptr,nullptr);
    reset(Normal,0);
    tracking=true;
    for(unsigned i=0;i<120;++i){tick();signalFlush();}
    tracking=false;
    assert(!pauses && !blocks && !notices && !queued && callbacks==wakesBefore);
    assert(queries==probes+1 && s.polls==polls && !s.held() && s.posts==1);
    native_adreno_register_display_wake(callback,nullptr);

    // Two stale bursts and one real completion on the same captured target.
    const auto captured=captures;
    done=ring.tail++;
    assert(!ready(0));
    for(unsigned burst=1;burst<=3;++burst) {
        if(burst==3)done=ring.tail;
        for(unsigned i=0;i<8;++i)signalFlush();
        assert(callbacks==wakesBefore+burst && ready(ring.tail)==(burst==3));
        assert(captures==captured+1 && !s.active() && s.posts==1);
    }
    assert(!watch.armed);
    enter(p);
    const auto flips=s.flips;
    reset(how,200);
    assert(gaokun_scan_gate(true,false));
    tracking=true;
    assert(submit()==1);
    tracking=false;
    assert(!blocks && !timeouts && !queued && !p.timingGate && !p.gateSkips);
    assert(nowUs==1000*pauses);
    assert(notices==unsigned(!BASELINE && how!=BeforeDemand) && empty==notices);
    assert(s.posts==2 && s.flips==flips && s.held() && s.activeSlot()==0);
    signalFlush();
    assert(callbacks==wakesBefore+3 && !watch.armed);
    latch(p); // Withhold the second link before confirming the new front.
    assert(s.flips==flips+1 && s.activeSlot()==1 && !s.held());
    assert(gaokun_live_return(false) && s.restores==2);
    return pauses;
}
void delayBounds() {
    for(auto at:{1u,999u,1000u,1001u,31999u,32000u,32001u}) {
        LivePanel p;
        enter(p);
        reset(Normal,at);
        assert(gaokun_scan_gate(true,false));
        tracking=true;
        const auto rc=submit();
        tracking=false;
        const unsigned slices=std::min(32u,(at+999)/1000);
        assert(pauses+blocks==slices && !queued);
        assert(nowUs==(BASELINE?slices*1000:std::min(32000u,at)));
        if(at<=32000) {
            assert(rc==1 && p.ubwcScan.posts==1 && !p.gateSkips);
            assert(notices==unsigned(!BASELINE) && timeouts==(BASELINE?0u:slices-1));
            latch(p);
        } else {
            assert(rc==-1 && !p.ubwcScan.posts && p.gateSkips==1 && p.timingGate);
            releaseOwner();
            assert(!notices && !empty);
        }
        assert(gaokun_live_return(false));
    }
    unsigned reacquired=0,delayed=0;
    for(auto how:{Reacquire,DispatchDelay}) {
        LivePanel p;
        enter(p);
        reset(how,how==Reacquire?200u:31950u);
        assert(gaokun_scan_gate(true,false));
        tracking=true;
        assert(submit()==1);
        tracking=false;
        assert(!queued && !p.timingGate && p.ubwcScan.posts==1);
        if(how==Reacquire) {
            assert(blocks+pauses==(BASELINE?1u:2u) && notices==(BASELINE?0u:2u));
            assert(nowUs==(BASELINE?1000u:500u));
            reacquired=nowUs;
        } else {
            assert(blocks+pauses==32 && nowUs==(BASELINE?32400u:32350u));
            delayed=nowUs;
        }
        latch(p);
        assert(gaokun_live_return(false));
    }
    std::printf("edges=7 32000_release_first=accepted 32001=refused reacquire_us=%u scheduler_late_us=%u\n",
                reacquired,delayed);
}
