// SPDX-License-Identifier: BSD-2-Clause-Patent
// Drive audioWorker through real Start/Stop, settle, drain and retirement.
// Graph setup, the IRQ clock and GLINK acknowledgements are host substitutes.
namespace edges {
static void waitForRead() {
    if (mix()) {
        // A duplicate Start can carry a new HAL publication, even if
        // the write cursor did not advance. There is no IRQ until 10 ms.
        assert(!sim.us);
        sim.us=1000;
        ring[2*(30*kPeriodFrames-1)]=2;
        if (sim.mode==ExtendMix) ctl->out_written=30*kPeriodFrames;
        if (sim.mode==OverlapMix) ctl->out_written_host=sim.us*1000;
        const auto before=sim.wakes;
        assert(!sheng_audio_request(ShengAudioStartOutput));
        if (before==sim.wakes) sim.us=10000;
        return;
    }
    // One duplicate Start 1 ms into each 10 ms READ wait. Only a client
    // notification can preempt it before the scheduled completion.
    if (sim.us%10000==0) {
        sim.us+=1000;
        const auto before=sim.wakes;
        assert(!sheng_audio_request(ShengAudioStartOutput));
        if (sim.wakes!=before) return;
    }
    sim.us+=10000-sim.us%10000;
}
// A live WRITE already consumed the mix when GLINK returned Again.
// Stop/Start during the short retry wait must blank its DMA slot and
// leave the following HAL period untouched for the replacement session.
static void restartOutput() {
    assert(sim.graphs==1 && (ctl->state&ShengAudioOutputRunning));
    assert(!sheng_audio_request(ShengAudioStopOutput));
    assert(!sheng_audio_request(ShengAudioStartOutput));
    ring[2*5*kPeriodFrames]=1; // silent marker in the following period
}
static int retryWrite(const GprPacket &pkt) {
    assert(pkt.opcode==AR_OP_WRITE && readLe32(pkt.payload+12)==PcmQueue::bytes);
    const auto *out=reinterpret_cast<const int16_t *>(dma+pcm.slot()*PcmQueue::stride);
    if (sim.settles && pcm.sent==sim.first) {
        if (!sim.pending) {
            assert(pkt.token && out[0]==1 && !ring[2*4*kPeriodFrames]);
            sim.pending=pkt.token;
            return QcomGlinkAgain;
        }
        assert(pkt.token==sim.pending && !sim.retried);
        sim.retried=true;
    }
    for (unsigned i=0;i<2*kPeriodFrames;++i) sim.stale|=out[i]!=0;
    return QcomGlinkOk;
}
static int poll() {
    // Lose further WRITE completions after Stop. The last short READ arrives
    // just before the independent 250 ms playback deadline.
    if (sim.mode==LateTail && sim.stalledAt) {
        if (!input.outstanding()) return 0;
        const bool last=input.outstanding()==1;
        if (last && sim.us-sim.stalledAt<sim.lastReadUs) return 0;
        if (last) sim.detected=sim.us-sim.stalledAt;
        const auto slot=input.done%MicQueue::slots;
        assert(complete(true,slot,input.tickets[slot].token,last ? 240 : MicPeriod::frames));
        return 1;
    }
    if (mix() && sim.us && sim.us<10000) return 0;
    if (idle() && !mix() && micWant) {
        if (sim.us%10000) return 0;
        if (sim.mode==SilentClient) {
            ctl->out_written=framesNow()+30*kPeriodFrames;
            ctl->out_written_host=sim.us*1000;
        }
        if (sim.us==640000) {
            assert(!sheng_audio_request(ShengAudioStopInput));
            assert(!sheng_audio_request(ShengAudioStopOutput));
        }
    }
    if ((ctl->state&ShengAudioOutputRunning) && (want || micWant)) {
        if (sim.mode==LateTail) sim.stalledAt=sim.us;
        sim.running|=sim.graphs==1;
        assert(!sheng_audio_request(ShengAudioStopInput));
        assert(!sheng_audio_request(ShengAudioStopOutput));
    }
    if (pcm.count) {
        const auto slot=pcm.done%PcmQueue::slots;
        assert(complete(false,slot,pcm.tokens[slot]));
    }
    if (input.outstanding()) {
        const auto slot=input.done%MicQueue::slots;
        assert(complete(true,slot,input.tickets[slot].token));
    }
    return 1;
}
static int run(bool together) {
    assert(gBusy && workerUp && ++sim.graphs<=2);
    if (mix() && together) {
        assert(sim.graphs==2 && input.done==4 && !input.outstanding());
        assert(!sheng_audio_request(ShengAudioStopInput));
        assert(!sheng_audio_request(ShengAudioStopOutput));
        return 0;
    }
    assert(together==settling());
    if (!together) return readPeriods(micDma,pcm.handle);
    sourceMode=26;
    input={};pcm={};pcm.base=0x110200000ull;pcm.handle=7;
    for (unsigned d=1;d<=2;++d) bus.regs[d][0x344b]=1;
    CapturePump pump{micDma,pcm.handle};
    const int rc=deliverPeriods(dma,[&](bool drain,bool &done){return pump.pump(drain,done);});
    assert(!rc && !pcm.count && !input.outstanding() && !sound && amp.muted==3 && !speakerFault);
    assert(pcm.sent==pcm.done && input.sent==input.done);
    return rc;
}
static bool check() {
    bool pass=true;
    for (auto mode:{SettleInput,SettleOutput,SettleDuplicate,EmptyClient,SilentClient}) {
        reset(mode);
        want=0;
        if (settling()) {
            // A future marker admits duplex but is never reached by the mixer.
            ctl->out_written=90*kPeriodFrames;
            ring[2*(ctl->out_written-1)]=2;
        }
        assert(!sheng_audio_request(ShengAudioStartInput));
        assert(!sheng_audio_request(ShengAudioStartOutput));
        audioWorker(nullptr,0);
        assert(sim.terminated && !workerUp && !gBusy && !want && !micWant && !playbackError);
        assert(!(ctl->state&ShengAudioOutputRunning) && !micControl->in_written);
        if (idle()) {
            std::fprintf(stderr,"idle %s: scans=%u wakes=%u reads=%u waits=%u\n",
                         mode==EmptyClient?"empty":"silent",sim.scans,sim.wakes,input.done,sim.waits);
            assert(sim.graphs==1 && !starts && !stops && !sim.unmutes && !input.outstanding());
            pass&=sim.scans==64 && sim.wakes==4 && sim.waits==67 && input.done==67;
        } else {
            const bool duplicate=mode==SettleDuplicate;
            std::fprintf(stderr,"settle %s: graphs=%u first running=%u unmutes=%u\n",
                         duplicate?"duplicate":mode==SettleInput?"input":"output",
                         sim.graphs,unsigned(sim.running),sim.unmutes);
            assert(starts==stops && starts==sim.graphs && sim.settles==sim.graphs);
            pass&=sim.graphs==(duplicate?1u:2u) && sim.running==duplicate && sim.unmutes==1;
            if (duplicate) {
                std::fprintf(stderr,"duplex drain: full periods=%u early polls=%u reads=%u writes=%u\n",
                             sim.fullTail,sim.extra,input.done,pcm.done);
                assert(sim.fullTail && !sim.partial && !micControl->in_written);
                assert(ctl->out_frames==uint64_t(pcm.done)*kPeriodFrames);
                pass&=!sim.extra;
            }
        }
    }
    for (auto mode:{ExtendMix,OverlapMix,SameHints}) {
        reset(mode);
        want=0;
        ctl->out_written=(mode==ExtendMix ? 29u : 30u)*kPeriodFrames;
        assert(!sheng_audio_request(ShengAudioStartInput));
        assert(!sheng_audio_request(ShengAudioStartOutput));
        audioWorker(nullptr,0);
        assert(sim.terminated && !workerUp && !gBusy && !want && !micWant && !playbackError);
        assert(sim.scans==2 && sim.graphs==2 && starts==1 && stops==1);
        const char *kind=mode==ExtendMix?"extended":mode==OverlapMix?"overlap":"unchanged";
        std::fprintf(stderr,"mix %s: detected=%llu us reads=%u\n",
                     kind,(unsigned long long)sim.detected,input.done);
        // Neither hint is required for detection on the next periodic scan.
        pass&=sim.detected==(mode==SameHints ? 10000u : 1000u);
    }
    reset(DrainClock);
    assert(!play() && !sound && sim.clears==pcm.done && under==101-sim.first);
    assert(pcm.done==105 && pcm.sent==pcm.done && !pcm.count && amp.muted==3 && !speakerFault);
    std::fprintf(stderr,"silent drain: early polls=%u writes=%u\n",sim.extra,pcm.done);
    pass&=!sim.extra;

    // With no more completions at all, the full queue must still time out
    // and leave the amplifier muted, without retiring unacknowledged slots.
    reset(LostDrain);
    assert(play()==-ETIMEDOUT && sim.stalledAt && speakerFault && amp.muted==3);
    assert(pcm.sent==101 && pcm.done==97 && pcm.count==4 && !sound);
    assert(ctl->state==ShengAudioOutputReady && ctl->out_frames==97*kPeriodFrames);
    const auto stalled=sim.us-sim.stalledAt;
    std::fprintf(stderr,"lost drain: elapsed=%llu us outstanding=%u\n",
                 (unsigned long long)stalled,pcm.count);
    pass&=stalled==250000;

    // Exactly one full wait left, then less than one wait. Retain all
    // unacknowledged slots and never publish the cancelled short READ.
    for (auto delay:{240000u,243000u,249000u}) {
        reset(LateTail);
        sourceMode=26;micWant=1;sim.lastReadUs=delay;
        CapturePump pump{micDma,pcm.handle};
        const int rc=deliverPeriods(dma,[&](bool drain,bool &done){return pump.pump(drain,done);});
        assert(rc==-ETIMEDOUT && speakerFault && amp.muted==3 && sim.stalledAt);
        assert(!input.outstanding() && !micControl->in_written && !sim.accepted && !sound);
        assert(pcm.count==PcmQueue::depth && pcm.sent==pcm.done+pcm.count);
        for (auto i=pcm.done;i<pcm.sent;++i) assert(pcm.tokens[i%PcmQueue::slots]);
        assert(ctl->state==ShengAudioOutputReady && ctl->out_frames==uint64_t(pcm.done)*kPeriodFrames);
        const auto elapsed=sim.us-sim.stalledAt;
        std::fprintf(stderr,"late duplex tail: last READ=%llu us timeout=%llu us outstanding=%u\n",
                     (unsigned long long)sim.detected,(unsigned long long)elapsed,pcm.count);
        pass&=sim.detected==delay && elapsed>=250000 && elapsed<253000;
    }

    reset(RetryOutput);
    want=0;
    ctl->out_written=6*kPeriodFrames;
    ring[2*4*kPeriodFrames]=1920; // one synthetic sample, first attempt rejected
    assert(!sheng_audio_request(ShengAudioStartOutput));
    audioWorker(nullptr,0);
    assert(sim.graphs==1 && starts==1 && stops==1 && sim.sleeps==1 && sim.retried);
    assert(sim.terminated && !workerUp && !gBusy && !want && !playbackError);
    assert(pcm.done==pcm.sent && !pcm.count && !speakerFault && amp.muted==3);
    assert(ctl->state==ShengAudioOutputReady && ctl->out_frames==pcm.done*kPeriodFrames);
    std::fprintf(stderr,"retry restart: stale=%u marker=%d writes=%u\n",
                 unsigned(sim.stale),int(ring[2*5*kPeriodFrames]),pcm.done);
    return pass && !sim.stale && !sound && ring[2*5*kPeriodFrames]==1 && pcm.done==sim.first+6;
}
} // namespace edges
