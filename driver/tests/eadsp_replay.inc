// SPDX-License-Identifier: BSD-2-Clause-Patent
// Additional deterministic replays in the eadsp host. All samples are markers.
namespace replay {
static unsigned retries;
static uint32_t pending;
static uint32_t resumed;
static int reopenedWrite(const GprPacket &pkt) {
    assert(ctl->out_written==137*480);
    if (pcm.sent==5) {
        // The first graph's retried WRITE used slot four, now reused.
        assert(pcm.tokens[4] && !complete(false,4,pending) && !pcm.failed);
    }
    if (!sim.settles) return QcomGlinkOk;
    // One completion per poll. out_frames is published after refill.
    assert(pcm.done && ctl->out_frames==uint64_t(pcm.done-1)*480);
    const auto *out=reinterpret_cast<int16_t *>(dma+pcm.slot()*PcmQueue::stride);
    for (unsigned i=0;i<480;++i) {
        const int right=pcm.sent==sim.first && i>=256 && i<260 ? int(i-255) : 0;
        assert(!out[2*i] && out[2*i+1]==right);
    }
    if (pcm.sent==sim.first) {
        if (!retries) resumed=pkt.token;
        assert(pkt.token==resumed && resumed!=pending && !recentOutput());
        if (++retries<=2) return QcomGlinkAgain;
        assert(!sheng_audio_request(ShengAudioStopOutput));
    }
    return QcomGlinkOk;
}
static int recoverWrite(const GprPacket &pkt) {
    assert(pkt.opcode==AR_OP_WRITE);
    if (sim.graphs) return reopenedWrite(pkt);
    if (!sim.settles) return QcomGlinkOk;
    const unsigned period=pcm.sent-sim.first;
    const auto *out=reinterpret_cast<int16_t *>(dma+pcm.slot()*PcmQueue::stride);
    for (unsigned i=0;i<480;++i) {
        const int value=period<2 ? int(period*480+i+1) : period==5 ? -1000 : 0;
        assert(out[2*i]==value && !out[2*i+1]);
    }
    if (period==4) {
        // Three missing periods after the first two ramped periods.
        assert(under==3);
        for (unsigned i=9*480;i<10*480;++i) ring[2*i]=-2000;
        ctl->out_written=10*480;
    }
    if (period==5) {
        if (!retries) pending=pkt.token;
        assert(pending==pkt.token && !ring[2*9*480]);
        if (++retries<=2) return QcomGlinkAgain;
        assert(!sheng_audio_request(ShengAudioStopOutput));
    }
    return QcomGlinkOk;
}
static void recover() {
    reset(Recover);
    retries=pending=0;
    // This host clock reaches period four at unmute.
    for (unsigned i=4*480;i<6*480;++i) ring[2*i]=1920;
    ctl->out_written=6*480;
    assert(!play() && under==3 && sound==3 && retries==3 && peak==1000);
    assert(sim.settles==1 && sim.unmutes==1 && pcm.done==sim.first+12);
    assert(!pcm.count && amp.muted==3 && !speakerFault);
    std::puts("replay: 3 underruns, 2 Again retries, ramp preserved, 1 settle");

    // Rebind DMA after Stop without resetting the HAL ring or token serial.
    assert(!want && pcm.sent==pcm.done && ctl->out_frames==uint64_t(pcm.done)*480);
    assert(ctl->out_written==10*480 && !recentOutput());
    pcm={};pcm.base=0x110200000ull;pcm.handle=7;
    std::memset(dma,0,sizeof dma);
    for (unsigned d=1;d<=2;++d) bus.regs[d][0x344b]=1;
    sim={};sim.mode=Recover;sim.graphs=1;sim.us=1320000;
    retries=0;
    assert(!sheng_audio_request(ShengAudioStartOutput) && want);
    ctl->out_written=137*480;
    assert(!recentOutput());
    // Same cursor, new mix in the wrapped half of period 136.
    for (unsigned i=0;i<4;++i) ring[2*i+1]=1920;
    assert(recentOutput() && !play());
    assert(!want && !under && sound==1 && peak==4 && retries==3);
    assert(pcm.done==sim.first+7 && pcm.sent==pcm.done && !pcm.count);
    assert(ctl->out_frames==uint64_t(pcm.done)*480 && ctl->out_written==137*480);
    assert(ctl->state==ShengAudioOutputReady && !speakerFault && amp.muted==3);
    for (auto v:ring) assert(!v);
    std::printf("replay: reopened once, attempts=%u accepted=%u done=%u frames=%llu written=%llu\n",
                retries,sound,pcm.done,(unsigned long long)ctl->out_frames,(unsigned long long)ctl->out_written);
}

// Exercise the real serveInput cleanup around two runs of the duplex loop.
// Stand in only for graph/clock setup and the diagnostic structures it uses.
static struct { bool uncertain() const { return false; } } gGraph,gVotes;
static struct { unsigned mode; int error; } mic;
static bool micFault;
static unsigned bias,streamSteps,streamAt,streamStatus,micOpens,micStops;
static int runClocks(unsigned);
#define bzero zeroSlot
#include "MicRun.inc"
#undef bzero

static unsigned phase;
static uint32_t oldToken,oldSession;
static uint64_t firstEnd,arrival;
static bool exposed;
static void checkStopped() {
    if ((micControl->state&ShengAudioInputRunning) || micControl->in_written) exposed=true;
}
static void checkPublished(unsigned periods) {
    assert(micControl->state&ShengAudioInputRunning);
    assert(micControl->in_frames==periods*480 && micControl->in_written==firstEnd+(periods-1)*480);
    for (unsigned i=0;i<periods*480;++i)
        assert(micRing[(firstEnd-480+i)%kRingFrames]==int(100*sim.graphs+6+i/480));
}
static int poll() {
    if (pcm.count) {
        const auto slot=pcm.done%PcmQueue::slots;
        assert(complete(false,slot,pcm.tokens[slot]));
    }
    if (!input.outstanding()) return 0;
    auto read=[](unsigned delta) {
        const unsigned slot=(input.done+delta)%MicQueue::slots;
        auto *src=reinterpret_cast<int16_t *>(micDma+slot*MicQueue::stride);
        for (unsigned i=0;i<480;++i) src[i]=int16_t(100*sim.graphs+input.done+delta);
        assert(complete(true,slot,input.tickets[slot].token));
    };
    if (input.done<7) {
        assert(!micControl->in_written && !micControl->in_frames);
        read(0);
    } else if (input.done==7) {
        // The head is delayed for four 10 ms periods. Nothing behind
        // the hole may be published, including after a Stop/Start pair.
        if (!phase) {
            firstEnd=micControl->in_written;
            arrival=sim.us;
            if (sim.graphs==1) oldToken=input.tickets[7].token;
            else {
                assert(oldToken && input.tickets[7].token!=oldToken);
                assert(!complete(true,7,oldToken) && !input.error);
            }
            read(2);read(3);
        } else if (phase==1) {
            if (sim.graphs==1) {
                assert(!sheng_audio_request(ShengAudioStopOutput));
                restartInput();
                assert(!sheng_audio_request(ShengAudioStartOutput));
                assert(micWant && micWant!=oldSession);
            }
            read(1);
        } else if (phase==3) {
            assert(sim.us-arrival==30000);
            read(0);
        }
        if (sim.graphs==1 && phase>=1) checkStopped();
        else checkPublished(1);
        ++phase;
    } else {
        assert(input.done==11 && sim.graphs==2 && phase==4);
        checkPublished(5);
        assert(!sheng_audio_request(ShengAudioStopInput));
        assert(!sheng_audio_request(ShengAudioStopOutput));
        for (unsigned n=0;n<input.outstanding();++n) read(n);
    }
    return 1;
}
static void checkCleared() {
    assert(!(micControl->state&ShengAudioInputRunning) && !micControl->in_written && !micControl->in_frames);
    for (auto v:micRing) assert(!v);
}
static int runClocks(unsigned mode) {
    assert(mode==26 && gBusy && workerUp && ++sim.graphs<=2);
    checkCleared();
    if (sim.graphs==1) oldSession=micWant;
    else assert(oldSession!=micWant);
    phase=0;
    pcm={};pcm.base=0x110200000ull;pcm.handle=7;
    std::memset(dma,0,sizeof dma);
    for (unsigned d=1;d<=2;++d) bus.regs[d][0x344b]=1;
    sourceMode=mode;
    CapturePump pump{micDma,pcm.handle};
    const auto rc=deliverPeriods(dma,[&](bool drain,bool &done){return pump.pump(drain,done);});
    assert(!rc && !pcm.count && !input.outstanding() && phase==4 && amp.muted==3 && !speakerFault);
    checkStopped();
    assert(micControl->in_frames==(sim.graphs==1 ? 1u : 5u)*480);
    for (auto v:micDma) assert(!v);
    return rc;
}
static bool restartDuplex() {
    reset(RestartDuplex);
    want=0;
    ctl->out_written=90*480;
    ring[2*(90*480-1)]=1920;
    assert(!sheng_audio_request(ShengAudioStartInput));
    assert(!sheng_audio_request(ShengAudioStartOutput));
    audioWorker(nullptr,0);
    assert(sim.terminated && !workerUp && !gBusy && !want && !micWant && !playbackError);
    assert(sim.graphs==2 && starts==2 && stops==2 && micOpens==2 && micStops==2);
    assert(sim.settles==2 && sim.unmutes==2 && sim.accepted==6);
    checkCleared();
    std::fprintf(stderr,"replay: 2 duplex sessions, old token rejected, 1 + 5 periods, visible after Stop=%u\n",
                 unsigned(exposed));
    return !exposed;
}
} // namespace replay
