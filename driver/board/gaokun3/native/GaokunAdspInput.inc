// SPDX-License-Identifier: BSD-2-Clause-Patent
// R35 VA capture. GLINK has exactly one owner (gBusy). Only coreaudiod may
// consume PCM. Diagnostics export aggregate counters when stopped.
struct MicStats {
    uint32_t mode=0,step=0,clk=0,mux=0,tx=0,frames=0,peak=0,nonzero=0,clipped=0;
    uint64_t magnitude=0;
    int error=0;
    bool restored=false;
    void accept(const int16_t *src,unsigned n) {
        frames+=n;
        for (unsigned i=0;i<n;++i) {
            int x=src[i];
            unsigned v=unsigned(x<0?-x:x);
            if (v>peak) peak=v;
            if (v) ++nonzero;
            if (v>=32767) ++clipped;
            magnitude+=v;
        }
    }
};
MicStats mic{};
static bool micFault=false;
#include "GaokunMicBias.inc"
#include "GaokunMicService.inc"
// Both streams share a GLINK channel. One poll drives both queues and
// each ticket is retired only by its endpoint, token, handle and address.
struct CapturePump {
    uint8_t *cpu;
    uint32_t handle;
    unsigned limit=UINT32_MAX;
    uint64_t deadline=timeUs()+500000;
    MicTimeline timeline{framesNow()};
    const uint32_t session=__atomic_load_n(&micWant,__ATOMIC_ACQUIRE);
    bool current() const {
        return session && session==__atomic_load_n(&micWant,__ATOMIC_ACQUIRE);
    }
    int pump(bool drain,bool &drained) {
        if (input.error) return -EIO;
        while (input.pop([&](unsigned i,MicPeriod::Samples s){
            __asm__ volatile("dsb sy":::"memory");
            auto *buf=cpu+i*MicQueue::stride;
            // R35 blanks the first six periods while the decimator settles.
            const auto *src=reinterpret_cast<const int16_t *>(buf+s.offset);
            if (input.done>=6 && current()) {
                mic.accept(src,s.frames);
                sendMicPeriod(timeline,src,s.frames,session);
            } else timeline.cursor+=s.frames;
            bzero(buf,MicPeriod::bytes);
        })) deadline=timeUs()+250000;
        if (drain || !current()) limit=input.sent;
        // A cancelled READ that only got Again has no DSP owner. A late
        // wake is harmless once every accepted ticket has been retired.
        if (input.done==limit) {drained=true;return 0;}
        if (timeUs()>=deadline) return -ETIMEDOUT;
        while (input.sent<limit && input.outstanding()<MicQueue::depth) {
            if (!++gState.token) ++gState.token;
            MicPeriod ticket{CaptureDma::address+(input.sent%MicQueue::slots)*MicQueue::stride,handle,gState.token};
            uint8_t msg[64]{};
            const unsigned n=ticket.request(msg,sizeof msg);
            if (!n) return -EINVAL;
            __asm__ volatile("dsb sy":::"memory");
            const auto rc=qcom_glink_send(&gGlink,gAudioCh,msg,n);
            if (rc==QcomGlinkAgain) break;
            if (rc!=QcomGlinkOk || !input.push(ticket)) {input.error=2;return -EIO;}
            // Stop can arrive inside send. Do not refill the rest of the
            // four-deep queue before starting the drain.
            if (!current()) limit=input.sent;
        }
        drained=input.done==limit;
        return 0;
    }
};
static_assert(CaptureDma::bytes==MicQueue::stride*MicQueue::slots);
static int readPeriods(uint8_t *cpu,uint32_t handle) {
    CapturePump pump{cpu,handle};
    bool drained=false;
    while (!drained) {
        if (serviceSlave() || !gAudioCh || !gAudioCh->up || qcom_glink_poll(&gGlink)<0 ||
            gGlink.broken) return -EIO;
        // After a drain is latched only the outstanding READs matter.
        const bool switchToDuplex=pump.limit==UINT32_MAX && requested(want) && recentOutput();
        if (int err=pump.pump(switchToDuplex,drained)) return err;
        if (!drained) (void)waitMs(pcmWaitMs(pump.limit==UINT32_MAX,input.outstanding()==MicQueue::depth));
    }
    return 0;
}
static int startCapture(AudioMapResult &r,void *cpu) {
    mic.step=2;
    return withAudioMap<CaptureDma>(r,gState.token,gGraphReply,exchange<GraphReply>,[&](uint32_t handle) {
        mic.step=3;
        int rc=gGraph.withStream(gState.token,graphRequest,[&]{
            mic.step=4;
            const int err=runPcmGraph(AR_SG_MIC,AR_SG_REC,[&]{
                mic.step=5;
                int e=readPeriods(static_cast<uint8_t *>(cpu),handle);
                mic.error=e;
                return e;
            });
            if (!err) mic.step=6;
            return err;
        },true);
        if (gGraph.uncertain() || input.outstanding() || input.error) r.pending=true;
        return rc;
    });
}
static int startDuplex(AudioMapResult &r,void *cpu) {
    auto *out=static_cast<uint8_t *>(cpu);
    both.overlap=both.signal=0;
    return withAudioMap<DuplexDma>(r,gState.token,gGraphReply,exchange<GraphReply>,[&](uint32_t handle){
        pcm={};pcm.base=AudioDma::address;pcm.handle=handle;
        PlaybackGraph record{};
        unsigned steps=0;
        const int rc=gGraph.withStream(gState.token,graphRequest,[&]() -> int {
            int e=record.withStream(gState.token,graphRequest,[&]{
                return runPcmGraph(AR_SG_SPEAKER,AR_SG_PLAY,[&]{
                    int err=runPcmGraph(AR_SG_MIC,AR_SG_REC,[&]{
                        CapturePump pump{out+AudioDma::bytes,handle};
                        return deliverPeriods(out,[&](bool drain,bool &drained){
                            unsigned before=input.done;
                            const int result=pump.pump(drain,drained);
                            if (pcm.done && !drain) both.overlap+=input.done-before;
                            return result;
                        });
                    },record,steps);
                    // Never cross an unacknowledged capture command.
                    if (record.pending) gGraph.pending=record.pending;
                    return err;
                });
            },true);
            if (record.uncertain()) gGraph.pending=16;
            return e;
        });
        if (gGraph.uncertain() || pcm.count || input.outstanding() || input.error) r.pending=true;
        pcm.handle=0;
        both.signal=mic.nonzero;
        if (!rc && !r.pending) mic.step=6;
        return rc;
    });
}
template<class Work> static int withTx(MacroIo &io,Work run) {
    SpeakerWindow pins{};
    if (!pins.open(0x033c6000,0x2000)) return -ENOMEM;
    auto capture=[&]() -> int {
        VaMic<MacroIo::Reg,SpeakerWindow> va{io.va,pins};
        mic.step=1;
        int rc=va.begin(false); // R35 DMIC1, DIV4, 16 dB
        mic.clk=va.clk;mic.tx=va.tx;mic.mux=va.mux;
        if (!rc) rc=run();
        mic.restored=va.stop();
        if (!mic.restored) {micFault=true;return -EIO;}
        return rc;
    };
    return withBias(io.va,capture);
}
static int runDuplex(Swr &s,MacroIo &io) {
    return withTx(io,[&]{return runPlayback(s,io);});
}
static int runCapture() {
    if (!macroReady || vaId!=0x201 || vaMclk || wsaMclk || wsaSwr ||
        !wsaRead.restored || micFault) return -EBUSY;
    MacroIo io{};
    if (!io.va.open(0x03370000,4096) || !io.wsa.open(0x03240000,4096) ||
        !io.swr.open(0x03250000,8192,true)) return -ENOMEM;
    wsaRead={};
    return wsaRead.withClocks(io,[&]{
        return withTx(io,[]{return withPcmDma(audioRoute,audioMap,startCapture,AudioAccess::Capture);});
    });
}
