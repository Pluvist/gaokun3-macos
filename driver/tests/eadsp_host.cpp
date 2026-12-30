// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run with python -B tests/eadsp_host.py. All time, GLINK and bus IO is simulated.
#include "GaokunAdspCapture.h"
#include "GaokunAdspSafe.h"
#include "GaokunAdspStream.h"
#include "GaokunAdspSwr.h"
#include "ShengAudioAbi.h"
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#ifdef NDEBUG
#error "This test needs assertions enabled"
#endif

using namespace gaokun::adsp_board;

enum Scenario { Idle, StopScan, SwitchScan, BlockedStop, DelayedStop, LostAck,
                StopFifo, StopSettle, Play, Underrun, Stalled, ToDuplex, DuplexStop,
                Queued, StopRead, CancelRead, StalledRead, LostRead, LateDuplex, LostDuplex,
                RetryInput, FatalInput, StaleRead, MidPublish, WrapBounds,
                OneCredit, CreditRestart, CreditError, ReadBatch, Recover, RestartDuplex, BeforeCommit,
                SettleInput, SettleOutput, SettleDuplicate, EmptyClient, SilentClient,
                DrainClock, LostDrain, LateTail, RetryOutput, ExtendMix, OverlapMix, SameHints };
static struct {
    Scenario mode;
    uint64_t us, stalledAt, detected;
    unsigned scans, sleeps, polls, waits, attempts, clears, unmutes, settles, first;
    unsigned graphs, accepted, wakes, partial, extra, fullTail, lastReadUs;
    uint32_t pending;
    bool retried, stale;
    bool running, stopped, terminated, recorded, restart, credit;
} sim;
static ShengAudioControl control{};
static int16_t ring[2*SHENG_AUDIO_RING_FRAMES];
alignas(8) static uint8_t dma[PcmQueue::stride*PcmQueue::slots];
alignas(8) static uint8_t micDma[MicQueue::stride*MicQueue::slots];
static QcomGlink gGlink{};
static QcomGlinkChannel channel{}, *gAudioCh=&channel;
static PcmQueue pcm{};
static MicQueue input{};
static WsaPair spk{};
static bool speakerFault=false, gBusy=false;
static struct { bool retained, pending; } audioMap;
static struct { uint32_t token; int error; unsigned stage; } gState;
struct IOBufferMemoryDescriptor;
using wait_result_t=int;
static int current_thread() { return 1; }
static void thread_set_thread_name(int,const char *) {}
static void thread_terminate(int) { sim.terminated=true; }
static void absolutetime_to_nanoseconds(uint64_t now,uint64_t *ns) { *ns=now; }
static uint64_t mach_absolute_time();
static void IOSleep(unsigned ms);
static int serviceSlave() { return 0; }
namespace edges {
static bool mix() { return sim.mode==ExtendMix || sim.mode==OverlapMix || sim.mode==SameHints; }
static bool idle() { return sim.mode==EmptyClient || sim.mode==SilentClient || mix(); }
static bool settling() { return sim.mode==SettleInput || sim.mode==SettleOutput || sim.mode==SettleDuplicate; }
static void waitForRead();
static void restartOutput();
static int run(bool);
}
static void (*duringWait)();
static void waitMs(unsigned ms) {
    assert((ms==3 || ms==10) && ++sim.waits<=200);
    if (duringWait) {
        // Inject the client sequence 1 ms into a blocked transfer, no IRQ.
        auto fn=duringWait;
        duringWait=nullptr;
        const auto before=sim.wakes;
        sim.us+=1000;
        fn();
        if (sim.wakes==before) sim.us+=(ms-1)*1000;
        return;
    }
    if (edges::idle() && ms==10) return edges::waitForRead();
    if (sim.mode==RetryOutput && sim.pending && !sim.retried) {
        assert(ms==3);
        sim.us+=1000;
        return edges::restartOutput();
    }
    if (sim.mode==LostDrain && pcm.sent==101 && !sim.stalledAt) sim.stalledAt=sim.us;
    // After the last duplex READ or 101 silent WRITEs, schedule the full
    // drain queue's next completion one period later. Early polls retire nothing.
    const bool stopping=sim.mode==SettleDuplicate && sim.running;
    if (stopping && input.outstanding() && input.outstanding()<MicQueue::depth) assert(ms==3);
    const bool tail=stopping && !input.outstanding();
    if ((tail || (sim.mode==DrainClock && pcm.sent>=101)) && pcm.count==PcmQueue::depth) {
        if (tail && !sim.partial) ++sim.fullTail;
        const auto elapsed=ms<10-sim.partial ? ms : 10-sim.partial;
        sim.us+=elapsed*1000;
        sim.partial=(sim.partial+elapsed)%10;
        return;
    }
    // A late scheduler wake and an immediate client wake both occur in practice.
    if (sim.mode==DelayedStop || sim.mode==CancelRead ||
        (sim.mode==LateDuplex && sim.waits==1)) sim.us+=500000;
    else if (sim.mode!=BlockedStop || sim.waits!=1) sim.us+=ms*1000;
}
static void zeroSlot(void *data,size_t bytes) {
    if (bytes==PcmQueue::bytes) ++sim.clears;
    std::memset(data,0,bytes);
}
#define bzero zeroSlot
#include "Output.inc"

// Run the request path synchronously. Thread creation only assigns ownership.
using thread_t=void *;
using event_t=void *;
enum { THREAD_UNINT, THREAD_WAITING, THREAD_CONTINUE_NULL, THREAD_AWAKENED, KERN_SUCCESS=0 };
static uint32_t micReady=1;
static ShengAudioControl inputControl{},*micControl=&inputControl;
struct IOLock { bool held; };
[[maybe_unused]] static IOLock lockImage{},*micPublishLock=&lockImage;
static void (*beforeLock)();
[[maybe_unused]] static void IOLockLock(IOLock *lock) {
    if (beforeLock) {
        auto fn=beforeLock;
        beforeLock=nullptr;
        fn();
    }
    assert(!lock->held);
    lock->held=true;
}
[[maybe_unused]] static void IOLockUnlock(IOLock *lock) { assert(lock->held);lock->held=false; }
static int assert_wait(event_t,int) { assert(false);return 0; }
static void thread_block(int) { assert(false); }
static void clear_wait(int,int) { assert(false); }
static void thread_wakeup(event_t) {}
static void wakeAdsp(unsigned bits) { assert(bits==4);++sim.wakes; }
static int kernel_thread_start(decltype(&audioWorker) fn,void *,thread_t *) {
    assert(fn==audioWorker);
    return KERN_SUCCESS;
}
static void thread_deallocate(thread_t) {}
#include "Request.inc"
static void restartInput() {
    assert(!sheng_audio_request(ShengAudioStopInput));
    assert(!sheng_audio_request(ShengAudioStartInput));
}
static uint64_t mach_absolute_time() {
    if (sim.restart) {sim.restart=false;restartInput();}
    if (sim.mode==StopScan) want=0;
    if (sim.mode==SwitchScan) { want=0;micWant=1; }
    return sim.us*1000;
}
static int play();
static int runClocks(unsigned mode) {
    assert(sim.mode==RetryOutput && mode==14 && gBusy && workerUp && ++sim.graphs==1);
    return play();
}
static void IOSleep(unsigned ms) {
    sim.us+=ms*1000;
    if (ms==5) {
        assert(sim.mode==SwitchScan && gBusy && !sim.sleeps);
        ++sim.sleeps;
        gBusy=false;
    } else if (ms==20) {
        ++sim.settles;
        sim.first=pcm.sent;
        if (edges::settling() && sim.graphs==1) {
            if (sim.mode==SettleInput) assert(!sheng_audio_request(ShengAudioStopInput));
            if (sim.mode==SettleOutput) assert(!sheng_audio_request(ShengAudioStopOutput));
            assert(!sheng_audio_request(ShengAudioStartInput));
            assert(!sheng_audio_request(ShengAudioStartOutput));
        }
        if (sim.mode==StopSettle) want=0;
    } else {
        assert(ms==10 && !gBusy && ++sim.sleeps<=100);
        if (sim.mode==RetryOutput) assert(!sheng_audio_request(ShengAudioStopOutput));
        if (sim.sleeps==100 || sim.mode==StopScan) want=0;
    }
}

// Use the production PA guard against in-memory WSA register images.
static struct Bus {
    struct { void delay(unsigned us) { sim.us+=us; } } mmio;
    uint8_t regs[3][0x4000]{};
    bool waitWrDone() {
        if (sim.mode==StopFifo) want=0;
        return true;
    }
    int readReg(unsigned d,unsigned reg,uint8_t *v) { *v=regs[d][reg];return 0; }
    int writeReg(unsigned d,unsigned reg,uint8_t v) { regs[d][reg]=v;return 0; }
    int updateReg(unsigned d,unsigned reg,unsigned mask,unsigned v) {
        return writeReg(d,reg,(regs[d][reg]&~mask)|(v&mask));
    }
} bus,*wire=&bus;
static struct Route {
    bool mute(bool on) {
        if (on) sim.stopped=true;
        else ++sim.unmutes;
        return true;
    }
} rx,*route=&rx;
static struct Pins { void reset(bool low) { assert(low); } } *activePins=nullptr;
#include "Playback.inc"

struct CaptureDma {
    static constexpr uint64_t address=0x110208000ull;
    static constexpr unsigned bytes=sizeof dma;
};
static struct {
    void accept(const int16_t *,unsigned) {
        assert(edges::settling() || edges::idle() || sim.mode==StaleRead || sim.mode==MidPublish ||
               sim.mode==BeforeCommit || sim.mode==OneCredit || sim.mode==ReadBatch || sim.mode==RestartDuplex);
        ++sim.accepted;
    }
} mic;
static int16_t micRing[kRingFrames];
constexpr unsigned micBytes=sizeof micRing;
#include "MicPublish.inc"
static bool countScan() {
    ++sim.scans;
    const bool found=recentOutput();
    if (found && edges::mix()) sim.detected=sim.us;
    return found;
}
#define recentOutput countScan
#include "Input.inc"
#undef recentOutput
#undef bzero

namespace replay { static int serveInput(bool); }
static int serveInput(bool together) {
    if (edges::settling() || edges::idle()) return edges::run(together);
    if (sim.mode==RestartDuplex) return replay::serveInput(together);
    assert(!together && gBusy && workerUp);
    if (sim.mode==RetryInput || sim.mode==FatalInput) {
        assert(++sim.graphs<=3);
        if (sim.graphs==3) {
            assert(!sheng_audio_request(ShengAudioStopInput));
            return 0;
        }
        sim.polls=sim.waits=0;
        const int rc=readPeriods(micDma,pcm.handle);
        assert(rc==-ETIMEDOUT);
        if (sim.mode==FatalInput) audioMap.pending=true;
        else restartInput(); // while unwinding the expired graph
        return rc;
    }
    assert(sim.mode==SwitchScan && !sim.recorded);
    sim.recorded=true;micWant=0;
    return 0;
}

static bool complete(bool read,unsigned slot,uint32_t token,unsigned frames=MicPeriod::frames) {
    const auto address=read ? input.tickets[slot].address : pcm.base+slot*PcmQueue::stride;
    const unsigned size=read ? 80 : 40;
    uint8_t msg[80]{};
    writeLe32(msg,(6u<<4)|(size<<8));
    writeLe32(msg+4,GPR_DOMAIN_APPS|(GPR_DOMAIN_ADSP<<8));
    writeLe32(msg+8,read ? AR_IID_REC_SHMEM : AR_IID_PLAY_SHMEM);
    writeLe32(msg+12,kGraphPort);
    writeLe32(msg+16,token);
    writeLe32(msg+20,read ? AR_OP_READ_DONE : AR_OP_WRITE_DONE);
    auto *addr=msg+(read ? 28 : 24);
    writeLe32(addr,uint32_t(address));
    writeLe32(addr+4,uint32_t(address>>32));
    writeLe32(addr+8,pcm.handle);
    if (read) writeLe32(msg+40,frames*sizeof(int16_t));
    return read ? input.consume(msg,size) : pcm.consume(msg,size);
}
static void reset(Scenario);
#include "eadsp_replay.inc"
#include "eadsp_edges.inc"
extern "C" int qcom_glink_poll(QcomGlink *) {
    assert(++sim.polls<=201);
    if (sim.mode==LostDrain && pcm.sent==101) return 0;
    if (sim.partial) { ++sim.extra;return 0; }
    if (edges::settling() || edges::idle() || sim.mode==LateTail) return edges::poll();
    if (sim.mode==RestartDuplex) return replay::poll();
    if (sim.mode==OneCredit || sim.mode==CreditRestart || sim.mode==CreditError) {
        sim.credit=true;
        assert(pcm.count+input.outstanding()<=1);
        if (sim.polls==2) {
            if (sim.mode==CreditRestart) restartInput();
            if (sim.mode==CreditError) {input.error=1;return 0;}
        }
        if (pcm.done>=12 && input.done>=12) want=micWant=0;
    }
    if (sim.mode==LostRead || sim.mode==LostDuplex || sim.mode==FatalInput) return 0;
    // A new Start before the previous graph has retired its first READ.
    if (sim.mode==StopRead && sim.polls==2) {
        assert(input.sent==1);
        micWant=1;
    }
    if (sim.mode==LostAck) {
        if (pcm.count==PcmQueue::depth) want=0;
        return 0;
    }
    if (sim.mode==ToDuplex && sim.polls==2) want=1;
    if (!pcm.count && !input.outstanding()) return 0;
    const bool read=input.outstanding()!=0;
    const auto slot=read ? input.done%MicQueue::slots : pcm.done%PcmQueue::slots;
    assert(complete(read,slot,read ? input.tickets[slot].token : pcm.tokens[slot]));
    return 1;
}
extern "C" int qcom_glink_send(QcomGlink *,QcomGlinkChannel *,const void *data,uint32_t n) {
    ++sim.attempts;
    GprPacket pkt{};
    assert(gpr_decode(static_cast<const uint8_t *>(data),n,&pkt)==GprOk);
    if (sim.mode==Recover) return replay::recoverWrite(pkt);
    if (sim.mode==RetryOutput) return edges::retryWrite(pkt);
    if (sim.mode==RestartDuplex || edges::settling() || edges::idle() || sim.mode==LateTail) {
        assert(pkt.opcode==AR_OP_WRITE || pkt.opcode==AR_OP_READ);
        return QcomGlinkOk;
    }
    if (sim.mode==OneCredit || sim.mode==CreditRestart || sim.mode==CreditError) {
        assert(pkt.opcode==AR_OP_WRITE || pkt.opcode==AR_OP_READ);
        if (!sim.credit) return QcomGlinkAgain;
        sim.credit=false;
        return QcomGlinkOk;
    }
    if (pkt.opcode==AR_OP_READ) {
        if (sim.mode==ReadBatch) return QcomGlinkAgain;
        if (sim.mode==RetryInput) return QcomGlinkAgain;
        if (sim.mode==FatalInput) return QcomGlinkOk;
        if (sim.mode==CancelRead || sim.mode==LostRead || (sim.mode==StopRead && !input.sent))
            micWant=0;
        if (sim.mode==CancelRead || sim.mode==StalledRead) return QcomGlinkAgain;
        assert(sim.mode==ToDuplex || sim.mode==DuplexStop || sim.mode==LateDuplex ||
               sim.mode==StopRead || sim.mode==LostRead || sim.mode==LostDuplex);
        return QcomGlinkOk;
    }
    assert(pkt.opcode==AR_OP_WRITE && readLe32(pkt.payload+12)==PcmQueue::bytes);
    if (sim.mode==BlockedStop || sim.mode==DelayedStop || sim.mode==DuplexStop ||
        sim.mode==LateDuplex || sim.mode==LostDuplex) {
        want=0;
        return QcomGlinkAgain;
    }
    if (sim.mode==Stalled) return QcomGlinkAgain;
    sim.running|=bool(ctl->state&ShengAudioOutputRunning);
    const auto *samples=reinterpret_cast<int16_t *>(dma+pcm.slot()*PcmQueue::stride);
    // HAL publishes period 136 as the 101st silent WRITE is accepted.
    // Its last 224 frames wrap around to the front of the ring.
    if (sim.mode==Queued && pcm.sent==100) {
        ring[1]=1920;
        ctl->out_written=137*480;
    }
    const bool queued=sim.mode==Queued && pcm.sent==101;
    const bool soundFrame=sim.mode==Play && sim.settles && pcm.sent<sim.first+4;
    for (unsigned i=0;i<480;++i) {
        const auto pos=(pcm.sent-sim.first)*480+i+1;
        const int gain=soundFrame ? int(pos>960 ? 960 : pos) : 0;
        const int right=queued && i==256 ? 1 : 32767*gain/1920;
        assert(samples[2*i]==-32768*gain/1920 && samples[2*i+1]==right);
    }
    if (queued || (soundFrame && pcm.sent==sim.first+3)) want=0;
    return QcomGlinkOk;
}

static void reset(Scenario mode) {
    sim={};sim.mode=mode;
    serving=1;audioMap={};inputControl={};
    std::memset(micRing,0,sizeof micRing);
    std::memset(micDma,0,sizeof micDma);
    pcm={};pcm.base=0x110200000ull;pcm.handle=7;
    input={};channel.up=1;gState={};speakerFault=false;
    gBusy=false;workerUp=starts=stops=0;playbackError=0;
    bus={};
    control={};ctl=&control;g_outRing=ring;
    ctl->state=ShengAudioOutputReady;
    std::memset(dma,0,sizeof dma);
    std::memset(ring,0,sizeof ring);
    spk={};spk.checked=3;
    for (unsigned d=1;d<=2;++d) {
        spk.dev[d-1]=d;
        for (auto reg:kWsa883xInit) bus.regs[d][reg.reg]=reg.val;
        bus.regs[d][0x303d]=0xe2;
        bus.regs[d][0x344b]=1;
    }
    sourceMode=14;want=1;micWant=0;
}
static int play() {
    return deliverPeriods(dma,[](bool,bool &){assert(false);return -1;});
}
static bool stopWakeCases() {
    enum Action { ActiveStop, IdleClose, Reopen };
    bool pass=true;
    for (auto mode:{StalledRead,Stalled}) {
        const bool read=mode==StalledRead;
        for (auto action:{ActiveStop,IdleClose,Reopen}) {
            reset(mode);
            want=0;
            // One direction has already stopped. Its user client may close
            // while the other direction is waiting to retry a GLINK send.
            assert(!sheng_audio_request(read ? ShengAudioStartOutput : ShengAudioStartInput));
            assert(!sheng_audio_request(read ? ShengAudioStopOutput : ShengAudioStopInput));
            assert(!sheng_audio_request(read ? ShengAudioStartInput : ShengAudioStartOutput));
            if (!read) {
                ctl->out_written=30*kPeriodFrames;
                ring[2*ctl->out_written-1]=2;
                assert(recentOutput());
            }
            assert(sim.wakes==3 && workerUp);
            const auto &request=read ? micWant : want;
            const auto original=request;
            if (action==IdleClose) duringWait=[] {
                assert(!sheng_audio_request(sim.mode==StalledRead ? ShengAudioStopOutput : ShengAudioStopInput));
            };
            else if (action==Reopen) duringWait=[] {
                // Stop, close the old client, then reopen before the old
                // graph can observe the intermediate zero request.
                const bool input=sim.mode==StalledRead;
                const auto stop=input ? ShengAudioStopInput : ShengAudioStopOutput;
                assert(!sheng_audio_request(stop));
                assert(!sheng_audio_request(stop));
                assert(!sheng_audio_request(input ? ShengAudioStartInput : ShengAudioStartOutput));
            };
            else duringWait=[] {
                assert(!sheng_audio_request(sim.mode==StalledRead ? ShengAudioStopInput : ShengAudioStopOutput));
            };
            const auto rc=read ? readPeriods(micDma,pcm.handle) : play();
            assert(!duringWait && !pcm.sent && !input.sent && !sim.unmutes);
            const auto label=action==IdleClose?"idle":action==Reopen?"reopen":"active";
            std::fprintf(stderr,"stop %s during %s: wakes=%u attempts=%u waits=%u elapsed=%llu us\n",
                         label,read?"READ":"WRITE",sim.wakes-3,
                         sim.attempts,sim.waits,(unsigned long long)sim.us);
            if (action==IdleClose) {
                assert(rc==-ETIMEDOUT && speakerFault==!read && request && request==original);
                pass&=sim.wakes==3 && sim.attempts==167 && sim.waits==167 && sim.us==501000;
            } else {
                assert(!rc && !speakerFault && !(read ? want : micWant));
                if (action==Reopen) assert(workerUp && request && request!=original);
                else assert(!request);
                pass&=sim.wakes==(action==Reopen ? 5u : 4u) && sim.attempts==1 && sim.waits==1 && sim.us==1000;
            }
        }
    }
    // Stop still invalidates a Start that observed the old epoch but
    // hasn't published its request yet. No worker exists to wake here.
    reset(Idle);
    want=0;
    beforeLock=[] { assert(!sheng_audio_request(ShengAudioStopInput)); };
    assert(sheng_audio_request(ShengAudioStartInput)==-EAGAIN);
    assert(!beforeLock && !micWant && !workerUp && !lockImage.held);
    return pass && !sim.wakes;
}
static void restartCases() {
    reset(RetryInput);
    want=0;
    assert(!sheng_audio_request(ShengAudioStartInput));
    audioWorker(nullptr,0);
    assert(sim.graphs==3 && !playbackError && !workerUp && !micWant && !input.sent);
    reset(FatalInput);
    want=0;
    assert(!sheng_audio_request(ShengAudioStartInput));
    audioWorker(nullptr,0);
    assert(sim.graphs==1 && playbackError==-ETIMEDOUT && input.outstanding()==4);
    assert(sheng_audio_request(ShengAudioStartInput)==-EINVAL);
    // A late reply cannot make an uncertain DMA mapping reusable.
    assert(complete(true,0,input.tickets[0].token));
    assert(sheng_audio_request(ShengAudioStartInput)==-EINVAL);
    assert(!workerUp && !micWant && !micControl->in_written && audioMap.pending);
}

static void staleRead(Scenario mode) {
    reset(mode);
    want=0;
    assert(!sheng_audio_request(ShengAudioStartInput));
    // Seed the first publishable slot after the six warmup replies.
    constexpr unsigned slot=6;
    auto submit=[] {
        input.sent=input.done=slot;
        const auto token=++gState.token;
        assert(input.push({CaptureDma::address+slot*MicQueue::stride,pcm.handle,token}));
        return token;
    };
    auto *src=reinterpret_cast<int16_t *>(micDma+slot*MicQueue::stride);
    CapturePump old{micDma,pcm.handle};
    const auto before=submit();
    src[0]=7;
    if (mode==StaleRead) restartInput();
    assert(complete(true,slot,before));
    sim.restart=mode==MidPublish; // Stop/Start inside framesNow()
    if (mode==BeforeCommit) beforeLock=[] {
        assert(micRing[0]==7); // copy is complete but the writer has not committed it
        restartInput();
    };
    bool done=false;
    assert(!old.pump(true,done) && done && !input.outstanding() && !src[0]);
    assert(!beforeLock && !(micControl->state&ShengAudioInputRunning));
    assert(!micControl->in_written && !micControl->in_frames);
    assert(micRing[0]==(mode==BeforeCommit ? 7 : 0));
    assert(sim.accepted==(mode==StaleRead ? 0u : 1u));
    // Reuse the same handle and address. A duplicate old reply cannot
    // complete the new ticket. Check the exact published range across wrap.
    input={};
    CapturePump fresh{micDma,pcm.handle};
    fresh.timeline.cursor=kRingFrames-1;
    const auto after=submit();
    assert(!sheng_audio_request(ShengAudioStartInput)); // idempotent Start
    assert(after!=before && !complete(true,slot,before) && input.outstanding()==1 && !input.error);
    src[0]=1;src[1]=2;src[479]=3;
    micRing[kRingFrames-2]=4;micRing[479]=5;
    assert(complete(true,slot,after));
    assert(!fresh.pump(true,done) && done && !input.outstanding());
    assert(micControl->in_written==kRingFrames+479 && micControl->in_frames==480);
    assert(micRing[kRingFrames-1]==1 && micRing[0]==2 && micRing[478]==3);
    assert(micRing[kRingFrames-2]==4 && micRing[479]==5);
}

static void staleWrite() {
    reset(WrapBounds);
    // The next graph reuses slot zero and the map. Serial zero is reserved.
    gState.token=UINT32_MAX-1;
    auto submit=[] {
        PendingWrite write{};
        uint8_t packet[96]{};
        assert(write.prepare(pcm,gState.token,packet,false,[]{return 0u;}));
        write.accepted(pcm);
        return pcm.tokens[0];
    };
    const auto old=submit();
    assert(old==UINT32_MAX && complete(false,0,old) && !pcm.count);
    pcm.sent=pcm.done=0;
    const auto fresh=submit();
    assert(fresh==1 && !complete(false,0,old) && pcm.count==1 && !pcm.failed && !pcm.done);
    assert(complete(false,0,fresh) && pcm.done==1 && !pcm.count);
}

static void wrapBounds() {
    reset(WrapBounds);
    constexpr uint64_t start=136*480;
    SpeakerLevel level{};
    int16_t out[960]{};
    ring[2*(start-1)]=1;ring[1]=1920;ring[2*224]=2;
    for (auto end : {start+479,start+kRingFrames+1}) {
        ctl->out_written=end;
        out[0]=1;
        assert(!mixPeriod(136,out,level) && !level.frame && ring[1]==1920);
        for (auto sample : out) assert(!sample);
    }
    ctl->out_written=start+480;
    assert(mixPeriod(136,out,level) && out[513]==1 && !ring[1]);
    assert(ring[2*(start-1)]==1 && ring[2*224]==2);
}

// A shared GLINK channel may return only one usable TX intent per poll.
// Both endpoints must keep moving, including across the PA settle.
static bool oneCredit(Scenario mode) {
    reset(mode);
    sourceMode=26;micWant=1;
    CapturePump pump{micDma,pcm.handle};
    int rc=deliverPeriods(dma,[&](bool drain,bool &done){return pump.pump(drain,done);});
    std::fprintf(stderr,"one credit (%s): rc=%d reads=%u writes=%u settled=%u fault=%u\n",
                 mode==OneCredit?"steady":mode==CreditRestart?"restart":"error",
                 rc,input.done,pcm.sent,sim.settles,unsigned(speakerFault));
    if (mode==CreditRestart)
        return !rc && input.done==1 && !input.outstanding() && !pcm.sent && !sim.settles &&
               !micControl->in_written && micWant && !speakerFault && amp.muted==3;
    if (mode==CreditError)
        return rc==-EIO && input.outstanding()==1 && !pcm.sent && !sim.settles && speakerFault;
    return !rc && input.done>=12 && pcm.done>=18 && !pcm.count && !input.outstanding() &&
           sim.accepted>=6 && sim.settles==1 && sim.unmutes==1 && sim.stopped &&
           sim.first>=4 && amp.muted==3 && !speakerFault;
}

// A delayed poll returns four contiguous replies, out of wire order.
// Preserve the previous period and blank only the actual hole across wrap.
static bool readBatch(unsigned delay,unsigned frames=480) {
    reset(ReadBatch);
    micWant=1;
    constexpr unsigned start=kRingFrames-1500, previous=start+480;
    CapturePump pump{micDma,pcm.handle};
    pump.timeline.cursor=start;
    input.sent=input.done=6;
    auto queue=[](int16_t value) {
        const auto i=input.sent%MicQueue::slots;
        assert(input.push({CaptureDma::address+i*MicQueue::stride,pcm.handle,++gState.token}));
        auto *samples=reinterpret_cast<int16_t *>(micDma+i*MicQueue::stride);
        for (unsigned n=0;n<480;++n) samples[n]=value;
    };
    auto reply=[](unsigned n,unsigned count) {
        const auto i=(input.done+n)%MicQueue::slots;
        assert(complete(true,i,input.tickets[i].token,count));
    };
    for (auto &v:micRing) v=-1;
    queue(7);reply(0,480);
    bool drained=false;
    sim.us=1400000;
    assert(!pump.pump(false,drained) && !drained && micControl->in_written==previous);
    for (int16_t value=8;value<=11;++value) queue(value);
    for (auto i:{3,1,0,2}) reply(i,frames);
    sim.us+=(4*frames+delay)*1000/48;
    assert(!pump.pump(true,drained) && drained && !input.outstanding());
    const auto gap=delay>1440?delay:0;
    const auto first=previous+gap;
    const auto end=first+4*frames;
    std::fprintf(stderr,"batch frames=%u delay=%u: previous=%d end=%llu expected=%u\n",
                 frames,delay,int(micRing[start]),(unsigned long long)micControl->in_written,end);
    if (micControl->in_written!=end || micControl->in_frames!=480+4*frames) return false;
    for (unsigned i=start;i<end;++i) {
        const int expected=i<previous ? 7 : i<first ? 0 : 8+int((i-first)/frames);
        if (micRing[i%kRingFrames]!=expected) return false;
    }
    return true;
}

static void overlapAfterUnderrun() {
    reset(Idle);
    sim.us=1349999; // one frame before period 135
    constexpr unsigned start=136*480;
    assert(framesNow()==start-481);
    const auto prior=under;
    SpeakerLevel level{SpeakerLevel::attack};
    int16_t out[960]{};
    ring[2*(start-2)+1]=-2;
    ctl->out_written=start-1;
    out[0]=1;
    assert(!recentOutput() && !mixPeriod(135,out,level));
    for (auto v:out) assert(!v);
    assert(under==prior+1 && ring[2*(start-2)+1]==-2);

    // Advance to period 136 across wrap, with one elapsed frame and an
    // incomplete tail. Mix the final four right samples at the same cursor.
    sim.us+=10000;
    assert(framesNow()==start-1);
    ring[2*(start-1)]=INT16_MAX;
    ring[2*224]=INT16_MIN;
    ctl->out_written=start+480+479;
    assert(!recentOutput());
    for (unsigned i=220;i<224;++i) ring[2*i+1]=-2;
    assert(recentOutput() && mixPeriod(136,out,level));
    for (unsigned i=0;i<480;++i)
        assert(!out[2*i] && out[2*i+1]==(i>=476 ? -1 : 0));
    assert(!recentOutput() && under==prior+1 && ctl->out_written==start+480+479);
    assert(ring[2*(start-1)]==INT16_MAX && ring[2*224]==INT16_MIN);
}

static bool silentOutput() {
    reset(Idle);
    ctl->out_written=14400;
    for (auto &v:ring) v=1;
    ring[1]=-1;
    SpeakerLevel level{SpeakerLevel::attack};
    int16_t out[960]{};
    const bool triggered=recentOutput();
    assert(mixPeriod(0,out,level));
    for (auto v:out) assert(!v);
    std::fprintf(stderr,"+/-1 at full ramp: trigger=%u, mixed peak=0\n",unsigned(triggered));
    ring[2*14399+1]=-2;
    return !triggered && recentOutput();
}

int main() {
    if (!edges::check()) return 1;
    if (!stopWakeCases()) return 1;
    replay::recover();
    const bool fenced=replay::restartDuplex();
    const bool fair=oneCredit(OneCredit), restart=oneCredit(CreditRestart), error=oneCredit(CreditError);
    const bool shortDelay=readBatch(480), gap=readBatch(1920), quiet=silentOutput();
    const bool shortReads=readBatch(1920,240);
    assert(fenced && fair && restart && error && shortDelay && gap && quiet && shortReads);
    restartCases();
    staleRead(StaleRead);
    staleRead(MidPublish);
    staleRead(BeforeCommit);
    staleWrite();
    wrapBounds();
    overlapAfterUnderrun();
    reset(Idle);
    workerUp=1;ctl->out_written=48000;
    audioWorker(nullptr,0);
    assert(sim.terminated && !gBusy && !workerUp && !starts && sim.sleeps==100);
    reset(StopScan);
    workerUp=1;
    audioWorker(nullptr,0);
    assert(sim.terminated && !workerUp && !sim.sleeps);
    // A pending recording replaces audible playback during the scan.
    reset(SwitchScan);
    gBusy=true;workerUp=1;ctl->out_written=480;ring[959]=2;
    audioWorker(nullptr,0);
    assert(sim.terminated && sim.recorded && sim.sleeps==1 && !workerUp && !gBusy && !starts);
    reset(BlockedStop);
    assert(!play() && !pcm.sent && sim.attempts==1 && sim.waits==1 && !sim.us && !speakerFault);
    reset(DuplexStop);
    sourceMode=26;micWant=1;
    CapturePump pump{micDma,pcm.handle};
    assert(!deliverPeriods(dma,[&](bool drain,bool &done){return pump.pump(drain,done);}));
    assert(!pcm.sent && sim.attempts==5 && input.done==4 && !input.outstanding() && !speakerFault);
    reset(LostAck);
    assert(play()==-ETIMEDOUT && pcm.count==4 && !pcm.done && sim.us==501000 && speakerFault);
    reset(DelayedStop);
    ctl->out_frames=480;
    assert(!play() && !pcm.sent && !ctl->out_frames && sim.attempts==1 && sim.us==500000 && !speakerFault);
    reset(Play);
    channel.up=0;
    assert(play()==-EIO && !sim.polls && !sim.attempts && !sim.waits && speakerFault);
    reset(Stalled);
    assert(play()==-ETIMEDOUT && !pcm.sent && sim.us==501000 && sim.attempts==167 && speakerFault);
    reset(StopFifo);
    assert(!play() && !sim.settles && !sim.unmutes && !amp.enabled && amp.muted==3);
    assert(!pcm.count && pcm.done==13 && !sound);
    reset(StopSettle);
    assert(!play() && sim.settles==1 && !sim.unmutes && !sim.running && sim.stopped);
    assert(pcm.done==sim.first+6 && !pcm.count && !sound && amp.muted==3);
    reset(Play);
    // 1320 ms + 4 virtual 3 ms waits + 4 ms DRE + 20 ms settle -> period 136, across ring wrap.
    sim.us=1320000;
    ctl->out_written=140*480;
    for (unsigned i=136*480;i<140*480;++i) {
        ring[2*(i%kRingFrames)]=INT16_MIN;ring[2*(i%kRingFrames)+1]=INT16_MAX;
    }
    assert(!play() && sim.running && sim.unmutes==1 && sim.stopped && amp.muted==3);
    assert(pcm.done==sim.first+4+6 && !pcm.count && sound==4 && peak==16384 && !under);
    assert(ctl->out_frames==pcm.done*480 && ctl->state==ShengAudioOutputReady);
    assert(sim.clears==pcm.done-4);
    for (auto sample:ring) assert(!sample);
    reset(Underrun);
    assert(!play() && !sound && sim.clears==pcm.done && under==101-sim.first);
    assert(pcm.done==105 && !pcm.count && amp.muted==3 && !speakerFault);
    // 380 ms + 36 ms setup rounds to period 42. Seven primes and
    // 94 silent periods put the next mix exactly at period 136.
    reset(Queued);
    sim.us=380000;
    ctl->out_written=136*480;
    assert(!play() && sim.first==7 && sound==1 && peak==1 && !ring[1]);
    assert(pcm.done==108 && !pcm.count && !speakerFault);
    // Stop inside the first READ, then restart. Only drain the accepted request.
    reset(StopRead);
    want=0;micWant=1;
    assert(!readPeriods(micDma,pcm.handle) && input.sent==1 && input.done==1 && micWant);
    // Stop and wake exactly at the deadline with no accepted READ.
    reset(CancelRead);
    want=0;micWant=1;
    assert(!readPeriods(micDma,pcm.handle) && !input.sent && sim.attempts==1 && sim.us==500000);
    reset(StalledRead);
    want=0;micWant=1;
    assert(readPeriods(micDma,pcm.handle)==-ETIMEDOUT && !input.sent && sim.us==501000);
    reset(LostRead);
    want=0;micWant=1;
    assert(readPeriods(micDma,pcm.handle)==-ETIMEDOUT && input.outstanding()==1 && sim.us==501000);
    // First WRITE cancelled, READs still arriving. The capture watchdog
    // owns the drain even if the unsent WRITE would have expired.
    reset(LateDuplex);
    sourceMode=26;micWant=1;
    CapturePump late{micDma,pcm.handle};
    assert(!deliverPeriods(dma,[&](bool drain,bool &done){return late.pump(drain,done);}));
    assert(!pcm.sent && sim.attempts==5 && input.done==4 && !input.outstanding() && !speakerFault);
    reset(LostDuplex);
    sourceMode=26;micWant=1;
    CapturePump lost{micDma,pcm.handle};
    assert(deliverPeriods(dma,[&](bool drain,bool &done){return lost.pump(drain,done);})==-ETIMEDOUT);
    assert(!pcm.sent && input.outstanding()==4 && speakerFault && sim.us==501000);
    reset(ToDuplex);
    want=0;micWant=1;ctl->out_written=14400;ring[2*14399]=2;
    assert(!readPeriods(micDma,pcm.handle) && input.done==4 && !input.outstanding());
    assert(sim.attempts==4 && sim.scans==1);
    std::puts("eadsp: worker ownership, cancellation, missing ACKs, PA settle, stereo wrap, queued restart and duplex deadlines passed");
}
