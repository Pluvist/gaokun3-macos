// SPDX-License-Identifier: BSD-2-Clause-Patent
// No hardware interface. Generate R35 packets and inject replies in memory.
#include "GaokunAdspCapture.h"
#include "GaokunAdspPcm.h"
#include "GaokunVaMic.h"
#include "GaokunMicBias.h"
#include "GaokunMicInput.h"
#include <cassert>
#include <initializer_list>
#include <cstdio>

using namespace gaokun::adsp_board;

struct WcdBus {
    struct Read {
        uint32_t id=0x01170223;
        uint32_t r32(unsigned off) {
            if (off==kSwrCompStatus) return 1;
            if (off==kSwrMcpSlvStatus) return 4;
            if (off==kSwrSlvDevId1Base+8) return id;
            if (off==kSwrSlvDevId2Base+8) return 13;
            return 0;
        }
        void delay(unsigned) {}
    } mmio;
    unsigned writes=0;
    uint8_t selector=0;
    bool fail=false,unresponsive=false;
    bool waitWrDone() const { return true; }
    int readReg(unsigned dev,unsigned addr,uint8_t *v) {
        assert(dev==1 && (addr==0x3022 || addr==0x3403 || addr==0x3404));
        if (unresponsive) return -60;
        *v=selector;
        return 0;
    }
    int updateReg(unsigned dev,unsigned addr,unsigned mask,unsigned val) {
        assert(dev==1 && addr!=0x3023 && addr!=0x3025);
        ++writes;
        if (addr==0x3022) {
            if (mask==0xc0 && val) assert(selector==0x10 && val==0x40);
            selector=uint8_t((selector&~mask)|(val&mask));
            if (mask==0x3f && fail) selector=0x17;
        }
        return 0;
    }
};
static void biasTest() {
    WcdBus bus{};
    MicBias b{};
    bus.mmio.id=0x02170123;  // incorrect manufacturer and part byte order
    assert(b.identify(bus) && b.enable(bus) && !bus.writes);
    bus.mmio.id=0x01170224;
    assert(b.identify(bus) && b.enable(bus) && !bus.writes);
    bus.mmio.id=0x01170223;
    assert(!b.identify(bus));
    bus.unresponsive=true;
    assert(!b.responsive(bus) && b.result==-60 && !bus.writes);
    bus.unresponsive=false;
    bus.selector=0x50;
    assert(b.responsive(bus));
    assert(b.enable(bus) && !bus.writes);
    bus.selector=0;
    assert(b.responsive(bus));
    bus.fail=true;
    assert(b.enable(bus) && bus.selector==0x17 && !(bus.selector&0xc0));
    assert(b.disable(bus));
    bus.fail=false;
    assert(!b.enable(bus) && bus.selector==0x50);
    assert(b.disable(bus) && bus.selector==0x10);
}

struct Registers {
    uint32_t words[2048]{},writes=0;
    uint32_t read(unsigned off) { assert(off<8192 && !(off&3));return words[off/4]; }
    void w32(unsigned off,uint32_t val) { (void)read(off);words[off/4]=val;++writes; }
    void upd32(unsigned off,uint32_t mask,uint32_t val) { w32(off,(read(off)&~mask)|(val&mask)); }
    void sleep(unsigned) {}
};
static void microphone() {
    for (bool zero:{true,false}) {
        Registers va{},pins{};
        va.w32(0x94,128);
        VaMic<Registers,Registers> route{va,pins};
        assert(!route.begin(zero));
        assert(route.tx==0x24 && route.clk==(zero?0u:5u) && route.mux==(zero?0u:32u));
        assert(route.stop() && va.read(0x94)==128 && va.read(0x400)==0 && va.read(0x84)==0);
        assert(!pins.read(0) && !pins.read(4096) && !pins.read(4) && (!pins.writes)==zero);
        va.w32(0x400,32);
        assert(route.begin(zero)!=0 && route.stop() && va.read(0x400)==32);
        va.w32(0x400,0);
        pins.w32(0,8);
        assert(route.begin(false)!=0 && route.stop() && pins.read(0)==8);
    }
    for (unsigned fail=0;fail<=6;++fail) {
        unsigned token=0,steps=0;
        PlaybackGraph capture{};
        auto rpc=[&](const uint8_t *,unsigned,GraphReply expected,uint32_t &result,bool &sent) {
            sent=true;
            assert(expected.token==token && expected.source==AR_APM_IID);
            result=++steps==fail ? 7:0;
            return result?-1:0;
        };
        int rc=capture.withStream(token,rpc,[]{return 0;},true);
        assert((rc!=0)==(fail!=0));
        assert(capture.uncertain()==(fail>=5));
        if (!fail) assert(capture.closed==3 && steps==6 && capture.confirmed==0x6f);
    }
}

static void duplex() {
    constexpr uint32_t handle=51;
    PcmQueue tx{};MicQueue rx{};
    tx.base=0x110200000ull;tx.handle=handle;
    uint8_t pkt[96]{};
    GprPacket p{};
    p.src_domain=GPR_DOMAIN_ADSP;p.dst_domain=GPR_DOMAIN_APPS;p.dst_port=kGraphPort;
    for (unsigned i=0;i<100;++i) {
        const uint64_t out=tx.base+tx.slot()*PcmQueue::stride;
        const MicPeriod in{out+32768,handle,2*i+1};
        assert(rx.push(in));
        assert(tx.packet(pkt,sizeof pkt,in.token+1));
        tx.accepted(in.token+1);
        uint32_t read[14]={0,uint32_t(in.address),1,handle,960,12345};
        uint32_t written[4]={uint32_t(out),1,handle,0};
        p.src_port=AR_IID_REC_SHMEM;p.opcode=AR_OP_READ_DONE;p.token=in.token;
        auto n=gpr_encode(pkt,sizeof pkt,&p,read,sizeof read);
        assert(n && !tx.consume(pkt,n) && rx.consume(pkt,n));
        assert(!tx.failed && tx.count==1);
        p.src_port=AR_IID_PLAY_SHMEM;p.opcode=AR_OP_WRITE_DONE;p.token=in.token+1;
        n=gpr_encode(pkt,sizeof pkt,&p,written,sizeof written);
        assert(n && !rx.consume(pkt,n) && tx.consume(pkt,n));
        assert(rx.pop([&](unsigned k,MicPeriod::Samples r){assert(k==i%8 && r.frames==480);}));
    }
    assert(rx.done==tx.done && tx.done==100 && !tx.failed && !rx.error);
}

static void graph() {
    uint8_t pkt[GPR_MAX_PACKET]{};
    const ArFormat fmt{48000,16,1};
    unsigned token=0;
    auto check=[&](uint32_t n,uint32_t op) {
        GprPacket p{};
        assert(n && gpr_decode(pkt,n,&p)==GprOk && p.size==n && p.opcode==op);
        assert(p.src_port==kGraphPort && p.dst_port==AR_APM_IID && p.token==token);
        assert(p.src_domain==GPR_DOMAIN_APPS && p.dst_domain==GPR_DOMAIN_ADSP);
    };
    check(ar_open_va_mic_device(pkt,sizeof pkt,kGraphPort,++token),AR_OP_GRAPH_OPEN);
    assert(readLe32(pkt+60)==AR_SG_MIC);
    check(ar_config_va_mic_device(pkt,sizeof pkt,kGraphPort,++token,&fmt,1),AR_OP_SET_CFG);
    assert(readLe32(pkt+40)==AR_IID_MIC_DMA && readLe32(pkt+56)==48000);
    assert(readLe32(pkt+60)==(1U<<16|16u));
    assert(readLe32(pkt+96)==AR_IID_MIC_DMA && readLe32(pkt+100)==0x08001063u);
    assert(readLe32(pkt+112)==AR_LPAIF_VA && readLe32(pkt+116)==AR_CODEC_TX0);
    assert(readLe32(pkt+120)==1);
    check(ar_open_capture_stream(pkt,sizeof pkt,kGraphPort,++token),AR_OP_GRAPH_OPEN);
    assert(readLe32(pkt+60)==AR_SG_REC);
    check(ar_config_capture_stream(pkt,sizeof pkt,kGraphPort,++token,&fmt),AR_OP_SET_CFG);
    check(ar_graph_command(pkt,sizeof pkt,kGraphPort,++token,AR_OP_GRAPH_CLOSE,AR_SG_REC),AR_OP_GRAPH_CLOSE);
    assert(readLe32(pkt+60)==AR_SG_REC);
    check(ar_graph_command(pkt,sizeof pkt,kGraphPort,++token,AR_OP_GRAPH_CLOSE,AR_SG_MIC),AR_OP_GRAPH_CLOSE);
    assert(readLe32(pkt+60)==AR_SG_MIC);
}

// Feed a bounded slice of one synthetic DMA period through the HAL ring.
// The first sample is intentionally outside the returned slice.
static void readback(MicPeriod::Samples s) {
    int16_t data[MicPeriod::frames]{};
    int16_t ring[MicPeriod::frames]{};
    data[0]=32767;
    for (unsigned i=1;i<MicPeriod::frames;++i) data[i]=int16_t(i);
    const uint64_t start=MicPeriod::frames-2;
    for (unsigned i=0;i<s.frames;++i)
        ring[(start+i)%MicPeriod::frames]=data[s.offset/2+i];
    const uint64_t end=start+s.frames;
    float out[MicPeriod::frames]{};
    auto read=[&](uint64_t t,unsigned count) {
        return gk_mic_read_frames(ring,MicPeriod::frames,end,1,t,count,1.0f,out);
    };
    assert(!read(start,s.frames));
    for (unsigned i=0;i<s.frames;++i) assert(out[i]==float(i+1)/32768.0f);
    assert(read(end-1,2) && out[0]==float(s.frames)/32768.0f && out[1]==0);
    // One overwritten frame, an older valid frame and two new ones.
    ring[(start-1)%MicPeriod::frames]=-16384;
    assert(read(start-2,4) && out[0]==0 && out[1]==-0.5f);
    assert(out[2]==1.0f/32768.0f && out[3]==2.0f/32768.0f);
    assert(read(0,3) && !out[0] && !out[1] && !out[2]);
    assert(read(UINT64_MAX,2) && !out[0] && !out[1]);
}

// A paused reader must clear the same buffer it just filled. On restart
// use the new write position, even when it precedes the old one.
static void micWindows() {
    int16_t ring[]={4096,-8192,16384,-32768};
    float out[9];
    auto read=[&](uint64_t end,unsigned running,uint64_t t,std::initializer_list<float> expected) {
        const unsigned count=unsigned(expected.size());
        assert(count+2<=sizeof(out)/sizeof(*out));
        // On pause leave the previous live samples in place.
        if (running) for (auto &v:out) v=2.0f;
        out[0]=out[count+1]=2.0f;
        const auto miss=gk_mic_read_frames(ring,4,end,running,t,count,1.0f,out+1);
        unsigned i=1;
        for (auto sample:expected) {
            if (out[i]!=sample)
                std::fprintf(stderr,"mic t=%llu running=%u offset=%u got=%g expected=%g\n",
                             static_cast<unsigned long long>(t),running,i-1,out[i],sample);
            assert(out[i]==sample);
            ++i;
        }
        assert(out[0]==2.0f && out[count+1]==2.0f);
        return miss;
    };
    constexpr unsigned on=ShengAudioInputRunning;
    assert(!read(9,on,7,{-1,0.125f}));
    assert(read(9,0,7,{0,0}));
    // A late callback from the previous clock must not alias live slots.
    constexpr uint64_t epoch=uint64_t{1}<<32;
    assert(read(9,on,epoch+7,{0,0}));
    assert(read(0,on,0,{0,0}));
    ring[0]=24576;
    assert(read(1,on,0,{0.75f,0,0}));
    assert(read(1,on,7,{0,0}));
    assert(!read(1,on,0,{0.75f}));
    // Missing on both ends, with one full wrapped ring in the middle.
    assert(read(epoch+9,on,epoch+4,{0,-0.25f,0.5f,-1,0.75f,0,0}));
    // Lost prefix, four live frames across the ring boundary, then a
    // missing tail that cannot be represented on the sample clock.
    assert(read(UINT64_MAX,on,UINT64_MAX-5,{0,-1,0.75f,-0.25f,0.5f,0,0}));
}

int main() {
    static_assert(SHENG_AUDIO_VERSION==1 && SHENG_AUDIO_IN_CHANNELS==1);
    static_assert(SHENG_AUDIO_RATE==48000 && SHENG_AUDIO_PERIOD_FRAMES==MicPeriod::frames);
    graph();
    duplex();
    microphone();
    biasTest();
    micWindows();
    // Synthetic address. No device mapping is made.
    const MicPeriod slot{0x110208000ULL,19,7};
    uint8_t msg[96]{};
    const auto n=slot.request(msg,sizeof msg);
    GprPacket req{};
    assert(n==56 && gpr_decode(msg,n,&req)==GprOk && req.opcode==AR_OP_READ);
    assert(req.dst_port==AR_IID_REC_SHMEM && req.token==slot.token);
    assert(readLe32(msg+24)==uint32_t(slot.address) && readLe32(msg+28)==1);
    assert(readLe32(msg+32)==slot.handle && readLe32(msg+36)==960);
    for(unsigned i=40;i<n;++i) assert(!msg[i]);
    assert(!slot.request(msg,n-1));

    GprPacket reply{};
    reply.src_domain=GPR_DOMAIN_ADSP;reply.dst_domain=GPR_DOMAIN_APPS;
    reply.src_port=AR_IID_REC_SHMEM;reply.dst_port=kGraphPort;
    reply.token=slot.token;reply.opcode=AR_OP_READ_DONE;
    uint8_t payload[60]{};
    writeLe32(payload+4,uint32_t(slot.address));
    writeLe32(payload+8,1);
    writeLe32(payload+12,slot.handle);
    writeLe32(payload+16,960);
    writeLe32(payload+24,0x12345678);
    MicPeriod::Samples s{};
    using Result=MicPeriod::Result;
    auto test=[&](Result result,unsigned length=60) {
        s={1,1};
        auto size=gpr_encode(msg,sizeof msg,&reply,payload,length);
        assert(size && slot.complete(msg,size,s)==result);
        if (result!=Result::Complete) assert(!s.offset && !s.frames);
    };
    test(Result::Complete);
    assert(s.frames==480 && !s.offset);
    MicQueue queue{};
    assert(queue.push(slot) && !queue.push(slot));
    assert(queue.consume(msg,84) && !queue.consume(msg,84));
    assert(queue.pop([](unsigned i,MicPeriod::Samples slice){assert(i==0 && slice.frames==480);}));
    assert(!queue.outstanding() && !queue.consume(msg,84));
    for (unsigned i=1;i<=4;++i) assert(queue.push({slot.address+4096*i,slot.handle,slot.token+i}));
    assert(!queue.push({slot.address,slot.handle,slot.token+5}));
    for (unsigned i:{2u,4u,1u,3u}) {
        reply.token=slot.token+i;
        writeLe32(payload+4,uint32_t(slot.address)+4096*i);
        const auto size=gpr_encode(msg,sizeof msg,&reply,payload,60);
        assert(queue.consume(msg,size));
        if (i==2) assert(!queue.pop([](unsigned,MicPeriod::Samples){assert(false);}));
    }
    for (unsigned i=1;i<=4;++i) assert(queue.pop([&](unsigned j,MicPeriod::Samples){assert(i==j);}));
    assert(!queue.outstanding());
    reply.token=slot.token;
    writeLe32(payload+4,uint32_t(slot.address));
    test(Result::Error,20);
    test(Result::Error,52);
    test(Result::Error,58);
    writeLe32(payload+20,0xdeadbeefu); // timestamp, not an offset on the 8280
    test(Result::Complete,56);
    assert(s.frames==480 && s.offset==0);
    for (unsigned off:{0u,4u,8u,12u,16u,36u,52u}) {
        payload[off]^=1;test(Result::Error,56);payload[off]^=1;
    }
    writeLe32(payload+16,962);test(Result::Error,56);
    writeLe32(payload+20,0);writeLe32(payload+16,960);
    for (auto field:{&reply.token,&reply.src_domain,&reply.dst_domain,
                     &reply.src_port,&reply.dst_port,&reply.opcode}) {
        ++*field;test(Result::Ignore);--*field;
    }
    for (unsigned off:{0u,4u,8u,12u,16u,20u,40u,56u}) {
        payload[off]^=1;
        test(Result::Error);
        payload[off]^=1;
    }
    writeLe32(payload+20,2);
    test(Result::Error); // 2+960 would overrun the submitted period
    writeLe32(payload+16,958);
    test(Result::Complete);
    assert(s.offset==2 && s.frames==479);
    readback(s);
    writeLe32(payload+16,0xfffffffeu);test(Result::Error);
    writeLe32(payload+16,2);writeLe32(payload+20,0xfffffffeu);test(Result::Error);
    writeLe32(payload+20,958);test(Result::Complete);
    assert(s.frames==1 && s.offset==958);
    reply.opcode=GPR_OP_BASIC_RESULT;
    writeLe32(payload,AR_OP_READ);
    writeLe32(payload+4,1);test(Result::Error,8);
    writeLe32(payload+4,0);test(Result::Ignore,8);
    puts("PASS R35 VA TX0 graph, 960-byte READ, V2 reply validation and mono HAL ring readback");
}
