// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests (ASan/UBSan) for SC8280XP ADSP SMEM + GLINK + GPR attach-only probe.
#include "GaokunAdspBoard.h"
#include "GaokunAdspClocks.h"
#include "GaokunAdspGraph.h"
#include "GaokunAdspPcm.h"
#include "QcomGlink.h"

#include <cassert>
#include <cstdio>
#include <cstring>

using namespace gaokun::adsp_board;

static void testGprSpfCodec() {
    uint8_t pkt[kSpfQueryBytes]{};
    const uint32_t n = buildGetSpfStatePacket(pkt, kClientProbePort, 0x101U);
    assert(n == 40U);
    for (unsigned i=24; i<40; ++i) assert(!pkt[i]);
    assert(readLe32(pkt + 0) == ((6U << 4) | (40U << 8)));
    assert(readLe32(pkt + 4) == (uint32_t(kGprDomainAdsp) | (uint32_t(kGprDomainApps) << 8)));
    assert(readLe32(pkt + 8) == kClientProbePort);
    assert(readLe32(pkt + 12) == kApmModuleIid);
    assert(readLe32(pkt + 16) == 0x101U);
    assert(readLe32(pkt + 20) == kOpApmGetSpfState);

    // Valid APM_CMD_RSP_GET_SPF_STATE with status=1 (SPF ready).
    uint8_t rsp[28]{};
    writeLe32(rsp + 0, (6U << 4) | (28U << 8));
    writeLe32(rsp + 4, uint32_t(kGprDomainApps) | (uint32_t(kGprDomainAdsp) << 8));
    writeLe32(rsp + 8, kApmModuleIid);
    writeLe32(rsp + 12, kClientProbePort);
    writeLe32(rsp + 16, 0x101U);
    writeLe32(rsp + 20, kOpApmRspGetSpfState);
    writeLe32(rsp + 24, 1U);
    const auto r = parseGprReply(rsp, sizeof(rsp));
    assert(r.valid && r.opcode == kOpApmRspGetSpfState && r.token == 0x101U && r.spfStatus == 1U);

    // Truncated packet must fail closed.
    assert(!parseGprReply(rsp, 20U).valid);
    assert(r.matches(0x101) && !r.matches(0x100));
    rsp[4]=2;
    assert(!parseGprReply(rsp,28).matches(0x101));
    writeLe32(rsp, (6U<<4)|(24U<<8));
    assert(!parseGprReply(rsp,24).valid);
    writeLe32(rsp+20,kOpGprBasicRspResult);
    writeLe32(rsp, (6U<<4)|(28U<<8));
    assert(!parseGprReply(rsp,28).valid);
}

static void testFifoAttachSync() {
    uint32_t desc[]={8,16,8,24};
    uint8_t tx[256]{}, rx[256]{};
    QcomGlink g{};
    const QcomGlinkFifo out{desc+1,desc,tx,sizeof(tx)},in{desc+3,desc+2,rx,sizeof(rx)};
    assert(attachGlink(g,out,in,nullptr));
    assert(desc[0]==8 && desc[1]==16 && desc[2]==8 && desc[3]==24);
    assert(g.tx.head==&desc[1] && g.rx.tail==&desc[2] && qcom_glink_rx_avail(&g.rx)==16);
    desc[3]=257;
    assert(!attachGlink(g,out,in,nullptr) && desc[2]==8);
    desc[3]=0x13;
    assert(!attachGlink(g,out,in,nullptr));
}

static void testGlinkLoopbackSpf() {
    // Two QcomGlink peers connected back-to-back over in-memory FIFOs.
    static uint8_t fifoA2B[4096]{}, fifoB2A[4096]{};
    uint32_t dA2B[2]{}, dB2A[2]{};
    QcomGlink apps{}, adsp{};
    auto noopKick = [](void *) {};

    qcom_glink_init(&apps, {&dA2B[1], &dA2B[0], fifoA2B, sizeof(fifoA2B)},
                           {&dB2A[1], &dB2A[0], fifoB2A, sizeof(fifoB2A)}, noopKick, nullptr);
    qcom_glink_init(&adsp, {&dB2A[1], &dB2A[0], fifoB2A, sizeof(fifoB2A)},
                           {&dA2B[1], &dA2B[0], fifoA2B, sizeof(fifoA2B)}, noopKick, nullptr);

    static uint8_t appsBuf[4 * GPR_MAX_PACKET]{}, adspBuf[4 * GPR_MAX_PACKET]{};
    struct PeerCtx { QcomGlink *g; QcomGlinkChannel *ch; uint32_t gotSpf; GraphReply reply{}; };
    PeerCtx appsCtx{&apps, nullptr, 0}, adspCtx{&adsp, nullptr, 0};

    QcomGlinkClient appsClient{
        [](void *, QcomGlinkChannel *, int) {},
        [](void *ctx, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
            auto *c = static_cast<PeerCtx *>(ctx);
            if (c->reply.expected) {assert(c->reply.consume(data,len)); return;}
            auto r = parseGprReply(data, len);
            if (r.valid && r.opcode == kOpApmRspGetSpfState && r.spfStatus == 1U) c->gotSpf = 1U;
        },
    };
    QcomGlinkClient adspClient{
        [](void *, QcomGlinkChannel *, int) {},
        [](void *ctx, QcomGlinkChannel *ch, const uint8_t *data, uint32_t len) {
            auto *c = static_cast<PeerCtx *>(ctx);
            if (readLe32(data+8)==kGraphPort) {
                GprPacket decoded{};
                assert(gpr_decode(data,len,&decoded)==GprOk && decoded.size==len);
                assert(decoded.opcode==AR_OP_GRAPH_OPEN || decoded.opcode==AR_OP_GRAPH_CLOSE ||
                       decoded.opcode==AR_OP_SET_CFG);
                uint8_t result[32]{};
                writeLe32(result,(6U<<4)|(32U<<8));
                writeLe32(result+4,GPR_DOMAIN_APPS|(GPR_DOMAIN_ADSP<<8));
                writeLe32(result+8,decoded.dst_port);writeLe32(result+12,kGraphPort);
                writeLe32(result+16,decoded.token);writeLe32(result+20,GPR_OP_BASIC_RESULT);
                writeLe32(result+24,decoded.opcode);
                assert(qcom_glink_send(c->g,ch,result,sizeof(result))==QcomGlinkOk);
                return;
            }
            auto req = parseGprReply(data, len);
            assert(req.valid && req.opcode == kOpApmGetSpfState);
            uint8_t rsp[28]{};
            writeLe32(rsp + 0, (6U << 4) | (28U << 8));
            writeLe32(rsp + 4, uint32_t(kGprDomainApps) | (uint32_t(kGprDomainAdsp) << 8));
            writeLe32(rsp + 8, kApmModuleIid);
            writeLe32(rsp + 12, kClientProbePort);
            writeLe32(rsp + 16, req.token);
            writeLe32(rsp + 20, kOpApmRspGetSpfState);
            writeLe32(rsp + 24, 1U);
            assert(qcom_glink_send(c->g, ch, rsp, sizeof(rsp)) == QcomGlinkOk);
        },
    };

    appsCtx.ch = qcom_glink_channel(&apps, "adsp_apps", GPR_MAX_PACKET, 4U, appsBuf, &appsClient, &appsCtx, 1);
    adspCtx.ch = qcom_glink_channel(&adsp, "adsp_apps", GPR_MAX_PACKET, 4U, adspBuf, &adspClient, &adspCtx, 0);
    assert(appsCtx.ch && adspCtx.ch);

    bool sent = false;
    for (unsigned step = 0; step < 16U && !appsCtx.gotSpf; ++step) {
        qcom_glink_poll(&apps);
        qcom_glink_poll(&adsp);
        if (appsCtx.ch->up && !sent) {
            uint8_t pkt[kSpfQueryBytes]{};
            const uint32_t len = buildGetSpfStatePacket(pkt, kClientProbePort, 0x101U);
            if (qcom_glink_send(&apps, appsCtx.ch, pkt, len) == QcomGlinkOk) sent = true;
        }
    }
    assert(sent && appsCtx.gotSpf == 1U);
    auto rpc=[&](const uint8_t *request,uint32_t bytes,GraphReply reply,uint32_t &status,bool &wrote) {
        appsCtx.reply=reply;
        for (unsigned i=0;i<32 && !appsCtx.reply.done;++i) {
            assert(qcom_glink_poll(&apps)>=0 && qcom_glink_poll(&adsp)>=0);
            if (!wrote) {
                const int r=qcom_glink_send(&apps,appsCtx.ch,request,bytes);
                assert(r==QcomGlinkOk || r==QcomGlinkAgain);
                wrote=r==QcomGlinkOk;
            }
        }
        assert(wrote && appsCtx.reply.done && !apps.broken && !adsp.broken);
        status=appsCtx.reply.status;
        return 0;
    };
    PlaybackGraph graph{};
    uint32_t token=0x101;
    // Force intent reuse and both FIFO indices to wrap repeatedly.
    for (unsigned i=0;i<16;++i) {
        assert(!graph.run(token,rpc) && graph.confirmed==127 && !graph.uncertain());
    }
    assert(token==0x101+7*16);
    puts("PASS 16 AudioReach graph cycles over paired GLINK FIFOs");
}

static void testSlave() {
    constexpr char init[]="SFR Init: wdog or kernel error suspected.";
    assert(!mayAttach(-1,-1,"") && mayAttach(0,-1,init) && mayAttach(0,6,init));
    assert(!mayAttach(0,2,"reported fault") && !mayAttach(0,3,init));
    assert(!mayAttach(0,8,"") && !mayAttach(0,128,""));
    QcomSmp2p peer{};
    uint32_t item[QCOM_SMP2P_ITEM_BYTES/4]{};
    qcom_smp2p_init_out(&peer,item,kRemotePidAdsp,kHostApps);
    assert(qcom_smp2p_add_entry(&peer,"slave-kernel")==0);
    item[9]=6;
    SlaveSnapshot copy{};
    assert(!copy.load(item,20) && !copy.load(item,39));
    assert(copy.load(item,40));
    QcomSmp2p master{};
    master.in=copy.words;
    assert(qcom_smp2p_find_in(&master,"slave-kernel")==0);
    assert(qcom_smp2p_in_value(&master,0)==6);
    item[3]=UINT32_MAX;
    assert(!copy.load(item,sizeof(item)));
}
static void testPrm() {
    for (const auto &req:resources) {
        for (unsigned enable=0;enable<2;++enable) {
            uint8_t pkt[128]{};
            const auto bytes=req.encode(pkt,sizeof(pkt),79,enable);
            assert(bytes==(req.clock ? (enable ? 76u : 64u) : 60u));
            assert(readLe32(pkt+8)==2 && readLe32(pkt+12)==2 && readLe32(pkt+16)==79);
            assert(readLe32(pkt+20)==(enable ? AR_OP_PRM_REQUEST : AR_OP_PRM_RELEASE));
            assert(readLe32(pkt+36)==bytes-40 && readLe32(pkt+40)==2);
            assert(readLe32(pkt+44)==(req.clock ? 0x0800102c : 0x08001032));
            assert(readLe32(pkt+48)==bytes-56);
            assert(readLe32(pkt+(req.clock ? 60 : 56))==req.id);
            if (req.clock && enable) assert(readLe32(pkt+64)==19200000 && readLe32(pkt+68)==1);
        }
    }
    for (unsigned failure=0;failure<=12;++failure) {
        unsigned n=0, index=0, inspected=0;
        ClockVotes votes{};
        auto call=[&](Request req,bool on,uint32_t &status,bool &sent) {
            ++n;
            if (!on) --index;
            assert(req.id==resources[index].id);
            sent=true;
            if (n==failure) {status=3;return -55;}
            if (on) ++index;
            status=0;
            return 0;
        };
        const int rc=votes.run(call,[&]{++inspected;return 0;});
        assert(!index && inspected==unsigned(!failure || failure>6));
        assert(rc==(failure ? -55 : 0));
        assert(votes.uncertain()==(failure>6));
    }
    PrmReply p{0x123,AR_OP_PRM_REQUEST_DONE};
    uint8_t rsp[32]{};
    writeLe32(rsp,0x2060);
    writeLe32(rsp+4,0x203);
    writeLe32(rsp+8,2);
    writeLe32(rsp+12,2);
    writeLe32(rsp+16,p.token-1);
    writeLe32(rsp+20,p.expected);
    assert(!p.consume(rsp,32));
    writeLe32(rsp+16,p.token);
    assert(!p.consume(rsp,28));
    assert(p.consume(rsp,32) && p.done && !p.status);
    assert(!p.consume(rsp,32));
    ClockVotes votes{};
    auto timeout=[](Request,bool,uint32_t &,bool &sent){sent=true;return -60;};
    assert(votes.run(timeout,[]{return 0;})==-60 && votes.uncertain());
    assert(votes.run(timeout,[]{return 0;})==-1);
}
static void testWsaGates() {
    struct Registers {
        uint32_t values[2][35]{};
        unsigned at=0,fail=0;
        uint32_t read(unsigned b,unsigned off) {
            if (b==2) {assert(values[1][2]==1);return off ? 0x10046 : 0x1060000;}
            assert(b<2 && !(off&3) && off<140);
            return values[b][off/4];
        }
        void write(unsigned b,unsigned off,uint32_t v) {
            assert(b<2 && off<140 && !(off&3));
            if (b==1 && off==8) assert(!(v&2));
            if (++at!=fail) values[b][off/4]=v;
        }
        void delay(unsigned us){assert(us<=100);}
    };
    for (unsigned i=0;i<9;++i) {
        Registers regs{};
        regs.fail=i;
        WsaClocks check{};
        const int rc=check.inspect(regs);
        // The transient VA FS clear bit may be read as zero already.
        assert((rc==0)==(i==0 || i==2 || i==5));
        if (i==5) assert(check.freqBefore==0 && check.freqRunning==0 && check.generation==0x1060000);
        assert(check.restored);
        for (auto &bank:regs.values) for (uint32_t val:bank) assert(!val);
    }
    Registers transaction{};
    WsaClocks lease{};
    assert(lease.withClocks(transaction,[&]{
        assert(transaction.values[1][0]==1 && transaction.values[1][2]==1);
        return -88;
    })==-88 && lease.restored);
    for (auto &bank:transaction.values) for (uint32_t val:bank) assert(!val);
    Registers busy{};
    busy.values[1][2]=1;
    WsaClocks skip{};
    assert(skip.inspect(busy) && !busy.at);
}
static void testPcm() {
    PcmQueue q{};
    q.base=0x110200000ULL;
    q.handle=123;
    uint8_t w[96]{};
    for (uint32_t i=0;i<16;++i) {
        auto n=q.packet(w,sizeof(w),i+1);
        assert(n && readLe32(w+20)==AR_OP_WRITE && readLe32(w+36)==1920);
        assert(readLe32(w+24)==0x10200000+(i%8)*4096 && readLe32(w+28)==1);
        q.accepted(i+1);
        if (i%4!=3) continue;
        assert(!q.packet(w,sizeof(w),100));
        for (uint32_t j=i+1;j>i-3;--j) {
            uint8_t a[40]{};
            writeLe32(a,(6u<<4)|(40u<<8));
            writeLe32(a+4,GPR_DOMAIN_APPS|(GPR_DOMAIN_ADSP<<8));
            writeLe32(a+8,AR_IID_PLAY_SHMEM);
            writeLe32(a+12,kGraphPort);
            writeLe32(a+20,AR_OP_WRITE_DONE);
            writeLe32(a+24,0x10200000u+((j-1)%8)*4096);
            writeLe32(a+28,1);
            writeLe32(a+32,q.handle);
            assert(!q.consume(a,sizeof a));
            writeLe32(a+16,j);
            assert(q.consume(a,sizeof a) && !q.consume(a,sizeof a));
        }
    }
    assert(q.done==16 && !q.count && !q.failed);
    puts("PASS 48 kHz stereo PCM slots, bounds, reordering and stale ACKs");
}

static void testGraph() {
    for (unsigned failure=0;failure<=7;++failure) {
        for (unsigned kind=0;kind<3;++kind) {
            PlaybackGraph graph{};
            uint32_t token=UINT32_MAX;
            unsigned calls=0;
            auto rpc=[&](const uint8_t *packet,uint32_t n,GraphReply r,uint32_t &status,bool &sent) {
                ++calls;
                assert(n>=40 && n<=GPR_MAX_PACKET && r.token==calls);
                assert(readLe32(packet+8)==kGraphPort && readLe32(packet+12)==r.source);
                assert(readLe32(packet+20)==r.expected && readLe32(packet+36)==n-40);
                assert(r.expected==AR_OP_GRAPH_OPEN || r.expected==AR_OP_GRAPH_CLOSE || r.expected==AR_OP_SET_CFG);
                if (r.expected==AR_OP_GRAPH_CLOSE) {
                    assert(n==64 && readLe32(packet+56)==1);
                    assert(readLe32(packet+60)==((graph.opened&2) && !(graph.closed&2) ? AR_SG_PLAY : AR_SG_SPEAKER));
                } else if (calls==2) {
                    assert(readLe32(packet+40)==AR_IID_SPEAKER_DMA && readLe32(packet+56)==48000);
                    assert(readLe32(packet+60)==(2u<<16|16));
                } else if (calls==5) assert(r.source==AR_IID_PLAY_SHMEM);
                if (failure==calls && kind==1) return -10;
                sent=true;
                if (failure==calls && kind==2) return -11;
                uint8_t data[32]{};
                writeLe32(data,(6u<<4)|(sizeof(data)<<8));
                writeLe32(data+4,GPR_DOMAIN_APPS|(GPR_DOMAIN_ADSP<<8));
                writeLe32(data+8,r.source);writeLe32(data+12,kGraphPort);
                writeLe32(data+16,r.token);writeLe32(data+20,GPR_OP_BASIC_RESULT);
                writeLe32(data+24,r.expected);writeLe32(data+28,failure==calls ? 13 : 0);
                assert(!r.consume(data,31));
                for (unsigned pos=4;pos<28;pos+=4) {
                    data[pos]^=1;assert(!r.consume(data,sizeof(data)));data[pos]^=1;
                }
                assert(r.consume(data,sizeof(data)) && !r.consume(data,sizeof(data)));
                status=r.status;
                return status ? -12 : 0;
            };
            const int rc=graph.run(token,rpc);
            assert(bool(rc)==bool(failure) && graph.failed==failure);
            if (!failure) assert(calls==7 && graph.confirmed==127 && graph.opened==3 && graph.closed==3);
            if (failure && kind==2) assert(graph.pending==failure && calls==failure);
            if (failure>=6 || (failure && kind==2)) {
                assert(graph.uncertain());
                const unsigned first=calls;
                assert(graph.run(token,rpc) && calls==first);
            } else assert(!graph.uncertain() && graph.opened==graph.closed);
        }
    }
    puts("PASS AudioReach WSA graph, 48 kHz stereo, reply/port matching and reverse close");
}

int main() {
    testGraph();
    testWsaGates();
    testPcm();
    testPrm();
    testSlave();
    testGprSpfCodec();
    testFifoAttachSync();
    testGlinkLoopbackSpf();
    std::puts("adsp_board_host: PASS");
    return 0;
}
