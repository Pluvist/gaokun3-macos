// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "gk_runtime.h"
namespace gaokun::bt {
// Gate on the exact open generation throughout the transfer. No global
// descriptor is shared with the board worker or a later UART client.
template<class Port,class Request>
struct CorePump {
    Port &port;
    Request &power;
    TtySession &tty;
    bool fault=false;
    bool gap=false, gapTx=false, pending=false, rxBlocked=false;
    unsigned frames=0;
    uint64_t lastTx=0;
    bool valid() const {return !fault && power.get()==Request::Ready && tty.sameClient();}
    static uint64_t ticks(void *p){
        return static_cast<CorePump *>(p)->power.streamClock()*1000000ULL;
    }
    static size_t send(void *p,const uint8_t *data,size_t n) {
        auto &self=*static_cast<CorePump *>(p);
        if(self.gap) {
            // A reader can close during the last RX batch. qbt submits
            // all owed controls together. Validate every byte before TX.
            if(self.power.get()!=Request::Ready || !n || n>32) {self.fault=true;return 0;}
            for(size_t i=0;i<n;++i)
                if(data[i]!=0xfc && data[i]!=0xfe) {self.fault=true;return 0;}
        } else if(!self.valid())return 0;
        // Limit work per FIFO operation. A failed write may already have sent a
        // prefix, so never resubmit the same bytes on this UART.
        if(n>32)n=32;
        if(!self.port.writeBytes(data,n)){self.fault=true;return 0;}
        return n;
    }
    static size_t deliver(void *p,const uint8_t *data,size_t n){
        auto &self=*static_cast<CorePump *>(p);
        if(!self.valid())return 0;
        unsigned put=self.tty.receive(data,unsigned(n));
        if(put>n){self.fault=true;return 0;}
        // flush() retries short copies until the TTY takes all or refuses.
        self.rxBlocked=!put;
        auto &events=self.power.metrics.events;
        events=put>UINT32_MAX-events?UINT32_MAX:events+put;
        return put;
    }
    // No descriptor owns the line here. Only the IBS link layer can
    // exchange bytes. Never queue an old H4 event for the next opener.
    bool drainControls(qbt *q) {
        // A step can enqueue SLEEP_IND after the transmit phase. Never
        // retry a failed UART write or advance a partially delivered H4.
        if(!gk_runtime_boundary(q))return false;
        for(unsigned i=0;i<2;++i) {
            qbt_step(q);
            if(fault || gk_runtime_failed(q))return false;
            if(gk_runtime_idle(q))return true;
        }
        return false;
    }
    // The executor may be descheduled during ownership checks or polling.
    // A timer still in the future at loop entry needs a fresh sample here.
    bool timerDue(uint64_t deadline,uint64_t now) {
        return deadline!=UINT64_MAX && (deadline<=now*1000000ULL || deadline<=ticks(this));
    }
    size_t queuedCapacity(const qbt *q,bool clean) const {
        // A clean boundary has an empty TX ring and no partial command.
        // Still poll the TTY every pass and get real capacity before taking
        // data. Keep the full-ring shortcut while work is in flight.
        if(clean)return tty.link->pending()?qbt_transmit_capacity(q):0;
        const auto cap=qbt_transmit_capacity(q);
        return cap && tty.link->pending()?cap:0;
    }
    const char *serviceGap(qbt *q,uint64_t now,uint64_t &deadline) {
        // Only a positive hint can be shared across this bounded batch.
        // Always sample the queue again after the last control.
        gapTx=false;
        if(!deadline && !gk_runtime_idle(q) && !drainControls(q))return "core-gap-tx";
        for(unsigned controls=0;port.pendingRx();++controls) {
            uint8_t b=0;
            if(controls>=32 || !port.readBytes(&b,1) || port.rxErrors() ||
               (b!=0xfd && b!=0xfe && b!=0xfc))return "core-gap";
            deadline=0;
            if(qbt_receive(q,&b,1)!=1)return "core-gap-rx";
            if(!drainControls(q))return "core-gap-tx";
        }
        // Idle expiry may require sending a sleep indication even if no
        // interrupt or new client wakes this polling worker.
        // Entry and each control have drained. The board clock stays pinned.
        if(!deadline)deadline=qbt_deadline(q);
        // A replacement TTY may already have data at the idle deadline.
        // Let the generation checks below admit it before deciding to sleep.
        if(timerDue(deadline,now) && !tty.link->pending()) {
            gapTx=false; // the writer may have closed during the batch
            deadline=0;
            if(!drainControls(q))return "core-gap-tx";
        }
        return nullptr;
    }
    const char *run(void (*pauseMs)(unsigned),bool resident=false){
        if(!pauseMs || !tty.link || !power.streamClock || !tty.link->drained ||
           tty.base==UINT32_MAX)return "core-profile";
        if(resident ? !tty.link->snapshot : !valid())return "core-owner";
        qbt_platform ops{};
        ops.context=this;
        ops.now_ns=ticks;
        ops.uart_write=send;
        ops.receive=deliver;
        // A gap control can run qbt_step before the replacement TTY has
        // passed its generation checks. Keep its queued data out of qbt
        // until admission, but avoid putting TX to sleep ahead of it.
        ops.defer_idle=[](void *p){
            auto &self=*static_cast<CorePump *>(p);
            if(!self.gap)return false;
            if(!self.gapTx)self.gapTx=self.tty.link->pending()!=0;
            return self.gapTx;
        };
        ops.uart_drained=[](void *){return true;}; // GENI writes wait for CMD_DONE.
        ops.sync_rx_pending=[](void *p){
            auto &self=*static_cast<CorePump *>(p);
            return self.pending || self.port.pendingRx();
        };
        // Keep the vote until board teardown. There is no RX wake IRQ here.
        ops.clock=[](void *,bool on){return on?0:-1;};
        auto *q=gk_runtime_attach(&ops);
        if(!q)return "core-busy";
        struct Detach {struct qbt *q; ~Detach(){gk_runtime_detach(q);}} guard{q};
        auto &m=power.metrics;
        if(resident)gk_runtime_track(q);
        gap=resident;
        m.sessions=resident?0:1;
        uint64_t prev=power.streamClock(),progress=prev;
        lastTx=prev;
        unsigned txHead=0;
        pending=false;
        uint8_t held=0;
        // Only this executor changes q, and uart_drained is constant here.
        // A nonzero deadline proves a clean boundary until receive, transmit
        // or step. Cache the absolute value only, never a clock comparison.
        uint64_t deadline=0;
        for(;;){
            auto now=power.streamClock();
            if(now<prev)return "core-clock";
            const auto lastPoll=prev;
            prev=now;
            // Both FIFO reads and the TTY lock can outlast a poll.
            // Resample only when admitting work on a clean boundary.
            auto sampleStart=[&](){
                const auto at=power.streamClock();
                if(at<now)return false;
                prev=now=at;
                return true;
            };
            // The cached boundary also retains the last checked qbt state.
            // Hardware faults and cancellation can still arrive independently.
            if(port.rxErrors() || fault || (!deadline && gk_runtime_failed(q)))return "core-uart";
            if(power.get()!=Request::Ready)return "core-cancel";
            if(!gap && !tty.sameClient()){
                unsigned gen=tty.base+1;
                if(pending || !gk_runtime_boundary(q) || !tty.link->drained(gen))
                    return "core-undrained";
                if(!resident) {
                    if(!frames || tty.link->active() || tty.link->opens()!=gen || port.pendingRx())
                        return "core-undrained";
                    gk_runtime_counts(q,&m.wake,&m.sleep,&m.ack);
                    return power.move(Request::Ready,Request::Verified)?"power-ok":"core-close";
                }
                // base now identifies the last fully drained generation.
                tty.base=gen;
                gap=true;
            }
            if(gap) {
                if(const char *why=serviceGap(q,now,deadline))return why;
                bool active=false,stopping=false;
                unsigned drained=0;
                const unsigned gen=tty.link->snapshot(&active,&drained,&stopping);
                if(m.sessions && drained!=tty.base)return "core-undrained";
                if(!active) {
                    if(gen!=tty.base)return "core-generation";
                    if(stopping) {
                        gk_runtime_counts(q,&m.wake,&m.sleep,&m.ack);
                        return power.move(Request::Ready,Request::Verified)?"power-ok":"core-close";
                    }
                    pauseMs(1);
                    continue;
                }
                if(stopping || tty.base==UINT32_MAX || gen!=tty.base+1 || !tty.sameClient())
                    return "core-generation";
                gap=false;
                ++m.sessions;
                progress=now;
            }
            // No RX wake IRQ: keep polling both endpoints every pass.
            // Zero requests immediate work, UINT64_MAX means no timer.
            // Keep both steps for immediate writes (including partial H4).
            if(!deadline && gk_runtime_idle(q))deadline=qbt_deadline(q);
            const bool clean=deadline && !pending;
            uint64_t wakeAt=0;
            if(timerDue(deadline,now)){
                // An uncached link may be waiting for WAKE_ACK. A timed step
                // must not expire that wait ahead of a buffered ACK, or send
                // SLEEP_IND ahead of queued TTY data. Always retry a blocked
                // delivery, even without a new byte to prompt a flush.
                const auto next=deadline?deadline:qbt_deadline(q);
                const bool timed=next && next!=UINT64_MAX;
                deadline=0;
                if(!timed || (timerDue(next,now) && !pending && !port.pendingRx() && !tty.link->pending())) {
                    qbt_step(q);
                    if(fault || gk_runtime_failed(q))return "core-tx";
                } else if(!rxBlocked)wakeAt=gk_runtime_wake_deadline(q);
            }
            // Synchronous RX can cross the wake deadline with an ACK
            // already behind a full poll. Only on that tick, allow up to
            // one GENI FIFO plus the cached tail of one word. Stop as
            // soon as the parser accepts the ACK. Never defer the timer.
            constexpr unsigned pollBytes=256, tailBytes=32*4+3;
            for(unsigned i=0;i<pollBytes+tailBytes;++i){
                const auto retry=i>=pollBytes?gk_runtime_wake_deadline(q):0;
                if(i>=pollBytes && (!retry || ticks(this)!=retry))break;
                if(!pending && !port.pendingRx())break;
                if(!pending && (!port.readBytes(&held,1) || port.rxErrors()))return "core-rx";
                // Do not charge skipped idle polls to a new RX frame
                // or the SLEEP_IND it defers. Keep the usual 1 ms tick.
                if(!i && clean){
                    if(!sampleStart())return "core-clock";
                    if(now-lastPoll>1)progress=now;
                }
                deadline=0;
                wakeAt=0;
                // The status read itself can straddle a clock tick. Keep
                // the byte for a surviving retry, but expire this one first.
                if(retry && ticks(this)!=retry){pending=true;break;}
                if(!qbt_receive(q,&held,1)){pending=true;break;}
                pending=false;
                if(fault || gk_runtime_failed(q))return "core-frame";
            }
            bool admitted=false;
            const auto cap=queuedCapacity(q,deadline!=0);
            if(cap){
                // The previous transfer may have drained in the first
                // step or RX pass. Count that boundary before refilling.
                const bool fresh=!pending && gk_runtime_idle(q);
                uint8_t part[128];
                unsigned max=cap>sizeof(part)?sizeof(part):unsigned(cap);
                unsigned n=tty.take(part,max);
                if(n>max || !valid())return "core-generation";
                if(fresh){
                    if(!sampleStart())return "core-clock";
                    progress=now;
                }
                if(n){
                    deadline=0;
                    if(qbt_transmit(q,part,n))return "core-input";
                    admitted=true;
                    if(frames<UINT32_MAX)++frames; // TX chunks, not HCI commands
                    m.queries=frames;
                    lastTx=now;
                    __atomic_store_n(&power.phase,frames,__ATOMIC_RELEASE);
                }
            }
            // Without I/O the deadline is unchanged, but it can expire
            // during polling. Preserve the second step before a close.
            const bool work=deadline!=UINT64_MAX && (!deadline || deadline<=ticks(this));
            // A silent wake wait still polls both endpoints and samples
            // the watchdog. Recheck the retry time after the last poll.
            if(work && (!wakeAt || admitted || wakeAt<=ticks(this))) {
                deadline=0;
                qbt_step(q);
                if(fault || gk_runtime_failed(q))return "core-fault";
            }
            // Sample even with a held byte. Never bank an earlier write.
            if((!work || gk_runtime_progress(q,&txHead,admitted)) && !pending)progress=now;
            if(now-progress>3000)return "core-stall";
            if(now-lastTx>m.quietMs)m.quietMs=now-lastTx>UINT32_MAX?UINT32_MAX:unsigned(now-lastTx);
            pauseMs(1);
        }
    }
};
} // namespace gaokun::bt
