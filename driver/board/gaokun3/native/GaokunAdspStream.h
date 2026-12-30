// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace gaokun::adsp_board {
// IPCC and client requests wake the worker. With all four 10 ms periods
// in flight a single period is enough for the lost-interrupt watchdog.
constexpr unsigned pcmWaitMs(bool streaming,bool full) {
    return streaming && full ? 10u : 3u;
}

// Playback starts at the next period boundary. Ignore the elapsed prefix
// and incomplete tail that mixPeriod cannot submit, even across ring wrap.
template<unsigned Period,unsigned Capacity>
bool playableOutput(const int16_t *ring,uint64_t start,uint64_t end) {
    if (end<=start || end-start>Capacity) return false;
    const auto skip=(Period-start%Period)%Period;
    if (end-start<skip+Period) return false;
    end-=end%Period;
    auto i=start+skip;
    // Recheck every poll: an overlapping HAL mix need not move end.
    // Skip a zero prefix in four-frame blocks only when both period
    // boundaries and the physical wrap are aligned to a whole block.
    if constexpr (Period%4==0 && Capacity%4==0) {
        for (;i<end;i+=4) {
            uint64_t words[2];
            __builtin_memcpy(words,ring+2*(i%Capacity),sizeof(words));
            if (words[0]|words[1]) break;
        }
    }
    for (;i<end;++i) {
        const auto at=2*(i%Capacity);
        // SpeakerLevel divides by at least two even at full ramp.
        // A +/-1 LSB residue cannot produce a nonzero output sample.
        if (ring[at]>1 || ring[at]<-1 || ring[at+1]>1 || ring[at+1]<-1) return true;
    }
    return false;
}

// Start publishes its request before exchanging workerUp. Acquire that
// exchange on exit too, so a request that observed a live worker cannot
// be missed between dropping ownership and checking the two flags.
template<class Pending> bool retireAudioWorker(uint32_t &workerUp,Pending pending) {
    __atomic_exchange_n(&workerUp,0u,__ATOMIC_ACQ_REL);
    return !pending() || __atomic_exchange_n(&workerUp,1u,__ATOMIC_ACQ_REL);
}

// Mixing consumes the HAL samples and advances the ramp. A transient GLINK
// retry must use the same DMA slot and token without mixing a second time.
struct PendingWrite {
    uint32_t token=0,peak=0;
    template<class Queue,class Fill>
    uint32_t prepare(Queue &queue,uint32_t &serial,uint8_t (&packet)[96],bool drain,Fill fill) {
        const bool fresh=!token;
        if (fresh) {
            if (!++serial) ++serial;
            token=serial;
        }
        const auto bytes=queue.packet(packet,sizeof(packet),token);
        if (bytes && (fresh || (drain && peak))) peak=fill();
        return bytes;
    }
    template<class Queue> void accepted(Queue &queue) {
        queue.accepted(token);
        token=0;
    }
};

// Each capture graph calibrates on its first published period. MicQueue
// advances done *after* the copy callback, and replies may arrive in batches.
struct MicTimeline {
    uint64_t cursor;
    int64_t lag=0;
    bool calibrated=false;
    bool align(uint64_t now,unsigned frames) {
        const auto measured=int64_t(now)-int64_t(cursor+frames);
        if (!calibrated) {
            lag=measured;
            calibrated=true;
            return false;
        }
        const auto next=int64_t(now)-lag-frames;
        if (next<=0 || (measured-lag<=1440 && measured-lag>=-1440)) return false;
        cursor=uint64_t(next);
        return true;
    }
};
} // namespace gaokun::adsp_board
