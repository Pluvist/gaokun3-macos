// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -Iboard/gaokun3/native tests/audio_tune_host.cpp
#include "GaokunAdspStream.h"
#include <cassert>
#include <cstdio>

using namespace gaokun::adsp_board;

static void handoff() {
    uint32_t up=1;
    auto start=[&]{return !__atomic_exchange_n(&up,1u,__ATOMIC_ACQ_REL);};
    // Start saw the old worker before it dropped ownership.
    assert(!start());
    assert(!retireAudioWorker(up,[]{return true;}));
    assert(up==1);
    // Start claimed the worker between release and the final request check.
    assert(retireAudioWorker(up,[&]{assert(start());return true;}));
    assert(up==1);
    // Start arrived after a clean exit.
    assert(retireAudioWorker(up,[]{return false;}));
    assert(up==0 && start());
}

static void watchdog() {
    assert(pcmWaitMs(false,false)==3 && pcmWaitMs(false,true)==3);
    assert(pcmWaitMs(true,false)==3 && pcmWaitMs(true,true)==10);
    // Synthetic 100 Hz IRQs. Count only timeouts that precede an IRQ.
    auto extraPolls=[](unsigned timeout) {
        unsigned polls=0;
        for (unsigned i=0;i<100;++i)
            for (unsigned elapsed=timeout;elapsed<10;elapsed+=timeout) ++polls;
        return polls;
    };
    assert(extraPolls(3)==300 && extraPolls(pcmWaitMs(true,true))==0);
}

static void outputWindow() {
    static int16_t ring[2*65536]{};
    auto playable=[](uint64_t start,uint64_t end) {
        return playableOutput<480,65536>(ring,start,end);
    };
    assert(!playable(0,65536));
    ring[2*48]=1;
    ring[2*48+1]=-1;
    assert(!playable(0,480));
    ring[2*48]=2;
    assert(!playable(48,479) && !playable(48,960));
    assert(playable(0,480) && !playable(0,479));
    ring[2*48]=0;
    ring[2*959+1]=-2;
    assert(!playable(48,959) && playable(48,960));
    assert(!playable(48,48) && !playable(48,47));
    assert(playable(48,48+65536) && !playable(48,48+65537));
    ring[2*959+1]=0;
    // Period 136 is split at the physical end of the 65536-frame ring.
    ring[1]=2;
    assert(!playable(65280,65759) && playable(65280,65760));
    assert(!playable(65281,65760) && !playable(UINT64_MAX-1,UINT64_MAX));
}

static void overlappingMix() {
    // Poll the same published window repeatedly. A second HAL mix may
    // change any sample in it without extending the write cursor.
    alignas(8) static int16_t storage[2*65536+1]{};
    auto *ring=storage+1; // only int16_t alignment is required
    auto playable=[&]{return playableOutput<480,65536>(ring,65280,65760);};
    ring[2*65279+1]=INT16_MAX;
    ring[2*224]=INT16_MIN;
    for (unsigned i=0;i<960;++i) {
        auto &sample=ring[(2*65280+i)%(2*65536)];
        assert(!playable());
        sample=i%2 ? -1 : 1;
        assert(!playable());
        sample*=2;
        assert(playable());
        sample=0;
    }
    ring[2*65280]=1;
    ring[2*224-1]=INT16_MIN;
    assert(playable());
    ring[2*224-1]=0;
    assert(!playable());
    // A period and ring without four-frame alignment still wrap correctly.
    int16_t small[2*7]{};
    small[3]=-2;
    assert((playableOutput<3,7>(small,6,9)));
    small[3]=0;
    small[4]=2;
    assert((!playableOutput<3,7>(small,6,9)));
    // Either alignment can fail independently. Zero padding beyond the
    // logical ring makes a missed wrap deterministic even in a bad scan.
    int16_t wrap[2*10]{};
    wrap[0]=2;
    assert((playableOutput<4,7>(wrap,4,8)));
    assert((playableOutput<3,8>(wrap,6,9)));
}

static void fullWindow() {
    // At the maximum cursor a full ring contains one elapsed frame,
    // 136 complete periods, then 255 frames which cannot yet be mixed.
    static int16_t ring[2*65536]{};
    constexpr uint64_t end=UINT64_MAX,start=end-65536;
    constexpr unsigned tail=136*480;
    ring[2*65535+1]=INT16_MIN;
    ring[2*tail]=INT16_MAX;
    assert((!playableOutput<480,65536>(ring,start,end)));
    // The last complete block has identical nonzero low and high words.
    for (unsigned i=tail-4;i<tail;++i) ring[2*i+1]=-2;
    assert((playableOutput<480,65536>(ring,start,end)));
    assert((!playableOutput<480,65536>(ring,start-1,end)));
}

struct Queue {
    uint32_t sent=0,acceptedToken=0;
    bool busy=false;
    uint32_t packet(uint8_t *out,uint32_t size,uint32_t token) const {
        assert(size>=2 && token);
        if (busy) return 0;
        out[0]=uint8_t(sent%8);
        out[1]=uint8_t(token);
        return 2;
    }
    void accepted(uint32_t token) {++sent;acceptedToken=token;}
};

static void playback() {
    Queue queue{};
    PendingWrite pending{};
    uint32_t serial=UINT32_MAX,consumed=0;
    uint8_t packet[96]{};
    auto fill=[&]{++consumed;return 1234u;};
    assert(pending.prepare(queue,serial,packet,false,fill)==2);
    assert(serial==1 && packet[0]==0 && packet[1]==1 && pending.peak==1234);
    // Two GLINK Again replies interleaved with a microphone request.
    ++serial;
    for (unsigned n=0;n<2;++n) {
        assert(pending.prepare(queue,serial,packet,false,fill)==2);
        assert(packet[0]==0 && packet[1]==1 && serial==2);
        assert(consumed==1 && pending.peak==1234 && !queue.sent);
    }
    pending.accepted(queue);
    assert(queue.sent==1 && queue.acceptedToken==1 && !pending.token);
    assert(pending.prepare(queue,serial,packet,false,fill)==2);
    assert(packet[0]==1 && packet[1]==3 && consumed==2);
    // Stop while the write is still unsent. Silence replaces its samples once.
    unsigned cleared=0;
    auto silence=[&]{++cleared;return 0u;};
    assert(pending.prepare(queue,serial,packet,true,silence)==2);
    assert(pending.prepare(queue,serial,packet,true,silence)==2);
    assert(!pending.peak && cleared==1 && consumed==2 && queue.sent==1);
    pending.accepted(queue);
    assert(queue.sent==2 && queue.acceptedToken==3);
    queue.busy=true;
    assert(!pending.prepare(queue,serial,packet,false,fill));
    assert(consumed==2 && queue.sent==2);
}

static void capture() {
    // The seventh reply is copied while MicQueue::done is still six.
    MicTimeline clock{65000};
    clock.cursor+=6*480;
    assert(!clock.align(clock.cursor+480+90,480));
    assert(clock.calibrated && clock.lag==90);
    clock.cursor+=480;
    // A jump on the very next period must already clear the previous lap.
    const auto before=clock.cursor;
    assert(clock.align(before+480+90+1441,480));
    assert(clock.cursor==before+1441);
    clock.cursor+=480;
    const auto expected=clock.cursor;
    assert(!clock.align(expected+240+90+1440,240));
    assert(!clock.align(expected+240+90-1440,240));
    assert(clock.cursor==expected);
    assert(clock.align(expected+240+90-1441,240));
    assert(clock.cursor==expected-1441);
    // Fresh graph, negative starting lag and a whole four-reply batch.
    MicTimeline reopened{48000};
    for (unsigned i=0;i<4;++i) {
        assert(!reopened.align(48000,480));
        reopened.cursor+=480;
    }
    assert(reopened.lag==-480 && reopened.cursor==49920);
    assert(!reopened.align(49920,480));
}

int main() {
    handoff();
    watchdog();
    outputWindow();
    overlappingMix();
    fullWindow();
    playback();
    capture();
    std::puts("audio_tune_host: handoff, watchdog, output window, playback retry/drain and capture timing passed");
}
