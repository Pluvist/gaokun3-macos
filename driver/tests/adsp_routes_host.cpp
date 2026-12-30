// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <thread>
#include <cassert>
#include <atomic>
#include <cstdio>
static void IOSleep(unsigned) {std::this_thread::yield();}
#include "GaokunMediaRoutes.h"

using namespace gaokun;
static void overlap(unsigned first,unsigned second) {
    MediaRoutes routes{};
    unsigned freeSlots=10;
    std::atomic<unsigned> step{0};
    auto stream=[&](unsigned slots,unsigned begin,unsigned end) {
        while (step.load()!=begin) std::this_thread::yield();
        MediaLease lease(routes);
        const auto initial=lease.capacity(freeSlots);
        assert(initial==10);
        freeSlots-=slots;
        const int rc=lease.streaming(slots,[&] {
            step=begin+1;
            while(step.load()!=end) std::this_thread::yield();
            return -9;
        });
        assert(rc==-9);
        freeSlots+=slots;
        assert(lease.capacity(freeSlots)==initial);
        assert(lease.capacity(freeSlots-1)!=initial);
        step=end+1;
    };
    std::thread a(stream,first,0,2),b(stream,second,1,3);
    a.join();b.join();
    assert(freeSlots==10 && !routes.busy && !routes.owned && step==4);
}
int main() {
    overlap(1,2);overlap(2,1);
    puts("PASS concurrent CB103/CB101 open, overlap, reversed exit and foreign slot loss");
}
