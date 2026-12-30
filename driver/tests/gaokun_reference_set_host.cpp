// SPDX-License-Identifier: MIT
#include "../gpu/native/GaokunCache.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

static uint64_t rng=0x84222325cbf29ce4ULL;
static uint64_t next() {
    rng^=rng<<13; rng^=rng>>7; rng^=rng<<17;
    return rng;
}

int main() {
    using namespace gkcache;
    static_assert(sizeof(ReferenceSet)<=64, "Keep the submit stack small");
    ReferenceSet missing(nullptr,23);
    assert(!missing.absent(1) && !missing.absent(1));
    uint64_t handles[flexEntries+1]{};
    unsigned checks=0;
    for(size_t n=0;n<=flexEntries+1;++n) {
        for(unsigned mode=0;mode!=4;++mode) {
            for(size_t i=0;i<n;++i)
                handles[i]=mode==0 ? i+1 : mode==1 ? ((i+1)<<8)|63u :
                    mode==2 ? UINT64_MAX-i : next();
            if(mode==3 && n>=4)handles[2]=handles[3];
            ReferenceSet set(handles,n);
            for(unsigned i=0;i<1024;++i) {
                const auto h=i==0 ? uint64_t(0) : n && (i&1) ?
                    (handles[(i/2)%n] ^ ((i&2)?0x8000000000000000ULL:0ULL)) : next();
                const bool expected=absent(handles,n,h);
                assert(set.absent(h)==expected);
                assert(mayOmit(set,h,8192,0,0)==expected);
                assert(!mayOmit(set,h,8192,1,16384));
                assert(!mayOmit(set,h,16384,0,16384));
                assert(mayOmit(set,h,16384,0,16384,true)==expected);
                ++checks;
            }
        }
    }
    // Include both sides of a 256 boundary. Exercise the wider-list
    // fallback where two distinct handles share the same index bit.
    for(uint64_t start : {uint64_t(1),uint64_t(247),uint64_t(UINT64_MAX-256)}) {
        for(size_t i=0;i<8;i++)handles[i]=start+i;
        for(unsigned window=255;window<=256;++window) {
            handles[7]=start+window;
            ReferenceSet set(handles,8);
            for(unsigned i=0;i<512;++i) {
                const uint64_t h=start+i;
                assert(set.absent(h)==absent(handles,8,h));
            }
        }
    }
    // Exercise low-byte collisions across the optional upper bound. A
    // 64-bit handle must never alias a smaller 32-bit upper bound.
    for(uint64_t high : {uint64_t(UINT32_MAX)-1,uint64_t(UINT32_MAX),
                         uint64_t(UINT32_MAX)+1,uint64_t(UINT32_MAX)+256,
                         uint64_t(UINT64_MAX)}) {
        for(unsigned i=0;i<8;++i)handles[i]=1+uint64_t(i)*256;
        handles[7]=high;
        ReferenceSet set(handles,8);
        assert(!set.absent(handles[0]));
        assert(!set.absent(high));
        assert(!set.absent(0));
        for(uint64_t query : {high,high-256,uint64_t(1),uint64_t(257),uint64_t(2049),
                              uint64_t(0x100000001ULL),uint64_t(UINT64_MAX)}) {
            assert(set.absent(query)==absent(handles,8,query));
        }
    }
    // The same array is reused by subsequent jobs, never the old filter.
    handles[0]=47;
    ReferenceSet fresh(handles,16);
    assert(!fresh.absent(47) && !fresh.absent(47));
    std::printf("PASS %u indexed lookups vs exact handle scans\n",checks);
}
