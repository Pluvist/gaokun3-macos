// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 tests/pen_input_host.cpp -o pen_input_host
#include "../board/gaokun3/native/GaokunStylusPressure.h"
#include <cassert>
#include <cstdio>
#include <cstring>

namespace {
// Synthetic HID fixtures, not device captures. The vendor usages and report
// length must come from the actual interface at run time.
constexpr uint8_t composite[]={
    0x06,0x0a,0xff, 0x09,0x21, 0xa1,1, 0x85,0x55,
    0x15,0, 0x26,0xff,0, 0x75,8, 0x95,10, 0x09,0x22, 0x81,2,
    0x09,0x23, 0x91,2, 0x09,0x24, 0xb1,2, 0xc0,
    0x05,1, 0x09,2, 0xa1,1, 0x85,4, 0x09,1, 0x81,2, 0xc0
};
constexpr uint8_t sample[]={0x55,7,9, 0,0, 0x34,0x12, 0xff,0xf, 0xfe,0x3f};
static_assert(sizeof(sample)==gkpen::minBytes);

void pressureOnly() {
    gkpen::PressureDescriptor d{};
    unsigned calls=0;
    auto send=[&](const uint8_t *b,unsigned n) {
        ++calls;
        assert(n==sizeof(sample) && !std::memcmp(b,sample,n));
        return calls!=2; // simulate a rejected report
    };
    assert(!d.deliver(sample,sizeof(sample),send));
    assert(d.select(composite,sizeof(composite)));
    assert(d.length==23 && !std::memcmp(d.bytes,composite,22) && d.bytes[22]==0xc0);
    assert(d.reportBytes==sizeof(sample));
    uint8_t packet[65];
    std::memset(packet,0xa5,sizeof(packet));
    std::memcpy(packet,sample,sizeof(sample));
    assert(!d.deliver(nullptr,11,send));
    for(unsigned n=0;n<sizeof(sample);++n)assert(!d.deliver(packet,n,send));
    assert(!d.deliver(packet,sizeof(packet),send));
    for(unsigned id=0;id<=255;++id) {
        packet[0]=uint8_t(id);
        if(id!=0x55)assert(!d.deliver(packet,64,send));
    }
    assert(!calls);
    packet[0]=0x55;
    assert(d.deliver(packet,64,send)); // do not forward transfer padding
    assert(!d.deliver(sample,sizeof(sample),send));
    assert(d.deliver(sample,sizeof(sample),send) && calls==3);
    // Failure to read the descriptor on re-enumeration must disable delivery.
    assert(!d.select(nullptr,0) && !d.length && !d.reportBytes);
    assert(!d.deliver(packet,64,send) && calls==3);
}

void descriptorBounds() {
    gkpen::PressureDescriptor d{};
    for(unsigned n=0;n<31;++n)assert(!d.select(composite,n));
    assert(!d.select(composite,gkpen::descriptorLimit+1));
    uint8_t changed[sizeof(composite)];
    auto reject=[&](unsigned i,uint8_t value) {
        std::memcpy(changed,composite,sizeof(changed));
        changed[i]=value;
        assert(!d.select(changed,sizeof(changed)) && !d.length);
    };
    reject(1,0x0d); // other page
    reject(3,0x15); // no application usage
    reject(6,0); // physical collection
    reject(7,0x09); // ID byte inside a Usage
    reject(8,0x10); // other vendor channel
    reject(9,0x05); // usage page switch
    reject(14,0xfe); // long item
    reject(15,0); reject(15,33);
    reject(17,9); reject(17,64);
    reject(18,0x0b); // extended usage
    reject(20,0x91); // output only
    reject(21,3); // constants in place of pressure
    reject(21,0); // selector array
    reject(21,6); // relative values
    reject(28,0x81); // interleaved feature/output and input
    reject(30,0xc1); // malformed End Collection

    // The descriptor can declare multiple input fields and a larger payload.
    uint8_t split[]={
        0x06,0x0a,0xff, 0x0a,0x44,0x11, 0xa1,1, 0x85,0x55,
        0x75,8, 0x95,2, 0x09,1, 0x81,2,
        0x75,16, 0x95,4, 0x09,2, 0x81,2,
        0x75,8, 0x95,53, 0x81,3, 0xc0
    };
    assert(d.select(split,sizeof(split)) && d.reportBytes==64);
    assert(d.length==sizeof(split) && !std::memcmp(d.bytes,split,d.length));
    uint8_t zero[64]={0x55}; // still a pressure sample, never a generated tip
    unsigned calls=0;
    auto send=[&](const uint8_t *b,unsigned n){++calls;return b==zero && n==64;};
    assert(!d.deliver(zero,63,send) && !calls);
    assert(d.deliver(zero,64,send) && calls==1);
    // An independent data field after all four samples is not padding.
    uint8_t extra[sizeof(split)+2];
    std::memcpy(extra,split,30);
    extra[30]=0x09; extra[31]=3;
    extra[32]=0x81; extra[33]=2; extra[34]=0xc0;
    assert(!d.select(extra,sizeof(extra)));
    split[29]=54;
    assert(!d.select(split,sizeof(split)));
    split[29]=1;
    split[27]=1;
    assert(!d.select(split,sizeof(split))); // unaligned report
}

void compositeIsolation() {
    // Report ID is global in HID. End Collection does not restore it.
    gkpen::PressureDescriptor d{};
    uint8_t changed[sizeof(composite)];
    auto reject=[&](unsigned n) {
        assert(d.select(composite,sizeof(composite)));
        assert(!d.select(changed,n) && !d.length && !d.reportBytes);
        assert(!d.deliver(sample,sizeof(sample),[](const uint8_t *,unsigned) {
            assert(false);
            return true;
        }));
    };
    std::memcpy(changed,composite,sizeof(changed));
    changed[38]=0x55; // second application declares another input on ID 55
    reject(sizeof(changed));
    changed[37]=0x15; // Logical Minimum instead of Report ID, inherits 55
    reject(sizeof(changed));
    changed[37]=0x85;
    changed[38]=0;
    reject(sizeof(changed)); // invalid ID
    std::memcpy(changed,composite,sizeof(changed));
    for(unsigned n=32;n<sizeof(changed);++n)reject(n); // truncated sibling
    changed[15]=1; changed[17]=80;
    reject(sizeof(changed)); // a bitmap also occupies ten bytes
    changed[15]=16; changed[17]=5;
    reject(sizeof(changed)); // word fields cannot start at the frequency bytes
    std::memcpy(changed,composite,sizeof(changed));
    changed[20]=0x82; changed[22]=1; changed[23]=0xc0;
    assert(d.select(changed,24) && d.reportBytes==11); // buffered bytes
    changed[5]=0x09; changed[7]=0xa1; changed[8]=1;
    changed[9]=0x85; changed[10]=0x55;
    reject(24); // two competing application usages

    // IF0 also carries vendor (10), mouse (04) and consumer (0f) input.
    // 85 55 inside an item payload is not a Report ID.
    constexpr uint8_t siblings[]={
        0x06,0x0a,0xff, 0x09,1, 0xa1,1, 0x85,0x10, 0x0a,0x85,0x55, 0x81,2, 0xc0,
        0x05,1, 0x09,2, 0xa1,1, 0x85,4, 0x09,1, 0xa1,0, 0x09,0x30, 0x81,6, 0xc0,0xc0,
        0x05,0x0c, 0x09,1, 0xa1,1, 0x85,0x0f, 0x09,1, 0x81,2, 0xc0
    };
    uint8_t shared[31+sizeof(siblings)];
    std::memcpy(shared,composite,31);
    std::memcpy(shared+31,siblings,sizeof(siblings));
    shared[31+15+7]=0x55; // explicit ID collision in a nested mouse input
    assert(!d.select(shared,sizeof(shared)));
    shared[31+15+7]=4;
    assert(d.select(shared,sizeof(shared)) && d.length==23 && d.reportBytes==11);
    uint8_t packet[64]={};
    std::memcpy(packet+1,sample,sizeof(sample)); // embedded 55 in a status payload
    unsigned calls=0;
    auto send=[&](const uint8_t *p,unsigned n) {
        ++calls;
        assert(n==11 && p[1]==7 && p[2]==9);
        constexpr unsigned expected[]={0,0x1234,4095,16382};
        for(unsigned i=0;i<4;++i)
            assert((p[3+2*i] | (unsigned(p[4+2*i])<<8))==expected[i]);
        return true;
    };
    const uint8_t ids[]={0x10,0x04,0x0f,0x02};
    for(auto id:ids) {
        packet[0]=id;
        assert(!d.deliver(packet,sizeof(packet),send));
    }
    assert(!calls && d.deliver(sample,sizeof(sample),send) && calls==1);
}

void reportLengths() {
    uint8_t descriptor[sizeof(composite)],packet[64]={0x55};
    std::memcpy(descriptor,composite,sizeof(composite));
    for(unsigned i=1;i<sizeof(packet);++i)packet[i]=uint8_t(i);
    gkpen::PressureDescriptor d{};
    for(unsigned count=0;count<=255;++count) {
        descriptor[17]=uint8_t(count);
        const bool valid=count>=10 && count<=63;
        assert(d.select(descriptor,sizeof(descriptor))==valid);
        for(unsigned n=0;n<=sizeof(packet);++n) {
            unsigned calls=0;
            auto send=[&](const uint8_t *bytes,unsigned length) {
                ++calls;
                assert(length==count+1 && length<=n && !std::memcmp(bytes,packet,length));
                return true;
            };
            const bool complete=valid && n>=count+1;
            assert(d.deliver(packet,n,send)==complete && calls==unsigned(complete));
        }
    }
}
}

int main() {
    pressureOnly();
    compositeIsolation();
    descriptorBounds();
    reportLengths();
    std::puts("pen_input_host passed");
}
