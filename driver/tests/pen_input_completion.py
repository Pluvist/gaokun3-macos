# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the IF0 completion path with a mock USB pipe and HID sink."""
import os
from pathlib import Path
import subprocess
import tempfile

native = Path(__file__).resolve().parents[1] / "board/gaokun3/native"
source = (native / "GaokunBoardHid.cpp").read_text(encoding="utf-8")
start = source.index("    void pressureOffline(")
methods = source[start:source.index("    void releaseCover(", start)]
# The mock fills an ordinary host buffer, with no DMA to synchronize.
methods = methods.replace('__asm__ volatile("dmb oshld" ::: "memory");', "")

code = r'''
#include "GaokunStylusPressure.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#define bzero(ptr,len) std::memset(ptr,0,len)
using IOReturn = int;
constexpr int kIOReturnSuccess=0;
unsigned errors=0,rx0Pkts=0;
unsigned get(unsigned value) {return value;}
void bump(unsigned &value) {++value;}
struct Buffer {
    uint8_t bytes[64]{};
    void *getBytesNoCopy() {return bytes;}
};
struct Sink {
    gkpen::PressureDescriptor descriptor{};
    bool offline=false;
    int acceptedPackets=0;
    unsigned samples=0,last=0;
    bool isInactive() const {return offline;}
    void terminate() {assert(!offline && acceptedPackets==-1);offline=true;}
    void frame(const uint8_t *p,unsigned n,const unsigned &) {
        assert(!offline);
        descriptor.deliver(p,n,[&](const uint8_t *b,unsigned length){
            assert(length==11);
            last=b[9]|(unsigned(b[10])<<8);
            ++samples;
            return true;
        });
    }
};
struct Channel {
    Sink *stylus;
    Buffer *rxBuf[1];
    unsigned stopping=0,armed=0;
    bool fail=false;
    bool submitSlot(unsigned slot) {
        assert(slot==0);
        if(fail || stopping)return false;
        ++armed;
        return true;
    }
''' + methods + r'''
};
int main() {
    const uint8_t desc[]={6,10,255,9,3,0xa1,1,0x85,0x55,0x75,8,0x95,10,9,4,0x81,2,0xc0};
    for(unsigned mode=0;mode<4;++mode) {
        Sink sink{};
        assert(sink.descriptor.select(desc,sizeof(desc)));
        Buffer in{};
        Channel c{&sink,{&in}};
        in.bytes[0]=0x55; in.bytes[9]=0xfe; in.bytes[10]=0x3f;
        c.pressureComplete(0,0,11);
        assert(sink.last==0x3ffe && sink.samples==1 && c.armed==1);
        c.pressureComplete(0,0,0);
        assert(c.armed==2 && sink.samples==1);
        in.bytes[0]=0x55;
        c.pressureComplete(0,0,10);
        in.bytes[0]=0x10;
        c.pressureComplete(0,0,64);
        assert(c.armed==4 && sink.samples==1 && sink.last==0x3ffe);
        if(mode==0) {
            c.fail=true;
            in.bytes[0]=0x55;
            c.pressureComplete(0,0,11); // final zero pressure precedes failed rearm
            assert(sink.samples==2 && sink.last==0);
        } else {
            if(mode==1)c.pressureComplete(0,1,11);
            if(mode==2)c.pressureComplete(0,0,65);
            if(mode==3){c.stopping=1;c.pressureComplete(0,0,0);}
            assert(sink.samples==1 && sink.last==0x3ffe); // no synthetic sample
        }
        assert(c.armed==4 && sink.offline==(mode!=3));
    }
    assert(errors==3 && rx0Pkts==13);
    std::puts("PASS IF0 first/last pressure, empty transfer, rearm failure and stop");
}
'''

with tempfile.TemporaryDirectory() as tmp:
    src = Path(tmp) / "pen_input_completion.cpp"
    src.write_text(code, encoding="utf-8")
    exe = src.with_suffix(".exe")
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                    "-Werror", "-I", str(native), str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
