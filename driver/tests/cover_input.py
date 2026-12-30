"""Exercise MP clock wakes, USB2 hotplug and held-button recovery offline."""
from pathlib import Path
import os
import subprocess
import tempfile

native = Path(__file__).resolve().parents[1] / 'board/gaokun3/native'
driver = (native / 'GaokunCover.cpp').read_text(encoding='utf-8')
usb = (native / 'GaokunUsb.h').read_text(encoding='utf-8')


def section(source, start, end):
    begin = source.index(start)
    return source[begin:source.index(end, begin)]


# Compile the driver's own helpers. Only IOKit waits and MMIO are simulated.
code = r'''
#include "GaokunUsbLink.h"
#include "GaokunTrackpad.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

#include "MpRegs.h"
unsigned u3Resumes, u3Skipped, clockParks;
''' + section(driver, 'unsigned counter(', 'void dmaStats(') + section(
    driver, 'template<class Read,class Write,class Delay,class Clocked>', '// Join the PM tree') + r'''

struct Port {
    static constexpr uint32_t suspended=0x0e000663, resuming=0x000007e3;
    uint32_t before=suspended, after=resuming, hcs=0x06000340;
    uint32_t command=1, status=0, afterCommand=1, afterStatus=0;
    bool clocks=true, selfResumed=false;

    void run(unsigned expected) const {
        check(expected,true);
        if(hcs==0x06000340)check(expected,false);
    }
    void check(unsigned expected,bool mp) const {
        unsigned writes=0, elapsed=0, portReads=0;
        const unsigned target=gkusb::portsc(mp?3:1);
        u3Resumes=u3Skipped=0;
        resumeUsb2Ports(mp,[&](unsigned off) -> uint32_t {
            assert(!elapsed || clocks); // don't read a gated controller
            if(off==4)return hcs;
            if(off==gkusb::cmd)return elapsed?afterCommand:command;
            if(off==gkusb::sts)return elapsed?afterStatus:status;
            if(off==target){
                assert(elapsed==(portReads?20u:0u));
                ++portReads;
                return elapsed?after:before;
            }
            assert(mp); // external SuperSpeed must be left untouched
            assert(off==gkusb::portsc(1) || off==gkusb::portsc(2) || off==gkusb::portsc(4));
            return 0;
        },[&](unsigned off,uint32_t value) {
            assert(off==target && writes<2 && portReads==writes+1);
            assert(elapsed==(writes?20u:0u));
            assert(value==(((writes?after:before)&0x0e00c200u)|(writes?0x10000u:0x101e0u)));
            ++writes;
        },[&](unsigned ms) {
            assert(ms==(writes==1?20u:2u));
            elapsed+=ms;
        },[&] {return clocks;});
        assert(writes==expected && u3Resumes==(mp && (writes==2 || selfResumed)));
        assert(u3Skipped==(mp && writes==1 && !selfResumed));
        if(writes && clocks && afterCommand==1 && !afterStatus)assert(portReads==2);
        assert(elapsed==(writes==2?22u:writes?20u:0u));
    }
};

void resumeTests() {
    for(unsigned bits=0;bits<65536;++bits) {
        const unsigned speed=(bits>>10)&15;
        const bool usb2=speed>=1 && speed<=3 && (bits&3)==3 && (bits&512) && !(bits&24);
        for(unsigned state:{3u,15u}) {
            assert(gkusb::usb2Link(bits,state)==(usb2 && ((bits>>5)&15)==state));
            assert(!gkusb::usb2Link(bits|0x80000000u,state));
        }
    }
    Port{}.run(2);
    Port p;
    p.before|=0x00fe0000u; p.after|=0x00fec000u; p.run(2); // stale change flags, new PIC
    for(unsigned bit:{1u,2u,8u,16u,512u,1u<<31}) {
        p={}; p.before^=bit; p.run(0);
        p={}; p.after^=bit; p.run(1);
    }
    for(unsigned bit:{1u<<17,1u<<18,1u<<19,1u<<20,1u<<21,1u<<11}) {
        p={}; p.after^=bit; p.run(1); // detach/replug, reset, new speed
    }
    p={}; p.after^=0x1e0u; p.selfResumed=true; p.run(1); // now U0
    p.after|=1u<<22; p.run(1); // automatic resume with PLC
    p.after|=1u<<17; p.selfResumed=false; p.run(1); // U0 belongs to a new device
    p={}; p.after|=1u<<22; p.run(2); // PLC is expected
    p={}; p.after=UINT32_MAX; p.run(1);
    p={}; p.hcs=UINT32_MAX; p.run(0);
    p={}; p.command=3; p.run(0);
    p={}; p.status=1; p.run(0);
    p={}; p.afterCommand=0; p.run(1);
    p={}; p.afterStatus=gkusb::fatal; p.run(1);
    p={}; p.clocks=false; p.run(1);
}

''' + section(driver, 'constexpr unsigned secondaryMask(', 'constexpr bool pending(') + r'''
struct Watcher {
    unsigned clockEpoch=0, route=0, registered=7, enabled=7, blocks=0;
    bool clockParked=false, running=true, lock=false;
    enum { THREAD_UNINT, THREAD_WAITING, THREAD_CONTINUE_NULL };
    static unsigned get(const unsigned &v){return counter(v);}
    static void bump(unsigned &v){inc(v);}
    bool live() const {return running;}
    int IOSimpleLockLockDisableInterrupt(bool &l){assert(!l);l=true;return 0;}
    void IOSimpleLockUnlockEnableInterrupt(bool &l,int){assert(l);l=false;}
    int assert_wait(unsigned *p,int){assert(lock && p==&route);return THREAD_WAITING;}
    void thread_block(int){assert(clockParked && !lock);++blocks;}
''' + section(driver, '    bool clockEventLocked()', '    // GICD write') + r'''
};

void wakeTests() {
    Watcher w;
    unsigned epoch=w.clockEpoch;
    assert(!w.clockEventLocked());
    w.parkForClocks(epoch); // interrupt between the clock check and the wait
    assert(!w.blocks);
    w.parkForClocks(w.clockEpoch);
    assert(w.blocks==1 && w.clockEventLocked() && !w.clockEventLocked());
    w.enabled=1;
    w.parkForClocks(w.clockEpoch);
    w.enabled=7;
    w.running=false;
    w.parkForClocks(w.clockEpoch);
    assert(w.blocks==1 && clockParks==1 && !w.clockParked);
}

void releaseTests() {
    for(unsigned fingers:{0u,1u,5u}) {
        gkpad::Stream stream;
        uint8_t down[29]={}, up[29]={};
        down[28]=1;
        for(unsigned i=0;i<fingers;++i)down[5*i]=uint8_t(3|(i<<2));
        stream.update(down,5,[](const gkpad::Input &){return true;});
        unsigned attempts=0;
        stream.update(up,5,[&](const gkpad::Input &packet) {
            assert(!packet.bytes[1] && packet.length==12+9*fingers);
            for(unsigned i=0;i<fingers;++i)assert((packet.bytes[15+9*i]>>5)==7);
            assert((packet.bytes[9]>>3)==6+attempts);
            return ++attempts==2;
        });
        assert(attempts==2 && !stream.resync && !stream.delivered.count() && !stream.delivered.click);
        attempts=0;
        stream.update(down,10,[&](const gkpad::Input &){++attempts;return false;});
        assert(attempts==1 && stream.resync); // never replay a failed press
        stream.update(down,12,[](const gkpad::Input &){return true;});
        stream.update(up,14,[&](const gkpad::Input &){++attempts;return false;});
        assert(attempts==3 && stream.resync && stream.delivered.click);
    }
}

void dragTests() {
    gkpad::Stream stream;
    uint8_t raw[29]={3};
    raw[28]=1;
    unsigned events=0;
    auto held=[&](const gkpad::Input &packet) {
        assert(packet.bytes[1] && (packet.bytes[9]&1));
        ++events;
        return true;
    };
    auto drop=[](const gkpad::Input &){return false;};
    stream.update(raw,1,held);
    raw[1]=12;
    stream.update(raw,2,drop);
    assert(!stream.resync && !stream.delivered.contacts[0].x);
    raw[1]=15;
    stream.update(raw,3,[&](const gkpad::Input &p) {
        assert(p.length==21 && (p.bytes[15]>>5)==4);
        return held(p);
    });
    assert(events==2 && stream.delivered.contacts[0].x==15);
    raw[5]=7;
    stream.update(raw,4,drop); // new contact lost while the button stays held
    assert(stream.resync);
    stream.update(raw,5,held);
    assert(events==4 && !stream.resync && stream.delivered.count()==2);
    raw[0]=11; raw[5]=0; raw[28]=0;
    stream.update(raw,6,[&](const gkpad::Input &p) {
        assert(!p.bytes[1] && !(p.bytes[9]&1));
        if(events++==4)assert(p.length==30 && (p.bytes[15]>>5)==7 && (p.bytes[24]>>5)==7);
        else assert(p.length==21 && (p.bytes[15]>>5)==3);
        return true;
    });
    assert(events==6);
    // A finger lift with no button must also recover if the first send
    // fails. Repeated neutral snapshots and a new stream stay silent.
    uint8_t up[29]={};
    unsigned lifts=0;
    stream.update(up,7,[&](const gkpad::Input &p) {
        assert(!p.bytes[1] && p.length==21 && (p.bytes[15]>>5)==7);
        return ++lifts==2;
    });
    assert(lifts==2 && !stream.resync && !stream.delivered.count());
    auto unexpected=[](const gkpad::Input &){assert(false);return false;};
    stream.update(up,8,unexpected);
    gkpad::Stream reconnected;
    reconnected.update(up,9,unexpected);
    // If the button was released during a failed contact transition,
    // do not carry the old press through the next release snapshot.
    reconnected.update(raw,10,[](const gkpad::Input &){return true;});
    raw[28]=1;
    reconnected.update(raw,11,held);
    raw[5]=7;
    reconnected.update(raw,12,drop);
    assert(reconnected.resync);
    reconnected.update(up,13,[&](const gkpad::Input &p) {
        assert(!p.bytes[1] && p.length==21 && (p.bytes[15]>>5)==7);
        ++lifts;
        return true;
    });
    assert(lifts==3 && !reconnected.delivered.click && !reconnected.resync);
}

int main(){
    resumeTests();
    wakeTests();
    releaseTests();
    dragTests();
    puts("PASS MP and external USB2 suspend, hotplug, clock wake, HID lift and drag recovery");
}
'''

with tempfile.TemporaryDirectory() as tmp:
    registers = section(usb, 'constexpr unsigned cmd=', 'struct Window')
    (Path(tmp) / 'MpRegs.h').write_text('namespace gkusb {\n' + registers + '}\n', encoding='utf-8')
    src = Path(tmp) / 'cover_input.cpp'
    src.write_text(code, encoding='utf-8')
    exe = src.with_suffix('.exe')
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-I', str(native), str(src), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
