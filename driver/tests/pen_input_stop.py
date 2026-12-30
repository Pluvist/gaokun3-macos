# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the cover's USB callbacks with a reentrant pipe and HID sink."""
from pathlib import Path
import os
import subprocess
import tempfile

native = Path(__file__).resolve().parents[1] / "board/gaokun3/native"
source = (native / "GaokunBoardHid.cpp").read_text(encoding="utf-8")


def section(first, last):
    begin = source.index(first)
    return source[begin:source.index(last, begin)]


code = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#define bzero(p,n) std::memset(p,0,n)
using IOReturn=int;
enum { kIOReturnSuccess=0,kIOReturnAborted=1,kIOReturnUnderrun=2,kIOMessageServicePropertyChange=3,
       WN8030_KEYBOARD_ID=21,WN8030_KEYBOARD_REPORT=9,WN8030_CONSUMER_ID=22,
       WN8030_CONSUMER_REPORT=3,WN8030_POINTER_ID=23,WN8030_POINTER_REPORT=8 };
unsigned errors,pipeError,bound,keys,rxPkts,lastRxLen;
void bump(unsigned &n){++n;}
unsigned get(unsigned &n){return n;}
struct IOLock {bool held=false;};
void IOLockLock(IOLock *l){assert(!l->held);l->held=true;}
void IOLockUnlock(IOLock *l){assert(l->held);l->held=false;}
struct IOService {
    bool inactive=false;
    unsigned holds=0;
    void retain(){++holds;}
    void release(){assert(holds);--holds;}
    void close(IOService *){}
    virtual void stop(IOService *){}
    bool isInactive(){return inactive;}
    void terminate(){assert(!inactive);inactive=true;}
};
''' + section("IOLock *bindingLock=", "unsigned ledWrites=") + r'''
struct Buffer {uint8_t bytes[64]{};void *getBytesNoCopy(){return bytes;}};
struct Completion {
    void *owner;
    void (*action)(void *,void *,int,uint32_t);
    void *param;
};
struct GaokunCoverIf : IOService {
''' + section("    struct Received ", "    IOService *ifaceRef") + r'''
    IOLock lock;
    IOService *ifaceRef=this,*pipe=this,*stylus=nullptr,*trackpad=nullptr;
    GaokunCoverIf *hid=this;
    void *ledSink=nullptr;
    Buffer storage[2]{},*rxBuf[2]={&storage[0],&storage[1]};
    Completion rxComp[2]{};
    bool armed[2]{},aux=false,keyReady=false,opened=true,pressed=false,media=false;
    unsigned stopping=0,refs=1,downs=0;
    enum Mode { Normal,StopOnSubmit,FailSubmit,StopOnSend,Overlap,StopWithQueue } mode=Normal;
    GaokunCoverIf(){rxLock=&lock;updateBinding(this,false,true,nullptr,0,nullptr,0,17);assert(submitSlot(0) && submitSlot(1));}
    void retain(){++refs;}
    void release(){assert(refs>1);--refs;}
    bool setProperty(const char *,bool value){assert(!lock.held && !(value && stopping));return true;}
    void messageClients(int){}
    void pressureComplete(unsigned,int,unsigned){assert(false);}
    void padFrame(const uint8_t *,bool=false){assert(false);}
    bool send(const uint8_t *p,unsigned) {
        assert(!lock.held && !inactive);
        if(p[0]==WN8030_KEYBOARD_ID) {
            pressed=p[1] || p[3];
            if(pressed)++downs;
            if(pressed && mode==StopOnSend) {
                stop(this);
                assert(!inactive); // current report still owns the sink
            }
        } else if(p[0]==WN8030_CONSUMER_ID)media=p[1] || p[2];
        return true;
    }
    void complete(unsigned slot,const uint8_t *data,unsigned n,int status=0) {
        assert(armed[slot] && !lock.held);
        armed[slot]=false;
        if(n)std::memcpy(storage[slot].bytes,data,n);
        const auto cb=rxComp[slot];
        cb.action(cb.owner,cb.param,status,n);
    }
    void cancelIn(IOService *,int,int status,void *) {
        assert(!lock.held);
        for(unsigned s=0;s<2;++s)if(armed[s])complete(s,nullptr,0,status);
    }
    int receiveAsync(IOService *,Buffer *buf,unsigned n,Completion *,int) {
        const unsigned slot=unsigned(buf==rxBuf[1]);
        assert(!lock.held && !armed[slot] && n==64);
        if(mode==FailSubmit)return 91;
        if(mode==StopOnSubmit)stop(this); // abort before new read lands
        armed[slot]=true;
        if(mode==Overlap || mode==StopWithQueue) {
            const bool stopNow=mode==StopWithQueue;
            mode=Normal;
            const uint8_t up[8]={},key[8]={0,0,7};
            complete(slot^1u,key,8);
            complete(slot,up,8); // both completions queue before outer deliver
            if(stopNow)stop(this);
        }
        return 0;
    }
''' + section("    void keyboardState(", "    bool setup(") + section(
    "    void deliver(", "    void padFrame(") + section(
    "    void allUp(", "    void pressureOffline(") + section(
    "    void releaseCover(", "    static void delayedWake(") + section(
    "    void stopReads(", "public:") + section(
    "    void stop(IOService *p) override", "    void free()") + r'''
};
int main(){
    using C=GaokunCoverIf;
    IOLock global;
    bindingLock=&global;
    const uint8_t held[9]={2,2,0,4},audio[]={0xe9,0};
    {
        C c;
        const unsigned oldErrors=errors;
        c.complete(0,nullptr,0);
        c.complete(1,nullptr,0);
        assert(c.readMask==3 && c.refs==3 && !c.pressed && errors==oldErrors);
        c.mode=C::FailSubmit;
        c.complete(0,held+1,8);
        assert(c.pressed && c.keyReady && c.downs==1 && c.readMask==2);
        c.complete(1,nullptr,0);
        assert(!c.pressed && !c.keyReady && !c.readMask && !(bound&4) && c.refs==1);
        c.stop(&c);
    }
    {
        C old;
        IOService first,second;
        updateBinding(&first,true,true,nullptr,0,nullptr,0,17);
        auto *retained=copyAuxInterface(&old);
        assert(retained==&first && first.holds==1);
        C replacement;
        updateBinding(&second,true,true,nullptr,0,nullptr,0,17);
        old.stop(&old);
        updateBinding(&first,true,false);
        assert(bound==5 && !copyAuxInterface(&old) && first.holds==1);
        retained->release();
        retained=copyAuxInterface(&replacement);
        assert(retained==&second && second.holds==1);
        updateBinding(&second,true,false);
        assert(bound==4 && !copyAuxInterface(&replacement));
        retained->release();
        replacement.stop(&replacement);
        assert(!bound && !first.holds && !second.holds && !global.held);
    }
    for(unsigned id:{0u,1u})for(auto mode:{C::Normal,C::StopOnSubmit,C::StopOnSend,C::FailSubmit,C::Overlap,C::StopWithQueue}) {
        C c;
        c.complete(0,held+1-id,8+id);
        c.complete(1,audio,2);
        assert(c.keyReady && c.pressed && c.media && c.refs==3);
        c.mode=mode;
        c.complete(0,held+1-id,8+id);
        if(mode==C::Overlap)assert(!c.pressed && c.downs==3 && c.refs==3);
        if(mode==C::FailSubmit) {
            assert(c.pressed && c.media && c.keyReady && c.downs==2 && c.refs==2);
            assert(pipeError==91 && (bound&4) && c.readMask==2);
            c.mode=C::Normal;
            c.complete(1,held+1-id,8+id);
            assert(c.pressed && c.keyReady && (bound&4) && c.refs==2);
        }
        if(mode==C::StopOnSubmit || mode==C::StopWithQueue)assert(c.downs==1);
        if(!c.stopping)c.stop(&c);
        assert(!c.opened && !c.pressed && !c.media && !c.keyReady && c.inactive);
        assert(!c.armed[0] && !c.armed[1] && !c.draining && c.refs==1 && !(bound&4));
    }
    std::puts("PASS IF2 held keys/media, stop during rearm/send, failed submit, overlapping reads");
}
'''
code = code.replace('__asm__ volatile("dmb oshld" ::: "memory");', "")
with tempfile.TemporaryDirectory() as tmp:
    src = Path(tmp) / "pen_input_stop.cpp"
    src.write_text(code, encoding="utf-8")
    exe = src.with_suffix(".exe")
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                    "-Werror", str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
