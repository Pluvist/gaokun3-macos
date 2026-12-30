// SPDX-License-Identifier: BSD-2-Clause-Patent
// Synchronous, deterministic scheduling at the USB/HID boundaries. No device I/O.
#pragma once
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include "GaokunStylusPressure.h"
#include "Wn8030.h"
#include "pointer.inc"

using IOReturn=int;
using IOOptionBits=unsigned;
using SInt32=int32_t;
using wait_result_t=int;
using thread_t=void *;
enum {kIOReturnSuccess=0,kIOReturnAborted=1,kIOReturnUnderrun=2,
      kIOMessageServicePropertyChange=3,kIODirectionIn=4,kIODirectionNone=5,
      kIOHIDReportTypeInput=0,KERN_SUCCESS=0};
#define OSDeclareDefaultStructors(name) public:
#define OSSafeReleaseNULL(p) do {if(p){(p)->release();(p)=nullptr;}} while(false)
#define bzero(p,n) std::memset(p,0,n)
#include "types.inc"

unsigned held=0,objects=0,locks=0;
struct IOLock {bool busy=false, input=false;};
unsigned inputHeld=0,cancelInInput=0,staleReports=0,terminations=0;
struct IOService;
void (*duringControl)(IOService *,Request)=nullptr;
void (*duringChildStart)(IOService *)=nullptr;
void (*duringPadStart)(IOService *)=nullptr;
void (*duringKeyStart)(IOService *)=nullptr;
void (*duringAbort)(void *)=nullptr;
IOLock *IOLockAlloc(){++locks;return new IOLock;}
void IOLockFree(IOLock *l){assert(!l->busy && locks);--locks;delete l;}
void IOLockLock(IOLock *l){assert(!l->busy);l->busy=true;if(l->input)++inputHeld;else ++held;}
void IOLockUnlock(IOLock *l){assert(l->busy);l->busy=false;if(l->input){assert(inputHeld);--inputHeld;}else{assert(held);--held;}}
void *IOMalloc(unsigned n){return new uint8_t[n];}
void IOFree(void *p,unsigned){delete[] static_cast<uint8_t *>(p);}
struct OSObject {
    unsigned refs=1;
    OSObject(){++objects;}
    virtual ~OSObject(){assert(objects);--objects;}
    virtual void free(){}
    void retain(){assert(refs);++refs;}
    void release(){assert(refs);if(!--refs){free();delete this;}}
};
struct IOBufferMemoryDescriptor:OSObject {
    uint8_t bytes[64]{};
    unsigned length=0;
    static IOBufferMemoryDescriptor *withCapacity(unsigned n,int){assert(n<=64);return new IOBufferMemoryDescriptor;}
    static IOBufferMemoryDescriptor *withBytes(const void *p,unsigned n,int dir){
        auto *buf=withCapacity(n,dir);
        std::memcpy(buf->bytes,p,n);
        buf->length=n;
        return buf;
    }
    void *getBytesNoCopy(){return bytes;}
    void setLength(unsigned n){assert(n<=64);length=n;}
};
using Buffer=IOBufferMemoryDescriptor;
struct Pipe:OSObject {
    struct Slot {UsbCompletion cb{};Buffer *buf=nullptr;} slots[2]{};
    unsigned failures=0,attempts=0,aborts=0;
    bool deferredAbort=false;
    void *owner=nullptr;
    void (*before)(Pipe &,unsigned)=nullptr;
    void (*after)(Pipe &,unsigned)=nullptr;
    unsigned armed()const{return unsigned(slots[0].buf!=nullptr)+2*unsigned(slots[1].buf!=nullptr);}
    void complete(unsigned slot,const uint8_t *p=nullptr,unsigned n=0,int status=0){
        assert(!held && slot<2 && slots[slot].buf);
        auto s=slots[slot];
        slots[slot]={};
        if(n && n<=64){assert(p);std::memcpy(s.buf->bytes,p,n);}
        s.cb.action(s.cb.owner,s.cb.parameter,status,n);
    }
    void abort(){
        for(unsigned i=0;i<2;++i)if(slots[i].buf)complete(i,nullptr,0,kIOReturnAborted);
    }
};
struct IOService:OSObject {
    IOService *provider=nullptr;
    mutable unsigned providerReads=0;
    uint64_t registryId=reinterpret_cast<uintptr_t>(this);
    uint64_t getRegistryEntryID(){return registryId;}
    Pipe *pipeRef=nullptr;
    unsigned number=0,idleCount=0,controls=0;
    bool inactive=false,openedMock=false;
    const uint8_t *descriptorData=nullptr;
    unsigned descriptorSize=0;
    int descriptorStatus=0;
    virtual IOService *probe(IOService *p,SInt32 *){return p;}
    virtual bool start(IOService *p){provider=p;return true;}
    virtual bool willTerminate(IOService *,IOOptionBits){return true;}
    bool stopQueued=false;
    virtual bool didTerminate(IOService *p,IOOptionBits,bool *defer){
        // IOService::didTerminate schedules stop for a closed provider.
        if(!*defer && !p->openedMock)stopQueued=true;
        return true;
    }
    virtual void stop(IOService *){}
    bool isInactive()const{return inactive;}
    void terminate(){assert(!held && !inactive);inactive=true;++terminations;}
    bool setProperty(const char *,bool){return true;}
    IOService *getProvider()const{++providerReads;return provider;}
    IOService *metaCast(const char *type){
        assert(!std::strcmp(type,"IOUSBHostDevice"));
        return provider?nullptr:this;
    }
    bool open(IOService *){assert(!openedMock);openedMock=true;return true;}
    void close(IOService *){assert(openedMock);openedMock=false;}
};
#include "bindings.inc"
bool isCover(IOService *p,uint64_t *id=nullptr){
    if(!p || (p->number!=0 && p->number!=2))return false;
    auto *d=coverDevice(p);
    if(id)*id=d?d->getRegistryEntryID():0;
    return true;
}
bool prop(IOService *p,const char *key,unsigned n){
    assert(!std::strcmp(key,"bInterfaceNumber"));
    return p->number==n;
}
int control(IOService *p,Request r,void *data,uint32_t &n,uint32_t){
    assert(!held);
    ++p->controls;
    if(auto hook=duringControl){duringControl=nullptr;hook(p,r);}
    if(r.request==6 && r.value==0x2200){
        if(!p->descriptorData){n=0;return 17;}
        assert(p->descriptorSize<=r.length);
        n=p->descriptorSize;
        std::memcpy(data,p->descriptorData,n);
        return p->descriptorStatus;
    }else{
        if(r.request==10 && r.type==0x21)++p->idleCount;
        n=r.length;
    }
    return 0;
}
OSObject *copyInPipe(IOService *p,uint8_t ep){
    if(!p->pipeRef || ep!=(p->number ? 0x81:0x83))return nullptr;
    p->pipeRef->retain();
    return p->pipeRef;
}
int setIfIdle(IOService *,unsigned){return 0;}
int setPipeIdle(OSObject *,unsigned){return 0;}
Buffer *createIfBuf(IOService *,int d,unsigned n){return Buffer::withCapacity(n,d);}
Buffer *gaokun_cover_rx_buffer(){return Buffer::withCapacity(64,kIODirectionIn);}
int receiveAsync(OSObject *obj,Buffer *b,unsigned n,UsbCompletion *cb,unsigned){
    auto &pipe=*static_cast<Pipe *>(obj);
    auto slot=unsigned(reinterpret_cast<uintptr_t>(cb->parameter));
    assert(!held && slot<2 && !pipe.slots[slot].buf && n==64);
    ++pipe.attempts;
    pipe.owner=cb->owner;
    if(pipe.failures&(1u<<slot))return 91;
    if(auto hook=pipe.before){pipe.before=nullptr;hook(pipe,slot);}
    pipe.slots[slot]={*cb,b};
    if(auto hook=pipe.after){pipe.after=nullptr;hook(pipe,slot);}
    return 0;
}
int cancelIn(OSObject *obj,unsigned,IOReturn,IOService *){
    assert(!held);
    auto &pipe=*static_cast<Pipe *>(obj);
    ++pipe.aborts;
    cancelInInput+=inputHeld!=0;
    if(auto hook=duringAbort){duringAbort=nullptr;hook(pipe.owner);}
    if(!pipe.deferredAbort)pipe.abort();
    return 0;
}
// Normally tests invoke delayedWake explicitly. A deferred start instead
// owns the production retain until the scheduled entry returns.
struct PendingThread {
    void (*entry)(void *,int)=nullptr;
    void *context=nullptr;
};
PendingThread *deferThread=nullptr;
int kernel_thread_start(void (*entry)(void *,int),void *ctx,thread_t *thread){
    if(!deferThread)return 1;
    assert(!deferThread->entry);
    *deferThread={entry,ctx};
    *thread=deferThread;
    deferThread=nullptr;
    return KERN_SUCCESS;
}
// Match the utility-thread entry used for delayed wake and LED work.
constexpr int kGaokunPriUtility=20;
int kernel_thread_start_priority(void (*entry)(void *,int),void *ctx,int priority,thread_t *thread){
    assert(priority==kGaokunPriUtility);
    return kernel_thread_start(entry,ctx,thread);
}
void thread_deallocate(thread_t){}
void thread_set_thread_name(thread_t,const char *){}
thread_t current_thread(){return nullptr;}
void thread_terminate(thread_t){}
void IOSleep(unsigned){}
uint64_t ticks=0;
unsigned clockReads=0;
uint64_t mach_absolute_time(){++clockReads;return ticks;}
void absolutetime_to_nanoseconds(uint64_t t,uint64_t *ns){*ns=t*125/3;}
IOService *unplugAtActivity=nullptr;
unsigned inputActivities=0;
void gaokun_input_activity(){
    ++inputActivities;
    if(unplugAtActivity){unplugAtActivity->inactive=true;unplugAtActivity=nullptr;}
}

struct GaokunStylus:IOService {
    gkpen::PressureDescriptor descriptor{};
    Buffer *input=nullptr;
    unsigned attempts=0,accepted=0;
    bool reject=false,lastZero=false;
    void (*onSend)(IOService *)=nullptr;
    static GaokunStylus *make(IOService *parent,const gkpen::PressureDescriptor &d){
        if(!d.length)return nullptr;
        auto *s=new GaokunStylus;
        s->provider=parent;
        s->descriptor=d;
        if(auto hook=duringChildStart){duringChildStart=nullptr;hook(parent);}
        s->input=Buffer::withCapacity(d.reportBytes,kIODirectionNone);
        return s;
    }
    void free()override{OSSafeReleaseNULL(input);}
    int handleReport(Buffer *b,int,unsigned){
        assert(!held && !inactive && b==input && b->length==descriptor.reportBytes);
        assert(b->bytes[0]==gkpen::reportId);
        ++attempts;
        if(auto hook=onSend){onSend=nullptr;hook(provider);assert(!inactive);}
        if(reject)return 19;
        ++accepted;
        lastZero=true;
        for(unsigned i=3;i<gkpen::minBytes;++i)if(b->bytes[i])lastZero=false;
        return 0;
    }
#include "frame.inc"
};
struct GaokunBoardHid:IOService {
    void (*ledSink)(void *,uint8_t)=nullptr;
    void *ledCtx=nullptr;
    bool down=false,readyProperty=false,media=false;
    uint8_t acceptedKey[WN8030_KEYBOARD_REPORT]={};
    unsigned keyDowns=0,keyUps=0,mediaUps=0;
    bool pointerHeld=false;
    unsigned pointerReports=0,pointerMoves=0;
    void (*onPointer)(IOService *)=nullptr;
    unsigned rejectKeyUps=0,rejectMediaUps=0,repeatedDowns=0;
    void (*onSend)(IOService *)=nullptr;
    static GaokunBoardHid *make(IOService *parent,bool,bool){
        auto *s=new GaokunBoardHid;
        s->provider=parent;
        if(auto hook=duringKeyStart){duringKeyStart=nullptr;hook(parent);}
        return s;
    }
    bool setProperty(const char *name,bool v){
        assert(!held && !std::strcmp(name,"GaokunKeyboardReady"));
        if(inactive){++staleReports;return false;}
        readyProperty=v;
        return true;
    }
    void messageClients(int){}
    int handleReport(Buffer *b,int,unsigned){
        assert(!held);
        if(inactive){++staleReports;return 19;}
        if(b->bytes[0]==WN8030_KEYBOARD_ID){
            assert(b->length==WN8030_KEYBOARD_REPORT);
            bool pressed=b->bytes[1]!=0;
            for(unsigned i=3;i<b->length;++i)pressed|=b->bytes[i]!=0;
            if(!pressed && rejectKeyUps){--rejectKeyUps;return 19;}
            std::memcpy(acceptedKey,b->bytes,b->length);
            if(pressed && down)++repeatedDowns;
            down=pressed;
            if(down)++keyDowns;else ++keyUps;
            if(auto hook=onSend){onSend=nullptr;hook(provider);assert(!inactive);}
        }else if(b->bytes[0]==WN8030_CONSUMER_ID){
            if(!b->bytes[1] && !b->bytes[2] && rejectMediaUps){--rejectMediaUps;return 19;}
            media=b->bytes[1] || b->bytes[2];
            if(!media)++mediaUps;
        }else if(b->bytes[0]==WN8030_POINTER_ID){
            assert(b->length==WN8030_POINTER_REPORT);
            ++pointerReports;
            pointerHeld=b->bytes[1]!=0;
            for(unsigned i=2;i<b->length;++i)if(b->bytes[i]){++pointerMoves;break;}
            if(auto hook=onPointer){onPointer=nullptr;hook(provider);assert(!inactive);}
        }
        return 0;
    }
#include "send.inc"
};
#include "GaokunTrackpad.h"
#if defined(TEST_LIFETIME)
struct GaokunTrackpad:IOService {
#include "mtstate.inc"
    static inline bool unavailable=false;
    unsigned reports=0,downs=0,ups=0,rejectNeutral=0,rejectActive=0;
    void (*onReport)(IOService *)=nullptr;
    static GaokunTrackpad *make(IOService *parent){
        if(unavailable)return nullptr;
        auto *pad=new GaokunTrackpad;
        pad->provider=parent;
        if(auto hook=duringPadStart){duringPadStart=nullptr;hook(parent);}

        return pad;
    }

    int handleReport(Buffer *b,int,unsigned){
        assert(!held && b && b->length>=12);
        if(inactive){++staleReports;return 19;}
        if(b->bytes[7]==2 && rejectNeutral){--rejectNeutral;return 19;}
        if(b->bytes[7]==3 && rejectActive){--rejectActive;return 19;}
        ++reports;
        for(unsigned i=12;i<b->length;i+=9){
            unsigned phase=b->bytes[i+3]>>5;
            downs+=phase==3;
            ups+=phase==7;
        }
        if(auto hook=onReport){onReport=nullptr;hook(provider);assert(!inactive);}
        return 0;
    }
#include "mtframe.inc"
};
#else
struct GaokunTrackpad:IOService {
    uint64_t ms=0;
    unsigned frames=0;
    static GaokunTrackpad *make(IOService *){return new GaokunTrackpad;}
    void frame(const uint8_t *,uint64_t t,unsigned &,IOService *,bool &){assert(!inactive);++frames;ms=t;}
};
#endif
#include "cover.inc"
