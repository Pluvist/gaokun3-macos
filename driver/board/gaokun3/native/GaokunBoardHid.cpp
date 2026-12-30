// SPDX-License-Identifier: BSD-2-Clause-Patent
// 26C5035r. See cover_abi.py and Kernel.framework IOKit/usb.
// The physical cover binds at the USB interface, before the generic HID
// probe. Feature reports for the virtual trackpad are answered locally.
#include "OriginalHidDeviceABI.h"
#include "GaokunHidStartup.h"
#include "GaokunUsb.h"
#include "GaokunCoverDescriptor.inc"
#include "GaokunTrackpad.h"
#include "GaokunStylusPressure.h"
#include "GaokunThreadPrio.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <mach/kmod.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSOrderedSet.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>

struct __attribute__((packed)) Request {
    uint8_t type,request;
    uint16_t value,index,length;
};
static_assert(sizeof(Request)==8);
extern "C" {
extern kmod_info_t g_kernel_kmod_info;
void initBoardHid() __asm__("__GLOBAL__sub_I_GaokunBoardHid.cpp");
kern_return_t OSKextLoadKextWithIdentifier(const char *);
void native_buttons_set_sink(void (*)(void *,uint32_t),void *);
bool gaokun_button_hid();
bool gaokun_cover_bind();
IOBufferMemoryDescriptor *gaokun_cover_rx_buffer(void);
void gaokun_hid_stats(char *,size_t);
int gaokun_if0_accepted(void);
void gaokun_cover_input_stats(char *,size_t);
void gaokun_trackpad_stats(char *,size_t);
void gaokun_input_activity(void);
#if GK3_MAIN
void gaokun_pen_report(const uint8_t *,unsigned);
void gaokun_pen_disconnected(void);
#endif
typedef void (*UsbCompAction)(void *,void *,IOReturn,uint32_t);
struct UsbCompletion {
    void *owner;
    UsbCompAction action;
    void *parameter;
};
// Exact nonvirtual calls. Verified against 26C62 symbols via cover_abi.py.
IOReturn control(IOService *,Request &,void *,uint32_t &,uint32_t)
    __asm__("__ZN18IOUSBHostInterface13deviceRequestERN11StandardUSB13DeviceRequestEPvRjj");
OSObject *copyInPipe(IOService *,uint8_t) __asm__("__ZN18IOUSBHostInterface8copyPipeEh");
IOBufferMemoryDescriptor *createIfBuf(IOService *,IOOptionBits,mach_vm_size_t)
    __asm__("__ZN18IOUSBHostInterface14createIOBufferEjy");
IOReturn setIfIdle(IOService *,uint32_t) __asm__("__ZN18IOUSBHostInterface13setIdlePolicyEj");
IOReturn setPipeIdle(OSObject *,uint32_t) __asm__("__ZN13IOUSBHostPipe13setIdlePolicyEj");
IOReturn receiveAsync(OSObject *,IOMemoryDescriptor *,uint32_t,UsbCompletion *,uint32_t)
    __asm__("__ZN13IOUSBHostPipe2ioEP18IOMemoryDescriptorjP19IOUSBHostCompletionj");
IOReturn cancelIn(OSObject *,uint32_t,IOReturn,IOService *)
    __asm__("__ZN13IOUSBHostPipe5abortEjiP9IOService");
}
namespace {
// Same bit layout as NativeHidInput report 2 on R35.
constexpr uint8_t consumer[]={
    0x05,0x0c,0x09,0x01,0xa1,0x01,0x85,2,0x09,0x40,0x09,0x30,0x09,0xe9,0x09,0xea,
    0x15,0,0x25,1,0x75,1,0x95,4,0x81,2,0x75,4,0x95,1,0x81,3,0xc0};
unsigned bound,keys,pads,errors,blocked,regs,buttonEvents,ready;
unsigned seen,configured,padFrames,scrolls,buttonEdges,setupFaults,pipeError;
unsigned rxPkts,rx0Pkts,lastRxLen,epIf2,epIf0,ep2Mask,devStsInfo,rd0Len,rd2Len;
unsigned trackpadProduct,mtGets,mtSets,mtFailed,mtDown,mtUp,mtPeak,mtClicks;
// Serialize interface replacement with the delayed wake worker. The
// binding mask describes the newest instance, even while the previous
// instance still has abort completions to drain.
IOLock *bindingLock=nullptr;
unsigned lastCoverIds=0x0b0a; // diagnostic snapshot only
IOService *gIf0Ref=nullptr,*gIf0Owner=nullptr,*gIf2Owner=nullptr;
#if GK3_MAIN
// The pen mailbox is global. Serialize its atomic-only updates with IF0
// publication, including read loss while the control interface stays bound.
bool penOnline=false; // under bindingLock
void disconnectPenLocked() {
    if(penOnline)gaokun_pen_disconnected();
    penOnline=false;
}
#endif
// Capture the common USB device's registry ID while probing the attached
// interface. Retaining a detached interface does not pin its provider chain.
uint64_t boundDevice[2]={}; // indexed by aux (IF2, IF0), under bindingLock
bool pairedLocked() {
    return boundDevice[0] && boundDevice[0]==boundDevice[1];
}
// Only publication on the same interface supersedes earlier starts,
// even after detach. Writers hold bindingLock, setup checks between requests.
uint64_t publishedStart[2]={}; // indexed by aux (IF2, IF0)
bool superseded(bool aux,uint64_t serial) {
    return serial && serial<__atomic_load_n(&publishedStart[aux],__ATOMIC_ACQUIRE);
}
// Keep callback ownership separate from the IF0 control request target.
// A new driver retains its predecessor until retirement outside bindingLock.
using KeepBinding=bool (*)(IOService *); // evaluated under bindingLock
IOService *updateBinding(IOService *owner,bool aux,bool attach,IOService *provider=nullptr,
                         unsigned ids=0,const unsigned *stopping=nullptr,uint64_t serial=0,uint64_t device=0,
                         KeepBinding keep=nullptr) {
    IOLockLock(bindingLock);
    IOService *&current=aux?gIf0Owner:gIf2Owner;
    const unsigned mask=aux?1u:4u;
    IOService *old=nullptr;
    if(attach && ((keep && current && keep(current)) || (stopping && __atomic_load_n(stopping,__ATOMIC_ACQUIRE)) ||
                  superseded(aux,serial))) {
        IOLockUnlock(bindingLock);
        return nullptr;
    }
    if(attach) {
        if(provider && current && current!=owner) {
            old=current;
            old->retain();
        }
#if GK3_MAIN
        if(aux && current!=owner) {
            disconnectPenLocked();
            penOnline=true;
        }
#endif
        current=owner;
        boundDevice[aux]=device;
        if(serial)__atomic_store_n(&publishedStart[aux],serial,__ATOMIC_RELEASE);
        if(aux)gIf0Ref=provider?provider:owner;
        else if(provider)__atomic_store_n(&lastCoverIds,ids,__ATOMIC_RELEASE);
        __atomic_fetch_or(&bound,mask,__ATOMIC_RELEASE);
    } else if(current==owner) {
#if GK3_MAIN
        if(aux)disconnectPenLocked();
#endif
        current=nullptr;
        boundDevice[aux]=0;
        if(aux)gIf0Ref=nullptr;
        __atomic_fetch_and(&bound,~mask,__ATOMIC_RELEASE);
    }
    IOLockUnlock(bindingLock);
    return old;
}
IOService *copyAuxInterface(IOService *cover) {
    IOLockLock(bindingLock);
    auto *p=gIf2Owner==cover && pairedLocked()?gIf0Ref:nullptr;
    if(p)p->retain();
    IOLockUnlock(bindingLock);
    return p;
}
bool ownsCover(IOService *cover,IOService *aux=nullptr) {
    IOLockLock(bindingLock);
    const bool match=gIf2Owner==cover && (!aux || (gIf0Ref==aux && pairedLocked()));
    IOLockUnlock(bindingLock);
    return match;
}
unsigned ledWrites=0;
static_assert(WN8030_KEYBOARD_REPORT==9 && WN8030_POINTER_REPORT==8 &&
              WN8030_TOUCHPAD_FINGERS==3 && WN8030_TOUCHPAD_REPORT==21);
void bump(unsigned &v){__atomic_add_fetch(&v,1u,__ATOMIC_RELAXED);}
unsigned get(unsigned &v){return __atomic_load_n(&v,__ATOMIC_RELAXED);}
bool prop(IOService *s,const char *key,unsigned n) {
    auto *obj=s?s->copyProperty(key):nullptr;
    auto *num=OSDynamicCast(OSNumber,obj);
    bool ok=num && num->unsigned32BitValue()==n;
    OSSafeReleaseNULL(obj);
    return ok;
}
IOService *coverDevice(IOService *p) {
    auto *d=p->getProvider();
    while(d && !d->metaCast("IOUSBHostDevice"))d=d->getProvider();
    return d;
}
bool isCover(IOService *p,uint64_t *device=nullptr) {
    if(!p || !p->metaCast("IOUSBHostInterface") || !prop(p,"bInterfaceClass",3) ||
       !(prop(p,"bInterfaceNumber",0)||prop(p,"bInterfaceNumber",2)))return false;
    auto *d=coverDevice(p);
    if(!prop(d,"idVendor",0x12d1)||!prop(d,"idProduct",0x10b8))return false;
    if(device)*device=d->getRegistryEntryID();
    for(auto *i=d;i;i=i->getProvider())if(i->metaCast("GaokunCoverHost"))return true;
    return false;
}

// Copy the prelinked USB trackpad rule only for our new child. The Huawei
// switch is mechanical. Advertising a force sensor suppresses real clicks.
bool registerTrackpad(OSDictionary *stock) {
    auto *defaults=OSDynamicCast(OSDictionary,stock->getObject("DefaultMultitouchProperties"));
    if(!defaults)return false;
    auto *caps=OSDictionary::withDictionary(defaults);
    auto *rule=OSDictionary::withDictionary(stock);
    auto *parent=IOService::serviceMatching("GaokunTrackpad");
    auto *score=OSNumber::withNumber(100000,32);
    auto *rules=OSArray::withCapacity(1);
    const bool ok=caps && rule && parent && score && rules &&
        caps->setObject("ForceSupported",kOSBooleanFalse) &&
        caps->setObject("ActuationSupported",kOSBooleanFalse) &&
        rule->setObject("DefaultMultitouchProperties",caps) &&
        rule->setObject("IOParentMatch",parent) &&
        rule->setObject("IOProbeScore",score) && rules->setObject(rule) &&
        gIOCatalogue->addDrivers(rules,false);
    OSSafeReleaseNULL(rules);
    OSSafeReleaseNULL(score);
    OSSafeReleaseNULL(parent);
    OSSafeReleaseNULL(rule);
    OSSafeReleaseNULL(caps);
    return ok;
}

unsigned prepareTrackpad() {
    (void)OSKextLoadKextWithIdentifier("com.apple.driver.AppleMultitouchDriver");
    (void)OSKextLoadKextWithIdentifier("com.apple.driver.AppleTopCaseHIDEventDriver");
    (void)OSKextLoadKextWithIdentifier("com.apple.driver.AppleTopCaseDriverV2");
    auto *query=OSDictionary::withCapacity(1);
    auto *cls=OSString::withCString("AppleMultitouchTrackpadHIDEventDriver");
    SInt32 generation=0;
    auto *candidates=query && cls && query->setObject("IOClass",cls)
        ? gIOCatalogue->findDrivers(query,&generation) : nullptr;
    OSSafeReleaseNULL(cls);
    OSSafeReleaseNULL(query);
    if(!candidates)return 0;
    // Prefer the USB TopCase profile. Some collections have only HID Bridge.
    OSDictionary *usb=nullptr,*bridge=nullptr;
    for(unsigned i=0;i<candidates->getCount();++i) {
        auto *rule=OSDynamicCast(OSDictionary,candidates->getObject(i));
        if(!rule || rule->getObject("IOParentMatch"))continue;
        auto *vendor=OSDynamicCast(OSNumber,rule->getObject("VendorID"));
        auto *ids=OSDynamicCast(OSArray,rule->getObject("ProductIDArray"));
        auto *transport=OSDynamicCast(OSString,rule->getObject("Transport"));
        if(!vendor || vendor->unsigned32BitValue()!=0x05ac || !ids || ids->getCount()!=1 ||
           (transport && !transport->isEqualTo("USB")))continue;
        auto *product=OSDynamicCast(OSNumber,ids->getObject(0));
        if(!product)continue;
        if(product->unsigned32BitValue()==0x0265)usb=rule;
        if(product->unsigned32BitValue()==2)bridge=rule;
    }
    unsigned id=0;
    if(usb && registerTrackpad(usb))id=0x0265;
    else if(bridge && registerTrackpad(bridge))id=2;
    candidates->release();
    return id;
}
}

class GaokunTrackpad final:public IOHIDDevice {
    OSDeclareDefaultStructors(GaokunTrackpad)
    gkpad::Features features{};
    gkpad::Stream stream{};
    unsigned generation=0,observed=0;

    bool send(const gkpad::Input &report) {
        auto *buf=IOBufferMemoryDescriptor::withBytes(report.bytes,report.length,kIODirectionNone);
        const bool ok=buf && handleReport(buf,kIOHIDReportTypeInput,0)==kIOReturnSuccess;
        OSSafeReleaseNULL(buf);
        if(!ok){bump(errors);return false;}
        bump(pads);
        unsigned fingers=0;
        for(unsigned pos=12;pos<report.length;pos+=9) {
            const unsigned phase=report.bytes[pos+3]>>5;
            if(phase==3)bump(mtDown);
            if(phase==7)bump(mtUp);
            else ++fingers;
        }
        if(fingers>get(mtPeak))__atomic_store_n(&mtPeak,fingers,__ATOMIC_RELAXED);
        if(report.bytes[1] && !stream.delivered.click)bump(mtClicks);
        return true;
    }

public:
    OSString *newTransportString() const override {return OSString::withCString("USB");}
    OSString *newProductString() const override {return OSString::withCString("Huawei Magnetic Keyboard Trackpad");}
    OSNumber *newVendorIDNumber() const override {return OSNumber::withNumber(0x05ac,32);}
    OSNumber *newProductIDNumber() const override {return OSNumber::withNumber(get(trackpadProduct),32);}
    OSNumber *newLocationIDNumber() const override {return OSNumber::withNumber(0x03300002,32);}
    OSNumber *newPrimaryUsagePageNumber() const override {return OSNumber::withNumber(1,32);}
    OSNumber *newPrimaryUsageNumber() const override {return OSNumber::withNumber(2,32);}
    IOReturn newReportDescriptor(IOMemoryDescriptor **out) const override {
        if(!out)return kIOReturnBadArgument;
        *out=IOBufferMemoryDescriptor::withBytes(gkpad::descriptor,sizeof(gkpad::descriptor),kIODirectionNone);
        return *out?kIOReturnSuccess:kIOReturnNoMemory;
    }
    using IOHIDDevice::getReport;
    using IOHIDDevice::setReport;
    IOReturn getReport(IOMemoryDescriptor *report,IOHIDReportType type,IOOptionBits opts) override {
        if(type!=kIOHIDReportTypeFeature || !report)return kIOReturnUnsupported;
        bump(mtGets);
        uint8_t bytes[gkpad::Features::capacity];
        const unsigned length=features.read(uint8_t(opts),bytes);
        if(!length){bump(mtFailed);return kIOReturnUnsupported;}
        if(report->getLength()<length){bump(mtFailed);return kIOReturnNoSpace;}
        if(report->writeBytes(0,bytes,length)!=length){bump(mtFailed);return kIOReturnError;}
        if(auto *buf=OSDynamicCast(IOBufferMemoryDescriptor,report))buf->setLength(length);
        return kIOReturnSuccess;
    }
    IOReturn setReport(IOMemoryDescriptor *report,IOHIDReportType type,IOOptionBits opts) override {
        if(type!=kIOHIDReportTypeFeature || !report)return kIOReturnUnsupported;
        bump(mtSets);
        uint8_t bytes[2];
        if(report->getLength()!=sizeof bytes || report->readBytes(0,bytes,sizeof bytes)!=sizeof bytes ||
           !features.write(uint8_t(opts),bytes,sizeof bytes)) {
            bump(mtFailed);
            return kIOReturnUnsupported;
        }
        // A disable between frames requires a lift. Repeating enable must
        // not split a drag or generate a second click.
        if(uint8_t(opts)!=1 && !bytes[1])__atomic_add_fetch(&generation,1u,__ATOMIC_RELEASE);
        return kIOReturnSuccess;
    }
    // The owning IF2 drainer serializes frames and final all-up. HID may
    // synchronously stop the provider, even between a lift and a new press.
    void frame(const uint8_t *raw,uint64_t ms,unsigned &stopping,IOService *usb,bool &notified) {
        // Only releaseCover passes a null USB source. Let it own the
        // bounded neutral retry even when USB disappears before a scan.
        if(!usb) {
            if(stream.delivered.count() || stream.delivered.click)
                stream.emit({},ms,[this](const gkpad::Input &r){return !isInactive() && send(r);});
            else stream.resync=false; // no accepted contact or button to release
            return;
        }
        // The shared IF2 pipe can still be receiving keys after MT retires.
        if(isInactive())return;
        // The IF2 drainer pins usb. It can go inactive before willTerminate,
        // including between the two reports of a single contact change.
        auto transmit=[this,&stopping,usb,&notified](const gkpad::Input &r){
            // Share one notification across packed scans. A contact resync
            // can carry the first button UP since a rejected held-click lift.
            const bool buttonReleased=stream.heldClick && !r.bytes[1];
            if(!notified && (!stream.resync || buttonReleased)) {
                notified=true;
                gaokun_input_activity();
            }
            return !get(stopping) && !isInactive() && !usb->isInactive() && send(r);
        };
        const unsigned mode=__atomic_load_n(&generation,__ATOMIC_ACQUIRE);
        if(mode!=observed) {
            const bool active=stream.delivered.count() || stream.delivered.click;
            if(!active || stream.emit({},ms,transmit))observed=mode;
        }
        if(mode==observed && __atomic_load_n(&features.enabled,__ATOMIC_ACQUIRE))
            stream.update(raw,ms,transmit);
    }
    static GaokunTrackpad *make(IOService *parent) {
        if(!get(trackpadProduct))return nullptr;
        auto *pad=OSTypeAlloc(GaokunTrackpad);
        if(!pad || !pad->init() || !pad->attach(parent)) {
            OSSafeReleaseNULL(pad);
            return nullptr;
        }
        pad->setProperty("Built-In",false);
        pad->setProperty("HIDDefaultBehavior",true);
        pad->setProperty("MultipleInterfaceEnabled",false);
        if(!pad->start(parent)) {
            pad->detach(parent);
            pad->release();
            return nullptr;
        }
        return pad;
    }
};
OSDefineMetaClassAndStructors(GaokunTrackpad,IOHIDDevice)

// A separate, input-only vendor collection for IOHID clients. The OSK
// watches GaokunBoardHid for a live keyboard. Pressure alone must neither
// identify a keyboard nor create a Digitizer / Pen contact.
class GaokunStylus final:public IOHIDDevice {
    OSDeclareDefaultStructors(GaokunStylus)
    gkpen::PressureDescriptor descriptor{};
    IOBufferMemoryDescriptor *input=nullptr;
public:
    OSString *newTransportString() const override {return OSString::withCString("USB");}
    OSString *newProductString() const override {return OSString::withCString("Gaokun3 M-Pencil Pressure");}
    OSNumber *newVendorIDNumber() const override {return OSNumber::withNumber(0x12d1,32);}
    OSNumber *newProductIDNumber() const override {return OSNumber::withNumber(0x10b8,32);}
    IOReturn newReportDescriptor(IOMemoryDescriptor **out) const override {
        if(!out)return kIOReturnBadArgument;
        *out=IOBufferMemoryDescriptor::withBytes(descriptor.bytes,descriptor.length,kIODirectionNone);
        return *out?kIOReturnSuccess:kIOReturnNoMemory;
    }
    void frame(const uint8_t *bytes,unsigned n,const unsigned &stopping) {
        descriptor.deliver(bytes,n,[&](const uint8_t *b,unsigned len){
            // The newest raw LE16 can be zero while older slots are nonzero.
            // This tracks a pressure transition, never tip or proximity.
            const bool nonzero=b[9] || b[10];
            auto submit=[&](){
                memcpy(input->getBytesNoCopy(),b,len);
                input->setLength(len);
                if(handleReport(input,kIOHIDReportTypeInput,0)==kIOReturnSuccess)return true;
                bump(errors);
                return false;
            };
            if(!submit()) {
                // IF0 can go silent after this report. Retry the exact bytes
                // once, before rearming, and never across stop or handover.
                if(nonzero || !lastNonzero || __atomic_load_n(&stopping,__ATOMIC_ACQUIRE) ||
                   isInactive())return false;
                if(!submit())return false;
            }
            lastNonzero=nonzero;
            // One IF0 drainer writes this child. Count each accepted packet once.
            const int count=__atomic_load_n(&acceptedPackets,__ATOMIC_RELAXED);
            if(count>=0 && count<INT32_MAX)__atomic_store_n(&acceptedPackets,count+1,__ATOMIC_RELAXED);
            return true;
        });
    }
    bool lastNonzero=false;
    int acceptedPackets=0;
    static GaokunStylus *make(IOService *parent,const gkpen::PressureDescriptor &d) {
        if(!d.length)return nullptr;
        auto *dev=OSTypeAlloc(GaokunStylus);
        if(!dev || !dev->init() ||
           !(dev->input=IOBufferMemoryDescriptor::withCapacity(d.reportBytes,kIODirectionNone)) ||
           !dev->attach(parent)) {
            OSSafeReleaseNULL(dev);
            return nullptr;
        }
        dev->descriptor=d;
        dev->setProperty("Built-In",true);
        if(!dev->start(parent)){dev->detach(parent);dev->release();return nullptr;}
        return dev;
    }
    void free() override {
        OSSafeReleaseNULL(input);
        IOHIDDevice::free();
    }
};
OSDefineMetaClassAndStructors(GaokunStylus,IOHIDDevice)

class GaokunBoardHid final:public IOHIDDevice {
    OSDeclareDefaultStructors(GaokunBoardHid)
public:
    using IOHIDDevice::setReport;
    bool cover=false;
    void (*ledSink)(void *,uint8_t)=nullptr;
    void *ledCtx=nullptr;
    bool keyboardOnly=false;
    OSString *newTransportString() const override {return OSString::withCString(cover?"USB":"Embedded");}
    OSString *newProductString() const override {return OSString::withCString(cover?"Huawei Magnetic Keyboard Cover":"Gaokun3 Buttons");}
    OSNumber *newVendorIDNumber() const override {return OSNumber::withNumber(0x12d1,32);}
    OSNumber *newProductIDNumber() const override {return OSNumber::withNumber(cover?0x10b8:0,32);}
    IOReturn newReportDescriptor(IOMemoryDescriptor **out) const override {
        if(!out)return kIOReturnBadArgument;
        // The first two complete collections are keyboard and consumer keys.
        // The pinned descriptor's final collection is the fallback mouse.
        static_assert(sizeof(smartCoverDescriptor)==179);
        const unsigned coverLength=keyboardOnly?90:sizeof(smartCoverDescriptor);
        *out=IOBufferMemoryDescriptor::withBytes(cover?smartCoverDescriptor:consumer,
                   cover?coverLength:sizeof(consumer),kIODirectionNone);
        return *out?kIOReturnSuccess:kIOReturnNoMemory;
    }
    IOReturn getReport(IOMemoryDescriptor *,IOHIDReportType,IOOptionBits) override {
        if(cover)bump(blocked);
        return kIOReturnUnsupported;
    }
    IOReturn getReport(IOMemoryDescriptor *d,IOHIDReportType t,IOOptionBits o,UInt32,IOHIDCompletion *) override {
        return getReport(d,t,o);
    }
    IOReturn setReport(IOMemoryDescriptor *report,IOHIDReportType type,IOOptionBits options) override {
        if(!cover || !report || type!=kIOHIDReportTypeOutput)return kIOReturnUnsupported;
        uint8_t bytes[2]={0,0};
        const IOByteCount len=report->readBytes(0,bytes,sizeof bytes);
        uint8_t leds=0;
        if(len>=2 && bytes[0]==WN8030_KEYBOARD_ID) leds=bytes[1];
        else if(len==1 && (options&0xffu)==WN8030_KEYBOARD_ID) leds=bytes[0];
        else return kIOReturnUnsupported;
        auto sink=__atomic_load_n(&ledSink,__ATOMIC_ACQUIRE);
        if(sink) sink(__atomic_load_n(&ledCtx,__ATOMIC_ACQUIRE),uint8_t(leds&1u));
        return kIOReturnSuccess;
    }
    bool send(const uint8_t *b,unsigned n) {
        auto *buf=IOBufferMemoryDescriptor::withBytes(b,n,kIODirectionNone);
        // No report reached HID if allocation failed. Give a first key or
        // partial lift one more allocation, never a second handleReport.
        // Neutral keyboard reports already get one retry from the caller.
        if(!buf && n==WN8030_KEYBOARD_REPORT && b[0]==WN8030_KEYBOARD_ID && !isInactive()) {
            for(unsigned i=1;i<n;++i)if(b[i]) {
                // The IF2 callback pins its owner, which retains ifaceRef
                // until free(). Replacement can leave both objects alive.
                auto *owner=getProvider();
                if(!owner || owner->isInactive() || !ownsCover(owner))break;
                auto *source=owner->getProvider();
                if(!source || source->isInactive())break;
                buf=IOBufferMemoryDescriptor::withBytes(b,n,kIODirectionNone);
                if(buf && (isInactive() || source->isInactive() || owner->isInactive() ||
                           !ownsCover(owner)))OSSafeReleaseNULL(buf);
                break;
            }
        }
        bool ok=buf && handleReport(buf,kIOHIDReportTypeInput,0)==kIOReturnSuccess;
        OSSafeReleaseNULL(buf);
        if(!ok)bump(errors);
        return ok;
    }
    static void buttons(void *ctx,uint32_t mask) {
        const uint8_t r[]={2,uint8_t(mask&14)};
        if(static_cast<GaokunBoardHid *>(ctx)->send(r,sizeof(r)))bump(buttonEvents);
    }
    static GaokunBoardHid *make(IOService *parent,bool usb,bool separatePad=false) {
        auto *dev=OSTypeAlloc(GaokunBoardHid);
        if(!dev || !dev->init() || !dev->attach(parent)){OSSafeReleaseNULL(dev);return nullptr;}
        dev->cover=usb;
        dev->keyboardOnly=separatePad;
        if(!usb)dev->setProperty("Built-In",true);
        dev->setProperty("HIDDefaultBehavior",true);
        if(!dev->start(parent)){dev->detach(parent);dev->release();return nullptr;}
        return dev;
    }
};
OSDefineMetaClassAndStructors(GaokunBoardHid,IOHIDDevice)

class GaokunCoverIf final:public IOService {
    OSDeclareDefaultStructors(GaokunCoverIf)
    GaokunBoardHid *hid=nullptr;
    GaokunTrackpad *trackpad=nullptr;
    GaokunStylus *stylus=nullptr;
#if GK3_MAIN
    bool rawPressureSeen=false; // bindingLock, independent of HID acceptance
#endif
    OSObject *pipe=nullptr;
    IOBufferMemoryDescriptor *rxBuf[2]={nullptr,nullptr};
    UsbCompletion rxComp[2]={};
    struct Received {unsigned slot; IOReturn status; uint32_t length;};
    uint64_t usbDeviceId=0;
    // Descriptor selections belong to this interface, including failed reads.
    uint8_t inputModeId=0x0a,switchId=0x0b,consumerId=0;
    IOLock *rxLock=nullptr;
    Received pendingRx[2]{};
    unsigned pendingCount=0;
    unsigned readMask=0; // IF2 slots in flight or queued for the drainer
    bool draining=false,finishOnDrain=false;
    bool coverReleased=false; // IF2 drainer or sole finalizer
    IOService *ifaceRef=nullptr;
    uint32_t ledWant=0,ledRunning=0,ledLast=0;
    // Velocity-adaptive EMA smoother (4-bit fixed point), tap-to-click, and fine scroll state
    int32_t smX[16]={}, smY[16]={};
    unsigned smMask=0;
    uint32_t lastPadMs=0;
    bool tapActive=false, tapMoved=false, tapPhys=false;
    uint32_t tapStartMs=0;
    unsigned tapMaxFingers=0, tapStartX=0, tapStartY=0;
    int32_t scrPrevX=0, scrPrevY=0, scrAccX=0, scrAccY=0;
    unsigned stopping=0;
    bool opened=false;
    bool aux=false;
    bool keyReady=false;
    void keyboardState(bool value) {
        if(keyReady==value || !hid || hid->isInactive() || (value && get(stopping)))return;
        if(hid->setProperty("GaokunKeyboardReady",value)) {
            keyReady=value;
            hid->messageClients(kIOMessageServicePropertyChange);
        }
    }
    bool setup(IOService *p,Request r,void *data=nullptr) {
        uint32_t n=0;
        return !p->isInactive() && !control(p,r,data,n,1000) && n==r.length;
    }
    wn8030_pointer pointer{};
    bool configure(IOService *p,unsigned i,gkpen::PressureDescriptor &pressure,uint64_t serial) {
        // Match the physical cover only. A rejected optional class request
        // must not make the keyboard unavailable or force GET_REPORT.
        auto step=[&](unsigned bit,Request r,void *data=nullptr) {
            if(p->isInactive() || get(stopping))return false;
            if(setup(p,r,data))__atomic_fetch_or(&configured,bit,__ATOMIC_RELEASE);
            else __atomic_fetch_or(&setupFaults,bit,__ATOMIC_RELEASE);
            return !p->isInactive() && !get(stopping);
        };
        if(auto *dev=p->getProvider()) {
            dev->setProperty("kUSBRemoteWakeOverride",false);
            dev->setProperty("kUSBHostDevicePropertyRemoteWakeOverride",false);
        }
        // Read HID Report Descriptor (GET_DESCRIPTOR 0x2200) like Windows/Linux/R35 IOUSBHostHIDDevice;
        // 12d1:10b8 firmware may gate Interrupt IN reporting until the report descriptor is fetched.
        if(auto *rdBuf=static_cast<uint8_t *>(IOMalloc(1024))) {
            bzero(rdBuf,1024);
            uint32_t rdN=0;
            Request rDesc={0x81,0x06,0x2200,uint16_t(i),uint16_t(i==2?679:gkpen::descriptorLimit)};
            const IOReturn status=control(p,rDesc,rdBuf,rdN,1000);
            if(i==0) {
                __atomic_store_n(&rd0Len,rdN,__ATOMIC_RELEASE);
                if(status==kIOReturnSuccess)pressure.select(rdBuf,rdN);
            } else {
                __atomic_store_n(&rd2Len,rdN,__ATOMIC_RELEASE);
                if(status!=kIOReturnSuccess || rdN>rDesc.length)rdN=0;
                uint32_t curPage=0,curId=0;
                for(uint32_t off=0;off<rdN;) {
                    uint8_t b0=rdBuf[off];
                    uint32_t sz=(b0&3u)==3u?4u:(b0&3u);
                    if(b0==0xfe){if(off+2>=rdN)break; off+=3u+rdBuf[off+1]; continue;}
                    if(off+1u+sz>rdN)break;
                    uint32_t val=0;
                    for(uint32_t k=0;k<sz;++k) val|=uint32_t(rdBuf[off+1u+k])<<(8u*k);
                    uint8_t tag=b0&0xfcu;
                    if(tag==0x04) curPage=val;
                    else if(tag==0x84) curId=val;
                    else if(tag==0x80) {
                        if(curPage==0x0cu && curId && curId!=2u && curId!=7u && !consumerId)
                            consumerId=uint8_t(curId);
                    } else if(tag==0x08) {
                        if(curPage==0x0du && val==0x52u && curId) inputModeId=uint8_t(curId);
                        if(curPage==0x0du && val==0x57u && curId) switchId=uint8_t(curId);
                    }
                    off+=1u+sz;
                }
            }
            IOFree(rdBuf,1024);
        }
        // Exact R35 ordering: only set IDLE=0 at start (like IOUSBHostHIDDevice);
        // run CLEAR_FEATURE + SET_PROTOCOL + InputMode=3 + Switch=3 in delayedWake AFTER EP1 IN is live!
        if(superseded(aux,serial))return false;
        if(i==0) return step(2,{0x21,10,0,0,0});
        return step(8,{0x21,10,0,2,0});
    }
    void deliver(const uint8_t *b,unsigned n) {
        if(n==8 || (n==9 && b[0]==2)) {
            uint8_t r[WN8030_KEYBOARD_REPORT]={WN8030_KEYBOARD_ID};
            memcpy(r+1,b+n-8,8);
            if(hid->send(r,sizeof r)) {
                bump(keys);
                // A successful send alone cannot vouch for every slot.
                // Check the pinned six-key array before hiding the login OSK.
                if(keyReady || r[2] || ifaceRef->isInactive())return;
                bool pressed=false;
                for(unsigned k=3;k<sizeof r;++k) {
                    if(!r[k])continue;
                    if(r[k]<4 || r[k]>0xa4)return; // HID errors or outside descriptor
                    for(unsigned j=3;j<k;++j)if(r[j]==r[k])return;
                    if(r[k]<=0x65)pressed=true;
                }
                if(pressed)keyboardState(true);
            } else {
                keyboardState(false);
                // The device may stay silent after a lift. Retry only an
                // all-up once, never replay a press or republish readiness.
                for(unsigned k=1;k<sizeof r;++k)if(r[k])return;
                if(!get(stopping) && !hid->isInactive() && !ifaceRef->isInactive() &&
                   hid->send(r,sizeof r))bump(keys);
            }
            return;
        }
        // Same-board R35 GaokunUsbXhci.cpp:401-411. Some firmware
        // reports omit ID 7, or pack two successive 29-byte frames.
        if(n==30 && b[0]==7) { padFrame(b+1); return; }
        if(n==29 || n==58) {
            padFrame(b,n==58);
            // The first HID call can outlive the USB provider, even before
            // willTerminate. Leave the neutral release to coverGone().
            if(n==58 && !trackpad && !get(stopping) && !ifaceRef->isInactive())padFrame(b+29);
            return;
        }
        // 12d1:10b8 sends 2-byte LE Consumer Control usages without Report ID (e.g. 0x006f/0x0070 brightness,
        // 0x00e2/0x00e9/0x00ea audio, 0x0000 release), matching its ID-less 8-byte keyboard & 29-byte touchpad format.
        if(n!=2) {
            if(n<3 || n>5 || !consumerId || b[0]!=consumerId)return;
            ++b;
        }
        const uint16_t usage=uint16_t(b[0])|(uint16_t(b[1])<<8);
        if(usage>0x02ffu)return;
        const uint8_t c[WN8030_CONSUMER_REPORT]={WN8030_CONSUMER_ID,b[0],b[1]};
        // The last volume/brightness lift may be followed by silence. As
        // with keyboard UP, retry a rejected neutral report only once.
        if(hid->send(c,sizeof c) || (!usage && !get(stopping) && !hid->isInactive() &&
           !ifaceRef->isInactive() && hid->send(c,sizeof c)))bump(keys);
    }
    void padFrame(const uint8_t *b,bool paired=false) {
        bump(padFrames);
        uint64_t ns=0;
        absolutetime_to_nanoseconds(mach_absolute_time(),&ns);
        if(trackpad) {
            bool notified=false;
            const uint64_t ms=ns/1000000;
            if(paired) {
                // The second scan arrived now. Only trust a plausible gap
                // between records from this same USB transfer.
                const unsigned gap=gkpad::scanGapMs(b,b+29);
                trackpad->frame(b,gap<=WN8030_POINTER_GAP_MS && ms>gap ? ms-gap : ms,stopping,ifaceRef,notified);
                if(get(stopping) || ifaceRef->isInactive())return;
                bump(padFrames);
                b+=29;
            }
            trackpad->frame(b,ms,stopping,coverReleased?nullptr:ifaceRef,notified);
            return;
        }
        const uint32_t nowMs=uint32_t(ns/1000000);
        const bool paused=nowMs-lastPadMs>WN8030_POINTER_GAP_MS;
        lastPadMs=nowMs;

        const bool physClick=(b[28]&1u)!=0;
        uint8_t pad[WN8030_TOUCHPAD_REPORT]={WN8030_TOUCHPAD_ID,uint8_t(b[28]&1)};
        uint8_t offsets[WN8030_TOUCHPAD_FINGERS];
        unsigned count=0,ids=0;
        bool overflow=false;
        unsigned rawX0=0,rawY0=0;
        int32_t sumSX=0,sumSY=0;
        for(unsigned j=0;j<5;++j) {
            const uint8_t *f=b+j*5;
            if((f[0]&3)!=3)continue; // confidence and contact
            unsigned id=(f[0]>>2)&15;
            unsigned x=f[1]|unsigned(f[2])<<8, y=f[3]|unsigned(f[4])<<8;
            if(x>1480 || y>800 || (ids&(1u<<id)))continue;
            ids|=1u<<id;
            if(count==WN8030_TOUCHPAD_FINGERS) {overflow=true;continue;}
            offsets[count++]=uint8_t(j*5);
        }
        // Keep all five IDs for continuity even if the pointer has only
        // three slots. A gap and an entirely new set can hide a lost UP.
        // A surviving finger after a stall must not become a fresh tap.
        if(overflow)count=0;
        if(paused && count && !(ids&smMask))tapActive=false;
        // The pointer codec reanchors when the ID set changes. Start the
        // filter and fine scroll there too, or the survivor of a scroll
        // keeps moving the cursor after it stops.
        const bool same=!paused && ids==smMask;
        smMask=ids;
        if(!same)scrAccX=scrAccY=0;
        for(unsigned j=0;j<count;++j) {
            const uint8_t *f=b+offsets[j];
            const unsigned id=(f[0]>>2)&15;
            const unsigned x=gkpad::read16(f+1),y=gkpad::read16(f+3);
            if(!j) { rawX0=x; rawY0=y; }
            const int32_t tx=int32_t(x)<<4, ty=int32_t(y)<<4;
            if(!same) {
                smX[id]=tx; smY[id]=ty;
            } else {
                const int32_t dx=tx-smX[id], dy=ty-smY[id];
                const int32_t adx=dx<0?-dx:dx, ady=dy<0?-dy:dy;
                const int32_t dist=adx+ady;
                if(dist>=96) {
                    smX[id]+=(dx*3)>>2; smY[id]+=(dy*3)>>2; // Fast swipe: 0.75 (zero lag)
                } else if(dist>=32) {
                    smX[id]+=dx>>1; smY[id]+=dy>>1;         // Medium: 0.50 (silky)
                } else if(dist>=6) {
                    smX[id]+=(dx*3)>>3; smY[id]+=(dy*3)>>3; // Precision: 0.375 (kills +-1 jitter)
                }
            }
            uint32_t ox=uint32_t((uint64_t(smX[id]<0?0:smX[id])*3667ULL+11840ULL)/23680ULL);
            uint32_t oy=uint32_t((uint64_t(smY[id]<0?0:smY[id])*1796ULL+6400ULL)/12800ULL);
            if(ox>3667u)ox=3667u;
            if(oy>1796u)oy=1796u;
            // Huawei 12d1:10b8 Y grows downward (0=top..800=bottom), whereas wn8030_pointer_report_at
            // negates Y (expecting Xiaomi WN8030 upward Y). Flip once so cursor & scroll match native macOS.
            oy=1796u-oy;
            sumSX+=int32_t(ox); sumSY+=int32_t(oy);
            uint8_t *to=pad+2+6*j;
            to[0]=7; to[1]=uint8_t(id);
            put_le16(to+2,ox);
            put_le16(to+4,oy);
        }
        pad[sizeof(pad)-1]=uint8_t(count);

        // Tap-to-click state machine: 1-finger tap -> Left Click, 2-finger tap -> Right Click
        uint8_t tapBtn=0;
        // Overflow clears the pointer codec, but isn't a finger lift. Keep
        // an ineligible gesture latched while any contact survives.
        if(overflow || count>2u) {
            tapActive=true;
            tapMoved=true;
        } else if(count>0) {
            if(!tapActive) {
                tapActive=true; tapStartMs=nowMs; tapMaxFingers=count;
                tapStartX=rawX0; tapStartY=rawY0; tapMoved=false;
                // A contact may return on the physical button's UP scan.
                tapPhys=physClick || pointer.buttons;
            } else {
                if(count>tapMaxFingers && (nowMs-tapStartMs)<90u) tapMaxFingers=count;
                if(physClick) tapPhys=true;
                int32_t mx=int32_t(rawX0)-int32_t(tapStartX);
                int32_t my=int32_t(rawY0)-int32_t(tapStartY);
                if(mx<-22 || mx>22 || my<-22 || my>22) tapMoved=true;
            }
        } else if(tapActive) {
            tapActive=false;
            uint32_t dur=nowMs-tapStartMs;
            if(!tapMoved && !tapPhys && dur>=12u && dur<=220u && (tapMaxFingers==1u || tapMaxFingers==2u))
                tapBtn=uint8_t(tapMaxFingers==2u?2u:1u);
        }

        // Finer 2-finger scroll (20 counts/step instead of 48, exact same direction as wn8030_pointer_report_at)
        int32_t fineSx=0, fineSy=0;
        if(count>=2u) {
            int32_t ax=sumSX/int32_t(count), ay=sumSY/int32_t(count);
            if(same) {
                int32_t sdx=ax-scrPrevX, sdy=scrPrevY-ay;
                scrAccX+=sdx; scrAccY-=sdy;
                constexpr int32_t kUnit=20;
                fineSy=scrAccY/kUnit; if(fineSy>127)fineSy=127; if(fineSy<-127)fineSy=-127; scrAccY-=fineSy*kUnit;
                fineSx=scrAccX/kUnit; if(fineSx>127)fineSx=127; if(fineSx<-127)fineSx=-127; scrAccX-=fineSx*kUnit;
                // A wheel step can fit inside the raw tap movement slop.
                if(fineSx || fineSy)tapMoved=true;
            }
            scrPrevX=ax; scrPrevY=ay;
        }

        uint8_t out[WN8030_POINTER_REPORT]={};
        uint8_t previous=pointer.buttons;
        unsigned len=wn8030_pointer_report_at(&pointer,pad,nowMs,out);
        if(count>=2u) {
            // Replace coarse 48-count scroll with our 20-count fine scroll
            if(!len && (fineSx || fineSy)) {
                out[0]=WN8030_POINTER_ID; out[1]=pointer.buttons;
                len=WN8030_POINTER_REPORT;
            }
            if(len) {
                out[6]=uint8_t(int8_t(fineSy));
                out[7]=uint8_t(int8_t(fineSx));
                if(!out[2] && !out[3] && !out[4] && !out[5] && !out[6] && !out[7] && out[1]==previous) len=0;
            }
        }
        if(len && mouseLive(previous && !out[1])) {
            const bool sent=hid->send(out,len);
            if(sent || (previous && !out[1] && retryMouseUp())) {
                bump(pads);
                if(sent && (out[6] || out[7]))bump(scrolls);
                if(previous!=out[1])bump(buttonEdges);
            }
        }
        if(tapBtn && !pointer.buttons && mouseLive()) {
            uint8_t dn[WN8030_POINTER_REPORT]={WN8030_POINTER_ID,tapBtn};
            uint8_t up[WN8030_POINTER_REPORT]={WN8030_POINTER_ID,0};
            if(hid->send(dn,sizeof dn) && mouseLive(true) &&
               (hid->send(up,sizeof up) || retryMouseUp())) {
                bump(pads);
                bump(buttonEdges);
            }
        }
    }
    void allUp() {
        if(!hid)return;
        const uint8_t emptyKeys[WN8030_KEYBOARD_REPORT]={WN8030_KEYBOARD_ID};
        const uint8_t emptyConsumer[WN8030_CONSUMER_REPORT]={WN8030_CONSUMER_ID};
        const uint8_t emptyPointer[WN8030_POINTER_REPORT]={WN8030_POINTER_ID};
        // The old USB interface may be gone, but its HID child can still
        // accept a lift. Retry only neutral reports, at most once each.
        auto sendUp=[this](const uint8_t *report,unsigned n) {
            if(!hid->isInactive() && !hid->send(report,n) && !hid->isInactive())
                (void)hid->send(report,n);
        };
        sendUp(emptyKeys,sizeof emptyKeys);
        sendUp(emptyConsumer,sizeof emptyConsumer);
        if(trackpad) {
            const uint8_t released[29]={};
            if(!trackpad->isInactive())padFrame(released);
        } else sendUp(emptyPointer,sizeof emptyPointer);
    }
    // The USB interface can go inactive during DOWN while HID still needs its UP.
    bool mouseLive(bool release=false) {
        return !get(stopping) && !hid->isInactive() && (release || !ifaceRef->isInactive());
    }
    // The codec already consumed the edge and an idle pad may go silent.
    // Retry only UP once, without repeating relative motion or scroll.
    bool retryMouseUp() {
        const uint8_t up[WN8030_POINTER_REPORT]={WN8030_POINTER_ID};
        return mouseLive(true) && hid->send(up,sizeof up);
    }
    bool submitSlot(unsigned slot) {
        if(slot>=2u || __atomic_load_n(&stopping,__ATOMIC_ACQUIRE) || !pipe || !rxBuf[slot]) return false;
        rxComp[slot]={this, &GaokunCoverIf::onRxComplete, reinterpret_cast<void *>(uintptr_t(slot))};
        retain();
        if(!aux)__atomic_fetch_or(&readMask,1u<<slot,__ATOMIC_RELEASE);
        IOReturn rc=receiveAsync(pipe,rxBuf[slot],64,&rxComp[slot],0);
        if(rc!=kIOReturnSuccess) {
            if(!aux) {
                __atomic_fetch_and(&readMask,~(1u<<slot),__ATOMIC_RELEASE);
                __atomic_store_n(&pipeError,unsigned(rc),__ATOMIC_RELEASE);
                bump(errors);
            }
            release();
            return false;
        }
        // stopReads may have aborted the pipe before this submission landed.
        // The completion, including an abort, still owns the retain above.
        if(__atomic_load_n(&stopping,__ATOMIC_ACQUIRE)) {
            (void)cancelIn(pipe,0,kIOReturnAborted,nullptr);
            return false;
        }
        return true;
    }
    void pressureOffline() {
#if GK3_MAIN
        IOLockLock(bindingLock);
        if(gIf0Owner==this)disconnectPenLocked();
        IOLockUnlock(bindingLock);
#endif
        // The last reported sample may still be nonzero. Let IOHID clients
        // observe removal instead of fabricating a zero-pressure packet.
        if(stylus && !get(stopping) && !stylus->isInactive()) {
            bump(errors);
            // Report read loss before terminate() can reenter diagnostics.
            __atomic_store_n(&stylus->acceptedPackets,-1,__ATOMIC_RELAXED);
            stylus->terminate();
        }
    }
    void pressureComplete(unsigned slot,IOReturn status,uint32_t n) {
        if(status!=kIOReturnSuccess || n>gkpen::maxBytes || !rxBuf[slot]) {
            pressureOffline();
            return;
        }
        if(n) {
            __asm__ volatile("dmb oshld" ::: "memory");
            auto *pkt=static_cast<uint8_t *>(rxBuf[slot]->getBytesNoCopy());
            bump(rx0Pkts);
#if GK3_MAIN
            // Raw IF0 is useful even without a matching HID descriptor.
            // Publish once before frame() can retry, stop or replace us.
            IOLockLock(bindingLock);
            if(gIf0Owner==this && penOnline && !get(stopping) && (!stylus || !stylus->isInactive())) {
                if(n>=gkpen::minBytes && pkt[0]==gkpen::reportId)rawPressureSeen=true;
                gaokun_pen_report(pkt,n);
            }
            IOLockUnlock(bindingLock);
#endif
            // IF0 has one outstanding read. The HID buffer owns its copy
            // before resubmission, including the last zero-pressure sample.
            if(stylus && !stylus->isInactive())stylus->frame(pkt,n,stopping);
            bzero(pkt,gkpen::maxBytes);
        }
        // A child may terminate before this callback or re-enter us from
        // handleReport. Do not keep the interrupt pipe busy after removal.
        if(stylus && stylus->isInactive()){pressureOffline();return;}
        // A successful empty transfer carries no sample, but is not EOF.
        if(!submitSlot(slot))pressureOffline();
    }
    void releaseCover() {
        if(coverReleased)return;
        coverReleased=true;
        allUp();
        keyboardState(false);
    }
    void finishInputs() {
        if(aux) {
            if(stylus && !stylus->isInactive())stylus->terminate();
        } else {
            releaseCover();
            if(trackpad && !trackpad->isInactive())trackpad->terminate();
            if(hid && !hid->isInactive())hid->terminate();
        }
    }
    // USB can go inactive before willTerminate reaches us. The drainer
    // must withdraw readiness and lift held inputs now. Leave outstanding
    // reads to termination, or retire normally if this was the final one.
    bool coverGone() {
        if(!coverReleased && !ifaceRef->isInactive())return false;
        if(!get(readMask))retireInputs(true);
        else if(!coverReleased) {
            updateBinding(this,false,false);
            releaseCover();
        }
        return true;
    }
    void coverComplete(unsigned slot,IOReturn status,uint32_t n) {
        __atomic_fetch_and(&readMask,~(1u<<slot),__ATOMIC_ACQ_REL);
        if(status!=kIOReturnSuccess || n>64 || !rxBuf[slot]) {
            __atomic_store_n(&pipeError,unsigned(status?status:kIOReturnUnderrun),__ATOMIC_RELEASE);
            bump(errors);
            // A surviving read still carries real key and contact lifts.
            if(!get(readMask))retireInputs(true);
            else coverGone();
            return;
        }
        if(coverGone())return;
        uint8_t pkt[64];
        if(n) {
            __asm__ volatile("dmb oshld" ::: "memory");
            memcpy(pkt,rxBuf[slot]->getBytesNoCopy(),n);
            bzero(rxBuf[slot]->getBytesNoCopy(),64);
        }
        // Deliver a valid packet if the other slot can still receive its
        // matching UP. On complete read loss drop all held inputs.
        const bool armed=submitSlot(slot);
        if(__atomic_load_n(&stopping,__ATOMIC_ACQUIRE))return;
        if(!armed && !get(readMask)){retireInputs(true);return;}
        if(coverGone() || !n)return;
        bump(rxPkts);
        __atomic_store_n(&lastRxLen,n,__ATOMIC_RELEASE);
        deliver(pkt,n);
        if(!get(stopping))coverGone();
    }
    void receive(Received next) {
        // Only the drainer rearms slots. At most one completion per slot can
        // queue while it is in USB or HID. Its callback retain pins all buffers.
        IOLockLock(rxLock);
        if(get(stopping)){IOLockUnlock(rxLock);return;}
        if(draining) {
            if(pendingCount<2)pendingRx[pendingCount++]=next;
            else bump(errors);
            IOLockUnlock(rxLock);
            return;
        }
        draining=true;
        drainLocked(&next);
    }
    // start() may already own the drainer while submitting both IF2 reads.
    // In that case only process the queued callbacks, in arrival order.
    void drainLocked(const Received *first) {
        while(!get(stopping) && (first || pendingCount)) {
            const Received next=first?*first:pendingRx[0];
            if(first)first=nullptr;
            else if(--pendingCount)pendingRx[0]=pendingRx[1];
            IOLockUnlock(rxLock);
            if(aux)pressureComplete(next.slot,next.status,next.length);
            else coverComplete(next.slot,next.status,next.length);
            IOLockLock(rxLock);
        }
        pendingCount=0;
        // Phase 1 can reach the children before stop(). Keep ownership
        // through the last UP, even if the HID call itself reenters stop.
        if(!aux && get(stopping) && !finishOnDrain) {
            IOLockUnlock(rxLock);
            releaseCover();
            IOLockLock(rxLock);
        }
        draining=false;
        const bool finish=finishOnDrain;
        IOLockUnlock(rxLock);
        if(finish)finishInputs();
    }
    static void onRxComplete(void *owner,void *param,IOReturn status,uint32_t n) {
        auto *self=static_cast<GaokunCoverIf *>(owner);
        if(!self)return;
        self->receive({unsigned(reinterpret_cast<uintptr_t>(param))&1u,status,n});
        self->release();
    }
    static void delayedWake(void *ctx,wait_result_t) {
        auto *self=static_cast<GaokunCoverIf *>(ctx);
        thread_set_thread_name(current_thread(),"gaokun-cover-wake");
        IOSleep(1600);
        IOService *p=self->ifaceRef; // retained for the worker's entire lifetime
        auto live=[&](){return !get(self->stopping) && p && !p->isInactive() && ownsCover(self);};
        if(live()) {
            uint8_t st0[4]={}, st1[4]={}, pro[4]={};
            uint32_t n=0;
            // A device request may synchronously trigger stop or handover.
            auto wake=[&](Request &r,void *data)->IOReturn {
                n=0;
                return live()?control(p,r,data,n,1000):kIOReturnAborted;
            };
            Request rGetSt={0x80,0x00,0x0000,0x0000,2};
            Request rClrRw={0x00,0x01,0x0001,0x0000,0};
            Request rSetPr={0x21,0x0b,0x0001,0x0002,0};
            Request rGetPr={0xa1,0x03,0x0000,0x0002,1};
            Request rIdle0={0x21,0x0a,0x0000,0x0000,0};
            Request rIdle2={0x21,0x0a,0x0000,0x0002,0};
            uint8_t mode[2]={self->inputModeId,3}, sw[2]={self->switchId,3};
            uint8_t ledInit[2]={0x02,uint8_t(__atomic_load_n(&self->ledLast,__ATOMIC_ACQUIRE)?0x02u:0x00u)};
            Request rMode={0x21,0x09,uint16_t(0x0300u|self->inputModeId),0x0002,2};
            Request rSw  ={0x21,0x09,uint16_t(0x0300u|self->switchId),0x0002,2};
            Request rLed ={0x21,0x09,0x0202,0x0002,2};
            (void)wake(rGetSt,st0);
            IOReturn rcClr=wake(rClrRw,nullptr);
            if(!rcClr) __atomic_fetch_or(&configured,1u,__ATOMIC_RELEASE);
            (void)wake(rGetSt,st1);
            IOReturn rcPr=wake(rSetPr,nullptr);
            if(!rcPr) __atomic_fetch_or(&configured,4u,__ATOMIC_RELEASE);
            (void)wake(rGetPr,pro);
            if(live())IOSleep(250);
            if(auto *p0=copyAuxInterface(self)) {
                if(!p0->isInactive() && live() && ownsCover(self,p0)) {
                    n=0;
                    (void)control(p0,rIdle0,nullptr,n,1000);
                }
                p0->release();
            }
            if(!live()) {
                self->release();
                thread_terminate(current_thread());
                return;
            }
            (void)wake(rIdle2,nullptr);
            IOReturn rcM=wake(rMode,mode);
            if(!rcM) __atomic_fetch_or(&configured,16u,__ATOMIC_RELEASE);
            IOReturn rcS=wake(rSw,sw);
            if(!rcS) __atomic_fetch_or(&configured,32u,__ATOMIC_RELEASE);
            IOReturn rcLed=wake(rLed,ledInit);
            unsigned flags=1u|(rcClr?2u:0u)|(rcLed?4u:0u);
            unsigned info=(unsigned(st0[0])<<24)|(unsigned(st1[0])<<16)|(unsigned(pro[0])<<8)|flags;
            if(live())__atomic_store_n(&devStsInfo,info,__ATOMIC_RELEASE);
        }
        self->release();
        thread_terminate(current_thread());
    }
    static void ledWorker(void *ctx,wait_result_t) {
        auto *self=static_cast<GaokunCoverIf *>(ctx);
        thread_set_thread_name(current_thread(),"gaokun-cover-led");
        for(;;) {
            uint32_t w=__atomic_exchange_n(&self->ledWant,0u,__ATOMIC_ACQ_REL);
            if(!(w&2u)) {
                __atomic_store_n(&self->ledRunning,0u,__ATOMIC_RELEASE);
                if(!(__atomic_load_n(&self->ledWant,__ATOMIC_ACQUIRE)&2u)) break;
                if(__atomic_exchange_n(&self->ledRunning,1u,__ATOMIC_ACQ_REL)) break;
                continue;
            }
            IOService *p=__atomic_load_n(&self->ifaceRef,__ATOMIC_ACQUIRE);
            if(get(self->stopping) || !p || p->isInactive() || !ownsCover(self)) {
                __atomic_store_n(&self->ledRunning,0u,__ATOMIC_RELEASE);
                break;
            }
            uint8_t pkt[2]={0x02,uint8_t((w&1u)?0x02u:0x00u)};
            Request rLed={0x21,0x09,0x0202,0x0002,2};
            uint32_t n=0;
            if(!control(p,rLed,pkt,n,1000)) bump(ledWrites);
        }
        self->release();
        thread_terminate(current_thread());
    }
    static void onLedChange(void *ctx,uint8_t caps) {
        auto *self=static_cast<GaokunCoverIf *>(ctx);
        if(!self || get(self->stopping)) return;
        const uint32_t on=caps?1u:0u;
        __atomic_store_n(&self->ledLast,on,__ATOMIC_RELEASE);
        __atomic_store_n(&self->ledWant,2u|on,__ATOMIC_RELEASE);
        if(!__atomic_exchange_n(&self->ledRunning,1u,__ATOMIC_ACQ_REL)) {
            thread_t t=nullptr;
            self->retain();
            // CapsLock LED housekeeping: BASEPRI_UTILITY (20 -> TH_BUCKET_SHARE_UT -> E-core).
            if(kernel_thread_start_priority(ledWorker,self,kGaokunPriUtility,&t)==KERN_SUCCESS) thread_deallocate(t);
            else {
                __atomic_store_n(&self->ledRunning,0u,__ATOMIC_RELEASE);
                self->release();
            }
        }
    }
    void stopReads(bool exhausted=false) {
        if(!__atomic_exchange_n(&stopping,1u,__ATOMIC_ACQ_REL)) {
            updateBinding(this,aux,false);
            if(hid) __atomic_store_n(&hid->ledSink,nullptr,__ATOMIC_RELEASE);
            if(pipe && !exhausted) (void)cancelIn(pipe,0,kIOReturnAborted,nullptr);
        }
    }
    void closeInterface(IOService *p) {
        // Closing can itself schedule stop. Do not hold a lock across it.
        if(__atomic_exchange_n(&opened,false,__ATOMIC_ACQ_REL))p->close(this);
    }
    void retireInputs(bool exhausted=false) {
        // Only the IF2 drainer can prove the last read has completed. Avoid
        // aborting its own pipe from inside that final callback.
        stopReads(exhausted);
        // Replacement, a reentrant stop and the drainer may all meet here.
        // Claim the final releases once, never across a USB/HID call.
        IOLockLock(rxLock);
        const bool finish=!draining && !finishOnDrain;
        finishOnDrain=true;
        IOLockUnlock(rxLock);
        if(finish)finishInputs();
    }
    void activate(IOService *p,uint64_t serial,KeepBinding keep=nullptr) {
        // The provider can become inactive during child creation or submit,
        // before our willTerminate callback runs. Keep its predecessor.
        if(p->isInactive()){stopReads();return;}
        const unsigned ids=unsigned(inputModeId)|(unsigned(switchId)<<8);
        if(auto *old=static_cast<GaokunCoverIf *>(updateBinding(this,aux,true,p,ids,&stopping,serial,usbDeviceId,keep))) {
            old->retireInputs();
            old->release();
        }
        // A denied or superseded start must drop queued completions and
        // cancel any outstanding read before the initial drain.
        if(__atomic_load_n(&publishedStart[aux],__ATOMIC_ACQUIRE)!=serial)stopReads(keep!=nullptr);
    }
public:
    // Only the published IF0 owns this snapshot. Child lifetime spans the
    // binding, so a retired drainer can finish without updating its successor.
    static int pressureCountLocked(IOService *source) {
        auto *owner=static_cast<GaokunCoverIf *>(source);
        auto *pen=owner && !get(owner->stopping)?owner->stylus:nullptr;
        return pen && !pen->isInactive()?
            __atomic_load_n(&pen->acceptedPackets,__ATOMIC_RELAXED):-1;
    }
    static int acceptedPressure() {
        if(!__atomic_load_n(&ready,__ATOMIC_ACQUIRE))return -1;
        IOLockLock(bindingLock);
        const int count=pressureCountLocked(gIf0Owner);
        IOLockUnlock(bindingLock);
        return count;
    }
    IOService *probe(IOService *p,SInt32 *score) override {
        if(!isCover(p))return nullptr;
        __atomic_fetch_or(&seen,prop(p,"bInterfaceNumber",2)?4u:1u,__ATOMIC_RELEASE);
        return IOService::probe(p,score);
    }
    bool start(IOService *p) override {
        if(!isCover(p,&usbDeviceId))return false;
        const unsigned i=prop(p,"bInterfaceNumber",2)?2:0;
        // USB setup and child creation can finish out of order.
        static uint64_t issued=0;
        const uint64_t serial=__atomic_add_fetch(&issued,uint64_t(1),__ATOMIC_RELAXED);
        if(!IOService::start(p)||!(rxLock=IOLockAlloc())||!p->open(this))return false;
        __atomic_store_n(&opened,true,__ATOMIC_RELEASE);
        aux=i==0;
        (void)setIfIdle(p,0);
        gkpen::PressureDescriptor pressure{};
        if(!superseded(aux,serial) && configure(p,i,pressure,serial)) {
            // Child start can reenter stop() before make() returns a pointer.
            // Let the initial drainer publish or retire all children together.
            IOLockLock(rxLock);
            const bool arming=!get(stopping);
            if(arming)draining=true;
            IOLockUnlock(rxLock);
            if(!arming) {
                closeInterface(p);
                return false;
            }
            if(!i) {
                unsigned foundEp0=0;
                for(unsigned ep=0x81; !pipe && ep<=0x87; ++ep) {
                    pipe=copyInPipe(p,uint8_t(ep));
                    if(pipe) foundEp0=ep;
                }
                __atomic_store_n(&epIf0,foundEp0,__ATOMIC_RELEASE);
                if(pipe) {
                    (void)setPipeIdle(pipe,0);
                    rxBuf[0]=createIfBuf(p,kIODirectionIn,64);
                    if(!rxBuf[0]) rxBuf[0]=IOBufferMemoryDescriptor::withCapacity(64,kIODirectionIn);
                    if(rxBuf[0])stylus=GaokunStylus::make(this,pressure);
                }
                // Keep the initial drainer until publication. A synchronous
                // read error is already terminal, even if submit succeeded.
                if(p->isInactive() || superseded(aux,serial))stopReads(true);
                const bool armed=rxBuf[0] && submitSlot(0);
                IOLockLock(rxLock);
                const bool live=armed && (!pendingCount ||
                    (pendingRx[0].status==kIOReturnSuccess && pendingRx[0].length<=gkpen::maxBytes));
                IOLockUnlock(rxLock);
                // A dead read must not evict live pressure. Control-only
                // owners can still hand over to the new cover as before.
                const KeepBinding keepPressure=[](IOService *old){
#if GK3_MAIN
                    // A missing descriptor can still leave a real IF0 stream.
                    // A zero sample counts too, but a lost read must not pin it.
                    auto *owner=static_cast<GaokunCoverIf *>(old);
                    if(!owner->stylus && owner->rawPressureSeen && penOnline &&
                       !get(owner->stopping) && gIf0Ref && !gIf0Ref->isInactive())return true;
#endif
                    return pressureCountLocked(old)>=0;
                };
                if(!get(stopping))activate(p,serial,live?nullptr:keepPressure);
                if(rxBuf[0] && !armed)pressureOffline();
                IOLockLock(rxLock);
                drainLocked(nullptr);
                if(!get(stopping))return true;
                retireInputs();
                closeInterface(p);
                return false;
            }
            unsigned foundEp=0, emask=0;
            for(unsigned ep=0x81; ep<=0x8f; ++ep) {
                OSObject *cand=copyInPipe(p,uint8_t(ep));
                if(cand) {
                    emask|=(1u<<(ep&15u));
                    if(!pipe) { pipe=cand; foundEp=ep; }
                    else cand->release();
                }
            }
            __atomic_store_n(&epIf2,foundEp,__ATOMIC_RELEASE);
            __atomic_store_n(&ep2Mask,emask,__ATOMIC_RELEASE);
            if(pipe && !get(stopping))trackpad=GaokunTrackpad::make(this);
            if(pipe && !get(stopping))hid=GaokunBoardHid::make(this,true,trackpad!=nullptr);
            if(hid && !get(stopping)) {
                (void)setPipeIdle(pipe,0);
                for(unsigned s=0;s<2u;++s) {
                    rxBuf[s]=createIfBuf(p,kIODirectionIn,64);
                    if(!rxBuf[s]) rxBuf[s]=gaokun_cover_rx_buffer();
                }
                p->retain();
                ifaceRef=p; // immutable until free(), including during a worker stop
                __atomic_store_n(&hid->ledCtx,this,__ATOMIC_RELEASE);
                __atomic_store_n(&hid->ledSink,&GaokunCoverIf::onLedChange,__ATOMIC_RELEASE);
                if(get(stopping))__atomic_store_n(&hid->ledSink,nullptr,__ATOMIC_RELEASE);
                // A fast slot 0 failure must not unbind slot 1 before it
                // has even been submitted. Queue both during initial arming.
                for(unsigned s=0;s<2u && !superseded(aux,serial);++s)
                    (void)submitSlot(s);
                // A successful submit can already have completed with an
                // error. Do not displace a working owner with two dead reads.
                IOLockLock(rxLock);
                unsigned live=get(readMask);
                for(unsigned k=0;k<pendingCount;++k) {
                    const auto &r=pendingRx[k];
                    if(r.status!=kIOReturnSuccess || r.length>64)live&=~(1u<<r.slot);
                }
                IOLockUnlock(rxLock);
                // A queued key and two accepted reads cannot make a
                // terminated keyboard a usable replacement.
                if(live && hid->isInactive())stopReads();
                else if(live)activate(p,serial);
                IOLockLock(rxLock);
                drainLocked(nullptr);
                if(!get(stopping) && ownsCover(this)) {
                    thread_t waker=nullptr;
                    retain();
                    // Delayed wake housekeeping: BASEPRI_UTILITY (20 -> TH_BUCKET_SHARE_UT -> E-core).
                    if(kernel_thread_start_priority(delayedWake,this,kGaokunPriUtility,&waker)==KERN_SUCCESS) thread_deallocate(waker);
                    else release();
                    return true;
                }
                retireInputs(!get(readMask));
            } else {
                retireInputs(true);
                IOLockLock(rxLock);
                drainLocked(nullptr);
            }
        }
        if(!superseded(aux,serial))bump(errors);
        closeInterface(p);
        return false;
    }
    bool willTerminate(IOService *p,IOOptionBits opts) override {
        stopReads();
        if(!aux && rxLock) {
            IOLockLock(rxLock);
            if(!draining && !finishOnDrain) {
                draining=true;
                drainLocked(nullptr);
            } else IOLockUnlock(rxLock);
        }
        return IOService::willTerminate(p,opts);
    }
    bool didTerminate(IOService *p,IOOptionBits opts,bool *defer) override {
        // willTerminate has withdrawn the binding and cancelled reads.
        // XNU can wait for close before scheduling stop on provider removal.
        // Outstanding completions still own their retains until they drain.
        closeInterface(p);
        return IOService::didTerminate(p,opts,defer);
    }
    void stop(IOService *p) override {
        retireInputs();
        closeInterface(p);
        IOService::stop(p);
    }
    void free() override {
        if(rxLock)IOLockFree(rxLock);
        OSSafeReleaseNULL(ifaceRef);
        OSSafeReleaseNULL(hid);
        OSSafeReleaseNULL(trackpad);
        OSSafeReleaseNULL(stylus);
        OSSafeReleaseNULL(rxBuf[0]);
        OSSafeReleaseNULL(rxBuf[1]);
        OSSafeReleaseNULL(pipe);
        IOService::free();
    }
};
OSDefineMetaClassAndStructors(GaokunCoverIf,IOService)

extern "C" bool gaokun_button_hid() {
    auto *dev=GaokunBoardHid::make(IOService::getPlatform(),false);
    if(dev)native_buttons_set_sink(&GaokunBoardHid::buttons,dev);
    return dev!=nullptr; // pinned for lifetime of the button poller
}
extern "C" gkhid::Registration gaokun_input_init() {
    using gkhid::Registration;
    (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
    auto *key=OSSymbol::withCString("IOHIDDevice");
    auto *meta=key?OSMetaClass::getMetaClassWithName(key):nullptr;
    OSSafeReleaseNULL(key);
    if(!meta)return Registration::Pending;
    if(meta->getClassSize()!=sizeof(IOHIDDevice))return Registration::Failed;
    if(!bindingLock)bindingLock=IOLockAlloc();
    if(!bindingLock)return Registration::Pending;
    void *token=OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if(!token)return Registration::Pending;
    initBoardHid();
    // The constructors have run. A failed postModLoad must be terminal.
    if(OSMetaClass::postModLoad(token))return Registration::Failed;
    __atomic_store_n(&ready,1u,__ATOMIC_RELEASE);
    return Registration::Ready;
}
extern "C" bool gaokun_cover_bind() {
    if(!__atomic_load_n(&ready,__ATOMIC_ACQUIRE))return false;
    __atomic_store_n(&trackpadProduct,prepareTrackpad(),__ATOMIC_RELEASE);
    auto *arr=OSArray::withCapacity(2);
    if(!arr)return false;
    auto addIf=[&](unsigned ifNum){
        auto *p=OSDictionary::withCapacity(7);
        auto str=[&](const char *key,const char *val){
            auto *v=OSString::withCString(val);
            bool ok=v && p->setObject(key,v);
            OSSafeReleaseNULL(v); return ok;
        };
        auto num=[&](const char *key,unsigned val){
            auto *v=OSNumber::withNumber(val,32);
            bool ok=v && p->setObject(key,v);
            OSSafeReleaseNULL(v); return ok;
        };
        bool ok=p && str("IOClass","GaokunCoverIf") && str("IOProviderClass","IOUSBHostInterface") &&
            num("idVendor",0x12d1) && num("idProduct",0x10b8) &&
            num("bConfigurationValue",1) && num("bInterfaceNumber",ifNum) &&
            num("IOProbeScore",1000000) && arr->setObject(p);
        OSSafeReleaseNULL(p);
        return ok;
    };
    bool ok=addIf(0) && addIf(2) && gIOCatalogue->addDrivers(arr,false);
    OSSafeReleaseNULL(arr);
    if(ok)bump(regs);
    return ok;
}
extern "C" void gaokun_hid_stats(char *s,size_t n) {
    const auto ok=GaokunCoverIf::acceptedPressure();
    const unsigned r=get(regs),i=get(bound),k=get(keys),p=get(pads);
    const unsigned e=get(errors),b=get(blocked),t=get(buttonEvents);
    const int len=snprintf(s,n,"HID reg=%u ifs=%u kb=%u pad=%u err=%u blocked=%u btn=%u if0_ok=%d",
                           r,i,k,p,e,b,t,ok);
    // The session row is 96 bytes. Preserve all seven counters in the same order.
    if(len>=0 && size_t(len)>=n)
        snprintf(s,n,"HID if0_ok=%d hex=%x/%x/%x/%x/%x/%x/%x",ok,r,i,k,p,e,b,t);
}
extern "C" int gaokun_if0_accepted(void) {
    return GaokunCoverIf::acceptedPressure();
}

extern "C" void gaokun_cover_input_stats(char *s,size_t n) {
    const unsigned ids=get(lastCoverIds);
    snprintf(s,n,"PAD seen=%u cfg=%u rx=%u/%u epm=%x id=%x/%x st=%x pipe=%x",
        get(seen),get(configured),get(rxPkts),get(rx0Pkts),get(ep2Mask),ids&255u,ids>>8,get(devStsInfo),get(pipeError));
}

extern "C" void gaokun_trackpad_stats(char *s,size_t n) {
    snprintf(s,n,"MT pid=%x get=%u set=%u fail=%u down=%u up=%u peak=%u click=%u",
             get(trackpadProduct),get(mtGets),get(mtSets),get(mtFailed),
             get(mtDown),get(mtUp),get(mtPeak),get(mtClicks));
}
