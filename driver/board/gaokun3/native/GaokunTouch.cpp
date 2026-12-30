// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gaokun3 HX83121A. Transport comes from the pinned GaokunR3Support driver.
// One kernel thread owns the SPI or I2C transfers, contact accumulator and HID sink.
#include "GaokunBootArgs.h"
#include "GaokunThreadPrio.h"
#include "OriginalHidDeviceABI.h"
#include "GaokunTouchPointer.h"
#include "GaokunTouchReset.h"
#include "GaokunTouchStats.h"
#include "GaokunLidStandby.h"
#include "../display/GaokunPanelMode.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/c++/OSKext.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include "GaokunGeni.inc"
#if GK3_NATIVE_TOUCH
#include "GaokunDigitizer.h"
#endif
#if GK3_SPI || GK3_MAIN
#include "Himax/GaokunTouchPitchPalm.h"
#endif
#if GK3_SPI
#include "Himax/GaokunGeniFrame.h"
#include "Himax/GaokunSpi.h"
#include "Himax/GaokunSpiRetry.h"
#include "Himax/GaokunHimaxFilter.h"
#endif

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
kern_return_t OSKextLoadKextWithIdentifier(const char *);
void gaokun_touch_init_class(void) __asm__("__GLOBAL__sub_I_GaokunTouch.cpp");
void gaokun_touch_start(void);
void gaokun_input_activity(void);
#if GK3_MAIN
uint32_t gaokun_ec_is_lid_closed(void);
uint32_t gaokun_ec_lid_recheck_ms(void);
#endif
}
GaokunTouchStats gTouch{};
#if GK3_SPI && GK3_MAIN
// Only the SPI worker sees the clock values. Readers sample independent
// cumulative counters, with no registry writes on the active path.
static struct TouchTiming {
    uint32_t idle, idleGuard, skipped, gap[4], wake[4];
    uint64_t last, first;
    bool cold;
    void reset() { last=first=0; cold=false; }
    static void record(uint32_t (&bins)[4],uint64_t from,uint64_t to) {
        if(to<=from)return;
        uint64_t ns=0;
        absolutetime_to_nanoseconds(to-from,&ns);
        // 1.5 periods at 120 Hz, 1.5 and 3 periods at 60 Hz.
        GaokunTouchStats::bump(bins[ns<12500000?0:ns<25000000?1:ns<50000000?2:3]);
    }
    void busyScan(bool active) {
        if(cold) {first=gTouch.scanStart; cold=false;}
        if(!active)return; // First debounce scan, still no routed tip.
        if(last)record(gap,last,gTouch.scanStart);
        last=gTouch.scanStart;
        if(first) {record(wake,first,mach_absolute_time()); first=0;}
    }
} timing{};

extern "C" int gaokun_touch_read(char *,size_t);
extern "C" int gaokun_if0_accepted(void);
extern "C" int gaokun_touch_read(char *text,size_t capacity) {
    const auto get=GaokunTouchStats::get;
    if(!text || !capacity || !get(gTouch.ready) || get(gTouch.bus)!=3)return 0;
    const int n=snprintf(text,capacity,
        "read_us=%u scans=%u io_errors=%u hid_errors=%u reports=%u dupes=%u bad=%u guards=%u"
        " idle=%u idle_guards=%u skips=%u gap0=%u gap1=%u gap2=%u gap3=%u"
        " wake0=%u wake1=%u wake2=%u wake3=%u if0_ok=%d",
        get(gTouch.rawUs),get(gTouch.rawOk),get(gTouch.ioErrors),get(gTouch.hidErrors),
        get(gTouch.reports),get(gTouch.dupes),get(gTouch.checksum),get(gTouch.guardReads),
        get(timing.idle),get(timing.idleGuard),get(timing.skipped),
        get(timing.gap[0]),get(timing.gap[1]),get(timing.gap[2]),get(timing.gap[3]),
        get(timing.wake[0]),get(timing.wake[1]),get(timing.wake[2]),get(timing.wake[3]),
        gaokun_if0_accepted());
    return n>0 && size_t(n)<capacity?n+1:0;
}
#endif
#if GK3_MAIN
#include "GaokunPen.inc"
#endif
class GaokunTouch : public IOHIDDevice {
    OSDeclareDefaultStructors(GaokunTouch)
#if GK3_NATIVE_TOUCH
    gaokun::Digitizer digitizer{};
    bool native=false;
#endif
    gaokun::TouchPointer pointer;
    IONotifier *notification=nullptr;
    IOBufferMemoryDescriptor *reportBuf=nullptr;
    uint8_t last=0;
    static bool published(void *target,void *,IOService *event,IONotifier *) {
        auto *self=static_cast<GaokunTouch *>(target);
        for (auto *p=event->getProvider();p;p=p->getProvider()) {
            if (p!=self) continue;
#if GK3_NATIVE_TOUCH
            if(self->native) {
                if(auto *uuid=OSDynamicCast(OSString,self->getProperty("displayUUID"))) {
                    event->setProperty("Built-In",true);
                    event->setProperty("DisplayIntegrated",true);
                    GaokunTouchStats::set(gTouch.bound,event->setProperty("displayUUID",uuid)?1u:0u);
                }
            }
#endif
            GaokunTouchStats::set(gTouch.matched,1);
            unsigned verboseTouch=0;
            if (PE_parse_boot_argn("gaokun-verbose",&verboseTouch,sizeof(verboseTouch)) && verboseTouch==1)
                IOLog("GK3Touch: event service attached\n");
            break;
        }
        return true;
    }
    bool send(const uint8_t *bytes,unsigned n) {
        IOReturn rc=kIOReturnNoMemory;
        if (reportBuf && n<=reportBuf->getCapacity()) {
            memcpy(reportBuf->getBytesNoCopy(),bytes,n);
            reportBuf->setLength(n);
            rc=handleReport(reportBuf,kIOHIDReportTypeInput,0);
        } else {
            auto *buf=IOBufferMemoryDescriptor::withBytes(bytes,n,kIODirectionNone);
            rc=buf?handleReport(buf,kIOHIDReportTypeInput,0):kIOReturnNoMemory;
            OSSafeReleaseNULL(buf);
        }
        if (rc!=kIOReturnSuccess) {
            GaokunTouchStats::set(gTouch.lastError,uint32_t(rc));
            GaokunTouchStats::bump(gTouch.hidErrors);
            return false;
        }
#if GK3_NATIVE_TOUCH
        if(native) { GaokunTouchStats::bump(gTouch.reports); return true; }
#endif
        if ((bytes[0]&1) && !(last&1)) GaokunTouchStats::bump(gTouch.down);
        if (!(bytes[0]&1) && (last&1)) GaokunTouchStats::bump(gTouch.up);
        last=bytes[0];
        GaokunTouchStats::bump(gTouch.reports);
        return true;
    }
#if GK3_SPI && GK3_MAIN
    struct SpiField {
        const char *key;
        uint32_t GaokunTouchStats::*counter;
    };
    static constexpr SpiField spiFields[]={
        {"GaokunTouchSpiHz",&GaokunTouchStats::spiHz},
        {"GaokunTouchSpiClkMode",&GaokunTouchStats::spiClkMode},
        {"GaokunTouchSpiSclkHz",&GaokunTouchStats::spiSclkHz},
        {"GaokunTouchSpiClkCfg",&GaokunTouchStats::spiClkCfg},
        {"GaokunTouchReadUs",&GaokunTouchStats::rawUs},
        {"GaokunTouchScans",&GaokunTouchStats::rawOk},
        {"GaokunTouchBad",&GaokunTouchStats::checksum},
        {"GaokunTouchNoHeader",&GaokunTouchStats::missingHeader},
        {"GaokunTouchNoHdrZero",&GaokunTouchStats::noHdrZero},
        {"GaokunTouchNoHdrOnes",&GaokunTouchStats::noHdrOnes},
        {"GaokunTouchNoHdrShift",&GaokunTouchStats::noHdrShifted},
        {"GaokunTouchNoHdrOther",&GaokunTouchStats::noHdrOther},
        {"GaokunTouchLastBadHdr",&GaokunTouchStats::lastBadHdr},
        {"GaokunTouchLastShiftOff",&GaokunTouchStats::lastShiftOff},
        {"GaokunTouchTorn",&GaokunTouchStats::torn},
        {"GaokunTouchAligned",&GaokunTouchStats::realigned},
        {"GaokunTouchLow",&GaokunTouchStats::low},
        {"GaokunTouchGuardReads",&GaokunTouchStats::guardReads},
        {"GaokunTouchDupes",&GaokunTouchStats::dupes},
        {"GaokunTouchPalms",&GaokunTouchStats::palms},
        {"GaokunTouchIrqLatch",&GaokunTouchStats::irqLatch},
        {"GaokunTouchFilterHz",&GaokunTouchStats::filterHz},
        {"GaokunTouchTimedScans",&GaokunTouchStats::timedScans},
        {"GaokunTouchRecoveries",&GaokunTouchStats::recoveries},
        {"GaokunTouchOfflineRecoveries",&GaokunTouchStats::offlineRecoveries},
        {"GaokunTouchPrio",&GaokunTouchStats::prio},
        {"GaokunTouchIdleEnabled",&GaokunTouchStats::idleEnabled},
        {"GaokunTouchIdleMisses",&GaokunTouchStats::idleMisses},
        {"GaokunTouchIdleFallbacks",&GaokunTouchStats::idleFallbacks},
        {"GaokunTouchIdleState",&GaokunTouchStats::idleState},
        {"GaokunTouchIdleCmds",&GaokunTouchStats::idleCmds},
        {"GaokunTouchIdleFrames",&GaokunTouchStats::idleFrames},
        {"GaokunTouchIdleCmdErrors",&GaokunTouchStats::idleCmdErrors},
        {"GaokunTouchIrqMode",&GaokunTouchStats::irqMode},
        {"GaokunTouchIrqFired",&GaokunTouchStats::irqFired},
        {"GaokunTouchIrqSpurious",&GaokunTouchStats::irqSpurious},
        {"GaokunTouchIrqStorm",&GaokunTouchStats::irqStorm},
        {"GaokunTouchIrqForeignPin",&GaokunTouchStats::irqForeignPin},
        {"GaokunTouchIdleExitCmds",&GaokunTouchStats::idleExitCmds},
        {"GaokunTouchResetDrained",&GaokunTouchStats::resetDrained},
        {"GaokunTouchStylusNoiseHits",&GaokunTouchStats::stylusNoiseHits},
        {"GaokunTouchStylusNoisePeak",&GaokunTouchStats::stylusNoisePeak},
        {"GaokunTouchScanFreq",&GaokunTouchStats::scanFreq},
        {"GaokunTouchChargerNoise",&GaokunTouchStats::chargerNoiseFrames},
        {"GaokunTouchNoisePeak",&GaokunTouchStats::noisePeak},
        {"GaokunTouchFhopEnabled",&GaokunTouchStats::fhopEnabled},
        {"GaokunTouchFhopCmds",&GaokunTouchStats::fhopCmds},
        {"GaokunTouchFhopAcks",&GaokunTouchStats::fhopAcks},
        {"GaokunTouchFhopErrors",&GaokunTouchStats::fhopErrors},
        {"GaokunTouchIOErrors",&GaokunTouchStats::ioErrors},
        {"GaokunTouchHIDErrors",&GaokunTouchStats::hidErrors},
        {"GaokunTouchReports",&GaokunTouchStats::reports},
        {"GaokunTouchMatched",&GaokunTouchStats::matched},
        {"GaokunTouchBound",&GaokunTouchStats::bound},
        {"GaokunTouchDrags",&GaokunTouchStats::drags},
        {"GaokunTouchPeak",&GaokunTouchStats::peak},
        {"GaokunTouchDown",&GaokunTouchStats::down},
        {"GaokunTouchUp",&GaokunTouchStats::up},
        {"GaokunTouchCancel",&GaokunTouchStats::cancel},
        {"GaokunTouchPalmFullRej",&GaokunTouchStats::palmFullRej},
        {"GaokunTouchPalmFanRej",&GaokunTouchStats::palmFanRej},
    };
    static constexpr unsigned spiFieldCount=sizeof(spiFields)/sizeof(spiFields[0]);
    enum : unsigned { Transport=spiFieldCount, Chunked, PanelPitch, SpiSlots };
    static_assert(SpiSlots<=64);
    uint32_t spiSent[SpiSlots]{};
    uint64_t spiValid=0;
#endif
public:
#if GK3_SPI && GK3_MAIN
    // One worker owns the bus. Expose counters for live SSH checks, never coordinates.
    bool routedTip() const {
        if(!native)return (last&1)!=0 && !pointer.waitingForLift();
        return !digitizer.router.blocked && !digitizer.recovering &&
            !digitizer.delivery.retry && !pianotouch::nativeIdle(digitizer.router);
    }
    void reportSpi(bool periodic=false) {
        const auto get=GaokunTouchStats::get;
        // Only a periodic report may reuse a successful write. Cache the
        // source values for string and boolean properties as well as counters.
        // Publish every field on start, resync and fallback, including zeros.
        if(!periodic)spiValid=0;
        auto publish=[&](unsigned i,uint32_t value,auto write) {
            const uint64_t bit=1ULL<<i;
            if((spiValid&bit) && spiSent[i]==value)return;
            if(write()) {
                spiSent[i]=value;
                spiValid|=bit;
            } else spiValid&=~bit;
        };
        const unsigned bus=get(gTouch.bus);
        publish(Transport,bus,[&] {
            return setProperty("GaokunTouchTransport",bus==3?"GENI-SPI":bus==2?"GPIO-SPI":bus==1?"I2C":"offline");
        });
        const bool chunked=gaokun::geniTrunks();
        publish(Chunked,chunked,[&] {return setProperty("GaokunTouchChunked",chunked);});
        const uint32_t pitch=get(gTouch.panelPitch);
        publish(PanelPitch,pitch,[&] {
            return setProperty("GaokunTouchPanelPitch",gaokun::touch_opt::panelPitchName(
                static_cast<gaokun::touch_opt::PanelPitchKind>(pitch)));
        });
        bool timed=false;
        for(unsigned i=0;i<spiFieldCount;++i) {
            const auto &field=spiFields[i];
            // Preserve the original single gate across both timing setters.
            if(field.counter==&GaokunTouchStats::filterHz) {
                timed=get(gTouch.timedScans)!=0;
                if(!timed)continue;
            } else if(field.counter==&GaokunTouchStats::timedScans && !timed)continue;
            const uint32_t value=get(gTouch.*field.counter);
            publish(i,value,[&] {return setProperty(field.key,value,32);});
        }
    }
#endif
    OSString *newTransportString() const override {
#if GK3_NATIVE_TOUCH
        if(native)return OSString::withCString(gTouch.bus>=2?"SPI":"I2C");
#endif
        return OSString::withCString("Virtual");
    }
    OSString *newProductString() const override {
#if GK3_NATIVE_TOUCH
        if(native)return OSString::withCString("Gaokun3 HX83121A Touch Screen");
#endif
        return OSString::withCString("Gaokun3 Touch Pointer"); }
    OSNumber *newVendorIDNumber() const override { return OSNumber::withNumber(0x4858,32); }
    OSNumber *newProductIDNumber() const override {
#if GK3_NATIVE_TOUCH
        if(native)return OSNumber::withNumber(0x121b,32);
#endif
        return OSNumber::withNumber(0x121a,32); }
    OSNumber *newLocationIDNumber() const override { return OSNumber::withNumber(0x4004f,32); }
    OSNumber *newPrimaryUsagePageNumber() const override {
#if GK3_NATIVE_TOUCH
        if(native)return OSNumber::withNumber(pianotouch::kPageDigitizer,32);
#endif
        return OSNumber::withNumber(1,32); }
    OSNumber *newPrimaryUsageNumber() const override {
#if GK3_NATIVE_TOUCH
        if(native)return OSNumber::withNumber(pianotouch::kUsageTouchScreen,32);
#endif
        return OSNumber::withNumber(2,32); }
    IOReturn newReportDescriptor(IOMemoryDescriptor **out) const override {
        if (!out) return kIOReturnBadArgument;
#if GK3_NATIVE_TOUCH
        if(native) {
            const auto &hid=pianotouch::kScreenDescriptor;
            *out=IOBufferMemoryDescriptor::withBytes(hid.bytes,hid.length,kIODirectionNone);
            return *out?kIOReturnSuccess:kIOReturnNoMemory;
        }
#endif
        const auto &mouse=pianotouch::kTouchDescriptorDefault;
        *out=IOBufferMemoryDescriptor::withBytes(mouse.bytes,mouse.length,kIODirectionNone);
        return *out?kIOReturnSuccess:kIOReturnNoMemory;
    }
    bool start(IOService *provider) override {
        bool pointerRecovery=false;
#if GK3_MAIN && GK3_SPI && GK3_NATIVE_TOUCH
        pointerRecovery=gaokun::bootarg::pointerRecovery();
#endif
        pointer.configure(true,pointerRecovery);
#if GK3_NATIVE_TOUCH
        unsigned enabled=1;
#if GK3_MAIN
        enabled=0;
        GK_BOOT_ARG("gaokun-digitizer",&enabled,sizeof(enabled));
#endif
        // The display may publish its UUID just after IOHIDResource. Give
        // it a bounded startup window before choosing the descriptor. Never
        // delay explicit pointer recovery, or switch a live collection.
        GaokunTouchStats::set(gTouch.matched,0);
        GaokunTouchStats::set(gTouch.bound,0);
        native=false;
        if(enabled==1 && !pointerRecovery) {
            for(unsigned attempt=0;attempt<=20;++attempt) {
                if(attempt) IOSleep(50);
                if(gaokun::bindPanel(this)) { native=true; break; }
            }
        }
        setProperty("GaokunTouchPointer",native ? 0U : 1U,32);
        setProperty("GaokunTouchRecovery",pointerRecovery ? 1U : 0U,32);
        if(native) {
            setProperty("DisplayIntegrated",true);
            setProperty("DigitizerCollectionDispatch",true);
        }
        IOLog("GK3Touch: bus=%u native=%u display-bound=%u\n",gTouch.bus,unsigned(native),unsigned(native));
#endif
        setProperty("Built-In",true);
        setProperty("HIDDefaultBehavior",true);
        if (auto *match=IOService::serviceMatching("IOHIDEventService")) {
            notification=IOService::addMatchingNotification(gIOFirstPublishNotification,match,published,this,nullptr);
            match->release();
        }
        if (!reportBuf) reportBuf=IOBufferMemoryDescriptor::withCapacity(64,kIODirectionNone);
        if (!IOHIDDevice::start(provider)) {
            if (notification) {notification->remove(); notification=nullptr;}
            return false;
        }
        GaokunTouchStats::set(gTouch.ready,1);
        return true;
    }
    void stop(IOService *provider) override {
        GaokunTouchStats::set(gTouch.ready,0);
#if GK3_SPI && GK3_MAIN
        gaokun::wakeSpiWaiter();
#endif
        if (notification) {notification->remove(); notification=nullptr;}
        IOHIDDevice::stop(provider);
    }
    void free() override {
        // The worker holds a device reference through handleReport(). stop()
        // can run while it is still using the reusable report descriptor.
        OSSafeReleaseNULL(reportBuf);
        IOHIDDevice::free();
    }
    // A rejected final UP (including PianoTouch's immediate retry) can
    // outlive the last input frame. Drain it on existing worker wakeups.
    bool flushRelease() {
#if GK3_NATIVE_TOUCH
        if(native) {
            return digitizer.delivery.flush([this](const uint8_t *b){
                return send(b,pianotouch::kScreenReportBytes);
            });
        }
#endif
        return pointer.flushRelease([this](const uint8_t *b,unsigned len){return send(b,len);});
    }
#if GK3_NATIVE_TOUCH
    void direct(const pianotouch::NativeContact *c,unsigned count,bool cancel,bool refresh=false) {
        // Digitizer normally refreshes on the eighth stationary sample. On a
        // pen policy transition publish surviving tips once, even if unmoved.
        if(refresh)digitizer.stationary=7;
        // Notify before HID dispatch, once per routed input frame. Palms
        // still reach the router for cancellation without renewing boosts.
        bool notify=!cancel;
        digitizer.update(c,count,cancel,[this,&notify](const uint8_t *b,unsigned len){
            if(notify && digitizer.output.count && !digitizer.router.blocked) {
                notify=false;
                gaokun_input_activity();
            }
            return send(b,len);
        });
    }
    bool isNative()const {return native;}
    bool keepHeldTip(int id)const {
        // Preserve the palm block until a genuinely empty scan. It cannot
        // emit tips. A delivery failure, however, has scheduled a union UP.
        if(digitizer.router.blocked)return true;
        if(digitizer.recovering || digitizer.delivery.retry)return false;
        for(const auto &slot:digitizer.router.slot)
            if(slot.state==pianotouch::NativeSlotState::touching && slot.track==id)return true;
        return false;
    }
#endif
    void frame(unsigned count,const int *ids,const int *xs,const int *ys,bool cancel,
               unsigned palms=0,const uint64_t *scanStart=nullptr) {
#if GK3_NATIVE_TOUCH
        if(native) {
            pianotouch::NativeContact c[pianotouch::kScreenSlots]{};
            if(count>pianotouch::kScreenSlots)cancel=true;
            for(unsigned i=0;i<count && !cancel;++i) {
                if(ids[i]<0 || ids[i]>=255){cancel=true;break;}
                const int x=gaokun::project(unsigned(xs[i]),30479,2560);
                const int y=gaokun::project(unsigned(ys[i]),20319,1600);
                c[i]={uint8_t(ids[i]+1),false,x,y,x,y};
            }
            direct(c,count,cancel);
            return;
        }
#endif
        uint64_t ns=0;
        // Checked SPI frames belong to the start of the read. A slow
        // transfer or a blocked retry of the previous UP can delay dispatch.
        // A zero tick is valid. Read the worker-owned timestamp here,
        // leaving I2C and synthetic cancellations on the dispatch clock.
        absolutetime_to_nanoseconds(scanStart ? *scanStart : mach_absolute_time(),&ns);
        if (!cancel && !pointer.waitingForLift() && (count || (last && !palms))) gaokun_input_activity();
        pointer.frame(count,ids,xs,ys,ns/1000000,cancel,
            [this](const uint8_t *b,unsigned len) {return send(b,len);},palms);
    }
#if GK3_MAIN && GK3_NATIVE_TOUCH
    bool routeHeld(int id,bool &palm)const {
        return isNative() ? keepHeldTip(id) : pointer.routeHeld(id,palm);
    }
#endif
};
OSDefineMetaClassAndStructors(GaokunTouch,IOHIDDevice)

namespace {
GaokunTouch *publishHid() {
    int load=OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
    auto *sym=OSSymbol::withCString("IOHIDDevice");
    auto *meta=sym?OSMetaClass::getMetaClassWithName(sym):nullptr;
    OSSafeReleaseNULL(sym);
    if (!meta || meta->getClassSize()!=sizeof(IOHIDDevice)) {
        IOLog("GK3Touch: IOHIDDevice unavailable load=%x\n",load);
        return nullptr;
    }
    (void)OSKext::loadKextWithIdentifier("com.apple.iokit.IOHIDEventDriver",true,false,
                                         kOSKextExcludeNone,kOSKextExcludeNone,nullptr);
    auto *query=IOService::serviceMatching("IOHIDResource");
    auto *provider=query?IOService::waitForMatchingService(query,5000000000ULL):nullptr;
    OSSafeReleaseNULL(query);
    if (!provider) return nullptr;
    auto *h=OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    GaokunTouch *touch=nullptr;
    if (h) {
        gaokun_touch_init_class();
        if (!OSMetaClass::postModLoad(h)) touch=OSTypeAlloc(GaokunTouch);
    }
    bool attached=touch && touch->init() && touch->attach(provider);
    if (!attached || !touch->start(provider)) {
        if (attached) touch->detach(provider);
        OSSafeReleaseNULL(touch);
    }
    provider->release();
    return touch;
}

bool configurePanel() {
    if (!g_i2c.init(g_touch_diag,sizeof(g_touch_diag))) return false;
    uint8_t reg[2]={uint8_t(kHidDescReg),uint8_t(kHidDescReg>>8)};
    auto &h=g_hidDesc;
    int rc=g_i2c.writeRead(kTouchAddr,reg,2,reinterpret_cast<uint8_t *>(&h),sizeof(h));
    if (rc || h.wHIDDescLength!=30 || h.wVendorID!=0x4858 || h.wProductID!=0x121a ||
        h.wMaxInputLength!=44 || h.wReportDescLength!=712 || h.wCommandRegister!=5) {
        IOLog("GK3Touch: unexpected panel rc=%d vid=%x pid=%x max=%u descriptor=%u\n",
              rc,h.wVendorID,h.wProductID,h.wMaxInputLength,h.wReportDescLength);
        return false;
    }
    const auto reset=gaokun::resetHid(g_i2c,kTouchAddr,h.wCommandRegister,h.wMaxInputLength,
                                     [](unsigned ms){ IOSleep(ms); });
    const bool resetFailed = !reset.ack || reset.power || reset.reset || reset.read || reset.wake;
    unsigned verboseTouch=0;
    const bool logTouch = resetFailed || (PE_parse_boot_argn("gaokun-verbose",&verboseTouch,sizeof(verboseTouch)) && verboseTouch==1);
    if (logTouch)
        IOLog("GK3Touch: HX83121A power=%d reset=%d ack=%d read=%d wake=%d\n",
              reset.power,reset.reset,reset.ack,reset.read,reset.wake);
    if (resetFailed) return false;
    uint8_t descriptor[712];
    reg[0]=uint8_t(h.wReportDescRegister);
    reg[1]=uint8_t(h.wReportDescRegister>>8);
    if (g_i2c.writeRead(kTouchAddr,reg,2,descriptor,sizeof(descriptor)) ||
        !parseTouchReportDescriptor(descriptor,sizeof(descriptor),g_layout)) return false;
    const auto &t=g_layout;
    if (logTouch) IOLog("GK3Touch: rid=%u bytes=%u slots=%u\n",t.reportId,t.reportBytes,t.slotCount);
    return t.reportId==1 && t.reportBytes==42 && t.slotCount==5 &&
           t.slots[0].x.maxVal==4096 && t.slots[0].y.maxVal==4096 && !t.contactCount.valid;
}

void poll(GaokunTouch *touch) {
    uint8_t data[44];
    bool active=false;
    bool otherId=false;
    unsigned burst=0;
    auto rest=[&](unsigned ms) {
        burst=0;
        IOSleep(ms);
    };
#if GK3_MAIN
    gaokun_standby::TouchLidGate lidGate{};
#endif
    while (GaokunTouchStats::get(gTouch.ready)) {
        GaokunTouchStats::bump(gTouch.polls);
        [[maybe_unused]] const bool drained=touch->flushRelease();
        // stop() can run during the HID retry or the following bus read.
        // Do not start another transfer or route a new DOWN after shutdown.
        if (!GaokunTouchStats::get(gTouch.ready)) break;
#if GK3_MAIN
        const auto lidAction=lidGate.step(gaokun_ec_is_lid_closed()!=0u);
        if (lidAction!=gaokun_standby::TouchAction::Pass) {
            if (lidAction==gaokun_standby::TouchAction::Release && active)
                touch->frame(0,nullptr,nullptr,nullptr,true);
            active=false;
            otherId=false;
            rest(!drained || lidAction==gaokun_standby::TouchAction::Release ?
                 16U : gaokun_ec_lid_recheck_ms());
            continue;
        }
#endif
        if (!g_i2c.intLow()) { otherId=false; rest(4); continue; }
        // GENI reads busy-poll. Even valid empty reports can keep INT low.
        // Drain four, plus one immediate follow-up for a foreign ID. After
        // sleeping recheck readiness, the lid and INT before another read.
        if (burst>=4 && !otherId) { rest(1); continue; }
        ++burst;
        GaokunTouchStats::bump(gTouch.low);
        const int rc=g_i2c.xferRead(kTouchAddr,data,sizeof(data));
        if (!GaokunTouchStats::get(gTouch.ready)) break;
        if (rc || (data[0] | (unsigned(data[1])<<8))!=sizeof(data)) {
            GaokunTouchStats::bump(rc?gTouch.ioErrors:gTouch.badLength);
            if (active) touch->frame(0,nullptr,nullptr,nullptr,true);
            active=false;
            otherId=false;
            // A malformed report can also leave INT asserted.
            rest(4);
            continue;
        }
        if (data[2]!=g_layout.reportId) {
            GaokunTouchStats::bump(gTouch.otherId);
            // Drain a queued touch behind an unrelated report immediately.
            // A stream of other IDs with INT held low must still yield.
            if (otherId) rest(4);
            otherId=true;
            continue;
        }
        otherId=false;
        GaokunTouchStats::bump(gTouch.packets);
        const uint8_t *body=data+3;
        int ids[5],xs[5],ys[5];
        unsigned n=0;
        for (unsigned i=0;i<5;++i) {
            const auto &f=g_layout.slots[i];
            auto get=[&](const BitField &field){return extractBits(body,41,field);};
            if (!get(f.tip) || (f.conf.valid && !get(f.conf))) continue;
            ids[n]=f.id.valid?int(get(f.id)):int(i);
            gaokun::orient(3,get(f.x),get(f.y),f.x.maxVal,f.y.maxVal,xs[n],ys[n]);
            ++n;
        }
        if (n) GaokunTouchStats::bump(gTouch.contacts);
        if (n || active) touch->frame(n,ids,xs,ys,false);
        active=n!=0;
    }
}
bool configurePanelWithRetry(unsigned attempts) {
    for (unsigned i = 0; i < attempts; ++i) {
        if (configurePanel()) return true;
        if (i + 1 < attempts) IOSleep(100);
    }
    return false;
}
#if GK3_SPI
// Do not publish an SPI input device merely because the ID register worked.
// First require an intact raw scan. A failed handoff restores the I2C pins.
bool runSpi() {
    GkContact track[10]{};
    uint16_t hdr[2]{};
    bool panelTrial=false;
    bool retryFirst=false;
#if GK3_MAIN
    unsigned geni=0, hz=0;
    GK_BOOT_ARG("gaokun-touch-geni",&geni,sizeof(geni));
    unsigned pairMode=0;
    const bool liveRate=geni==1 && GK_BOOT_ARG("gk-pair",&pairMode,sizeof(pairMode)) &&
                        GaokunPanelMode::runtime(pairMode);
    panelTrial=geni==1 && PE_parse_boot_argn("gaokun-dpu-hz",&hz,sizeof(hz)) && hz==120;
    // #94420 warm reset returned a bad first scan, then I2C never bound.
    // Reuse the same Linux reinit policy for the runtime-rate GENI owner.
    // A failed open (including missing clocks) is never retried.
    retryFirst=panelTrial || liveRate;
#endif
    int count=gaokun::startCheckedSpi(retryFirst,gaokun::openSpi,
        [&]{return gaokun::sampleSpiFirst(track,hdr);},gaokun::closeSpi,
        [](unsigned ms){IOSleep(ms);});
    if(count<0) {
        IOLog("GK3Touch: rejected SPI first frame rc=%d hdr=%04x/%04x, reverting to I2C\n",
              count,hdr[0],hdr[1]);
        return false;
    }
    auto *touch=publishHid();
    if(!touch) {gaokun::closeSpi();return true;}
#if GK3_MAIN
    gaokun::touch_opt::StylusPalmFilter palmFilter{};
    bool inFanWindow=false;
#endif
    bool active=false;
    gaokun::himax::TrackFilter filters[10]{};
    unsigned filterOn=0;
#if GK3_MAIN
    if(geni==1)touch->reportSpi();
    timing.reset();
    gaokun::SpiResyncPolicy resyncPolicy{};
    if(geni==1)resyncPolicy.useLinuxFrameLimit();
    gaokun::SpiReportPace cadence{};
    gaokun::ScanRecovery recovery{};
    bool retryLift=false;
    bool retryAfterOpen=false;
    gaokun::HxIdleController hxIdle{};
    gaokun::HxFreqHopController hxFhop{};
    gaokun_standby::TouchLidGate lidGate{};
    uint32_t lastReportPolls=0;
    uint32_t lastIdleState=0U;
    uint32_t lastScanFreq=0U;
    uint32_t lastFhopCmds=0U;
    uint32_t lastFhopAcks=0U;
    uint32_t lastIrqMode=GaokunTouchStats::get(gTouch.irqMode);
    const bool desktopDrag=gaokun::bootarg::desktopDrag();
    unsigned idleArg=desktopDrag?0U:1U;
    PE_parse_boot_argn("gk-touch-idle",&idleArg,sizeof(idleArg));
    bool idleEnabled=(geni==1 && idleArg!=0U);
    GaokunTouchStats::set(gTouch.idleEnabled,unsigned(idleEnabled));
    unsigned fhopArg=desktopDrag?0U:1U;
    PE_parse_boot_argn("gk-touch-fhop",&fhopArg,sizeof(fhopArg));
    const bool fhopEnabled=(geni==1 && fhopArg!=0U);
    GaokunTouchStats::set(gTouch.fhopEnabled,unsigned(fhopEnabled));
    bool noiseClearSent=false;
    auto setStylusNoise=[&](bool high) {
#ifdef EGO_PEN_HAS_STYLUS_NOISE_GATE
        ego_pen::setStylusNoiseHigh(high);
#else
        (void)high;
#endif
    };
    auto syncIdleStats=[&] {
        GaokunTouchStats::set(gTouch.idleState,unsigned(hxIdle.state));
        GaokunTouchStats::set(gTouch.idleCmds,hxIdle.idleCmds);
        GaokunTouchStats::set(gTouch.idleFrames,hxIdle.idleFrames);
        GaokunTouchStats::set(gTouch.idleCmdErrors,hxIdle.idleCmdErrors);
        GaokunTouchStats::set(gTouch.idleMisses,hxIdle.idleMisses);
        GaokunTouchStats::set(gTouch.idleFallbacks,hxIdle.idleFallbacks);
        ego_pen::setCascadeIdle(hxIdle.cascadeIdle());
    };
    auto syncFhopStats=[&] {
        GaokunTouchStats::set(gTouch.scanFreq,hxFhop.scanFreq);
        GaokunTouchStats::set(gTouch.chargerNoiseFrames,hxFhop.chargerNoiseFrames);
        GaokunTouchStats::set(gTouch.noisePeak,hxFhop.noisePeak);
        GaokunTouchStats::set(gTouch.fhopCmds,hxFhop.fhopCmds);
        GaokunTouchStats::set(gTouch.fhopAcks,hxFhop.fhopAcks);
        GaokunTouchStats::set(gTouch.fhopErrors,hxFhop.fhopErrors);
    };
    syncIdleStats();
    syncFhopStats();
    auto rateSwitchPending=[&] {
        return (liveRate && gRuntimeRate.pending()) ||
            (panelTrial && __atomic_load_n(&gPanelHandoff.phase,__ATOMIC_ACQUIRE)==GaokunPanelHandoff::Requested);
    };
    struct WaitWakeCtx { bool liveRate, panelTrial; } wakeCtx{liveRate, panelTrial};
    auto checkStopOnly=[](void *) -> bool {
        return !GaokunTouchStats::get(gTouch.ready);
    };
    auto checkExternalWake=[](void *arg) -> bool {
        if(!GaokunTouchStats::get(gTouch.ready))return true;
        const auto &w=*static_cast<const WaitWakeCtx *>(arg);
        return (w.liveRate && gRuntimeRate.pending()) ||
            (w.panelTrial && __atomic_load_n(&gPanelHandoff.phase,__ATOMIC_ACQUIRE)==GaokunPanelHandoff::Requested);
    };
    auto elapsedMs=[](uint64_t start) {
        uint64_t ns=0;
        absolutetime_to_nanoseconds(mach_absolute_time()-start,&ns);
        return ns/1000000ULL;
    };
    enum class WaitMode { Active, Idle, IcIdle };
    auto waitWithIrq=[&](unsigned limit,bool &rateWake,WaitMode mode) {
        const bool allowRate=mode!=WaitMode::Active;
        const bool extended=mode==WaitMode::IcIdle;
        const uint64_t start=mach_absolute_time();
        rateWake=false;
        if(gaokun::geniIrqArmed()) {
            bool external=false;
            const bool edge=gaokun::waitForGeniIrq(
                limit,allowRate ? checkExternalWake : checkStopOnly,
                allowRate ? static_cast<void *>(&wakeCtx) : nullptr,external);
            if(!edge && external && allowRate && GaokunTouchStats::get(gTouch.ready))
                rateWake=rateSwitchPending();
            if(edge || external || !GaokunTouchStats::get(gTouch.ready) || gaokun::geniIrqArmed())
                return edge;
        }
        // Share the deadline across an IRQ storm and its polled fallback.
        // Charge both real elapsed time and each requested sleep. Always
        // check the latch once more even when the wake ran past the guard.
        const unsigned step=extended ? gaokun::HxIdleController::kIcIdleStepMs : 1U;
        unsigned left=limit;
        for(;;) {
            if(gaokun::geniPending())return true;
            if(!GaokunTouchStats::get(gTouch.ready))return false;
            if(allowRate && rateSwitchPending()) {rateWake=true;return false;}
            const auto elapsed=elapsedMs(start);
            if(!left || elapsed>=limit)return false;
            if(limit-elapsed<left)left=unsigned(limit-elapsed);
            const unsigned delay=left<step ? left : step;
            IOSleep(delay);
            left-=delay;
        }
    };
    auto waitIcIdle=[&](bool &rateWake) {
        return waitWithIrq(gaokun::HxIdleController::kIcIdleGuardMs,rateWake,WaitMode::IcIdle);
    };
    auto sample=[&](bool dedupe) {
        if(!liveRate || gRuntimeRate.hz()!=120)return gaokun::sampleSpi(track, dedupe);
        const auto zeros=GaokunTouchStats::get(gTouch.rateZero);
        const int rc=gaokun::sampleScan120(track, dedupe);
        if(rc!=gaokun::kSpiDuplicate)
            recovery.observe(rc==-1 && GaokunTouchStats::get(gTouch.rateZero)!=zeros);
        return rc;
    };
    uint64_t idleEdge=0, lastQuiet=0;
    bool fastIdle=false;
    auto waitIdle=[&] {
        constexpr uint64_t scan=1000000000ULL/120, pollNs=1000000, earliest=scan-pollNs;
        const unsigned hz=gRuntimeRate.hz();
        const unsigned skip=cadence.idleSkipMs(hz);
        unsigned guard=skip+cadence.idleWaitMs(hz);
        const uint64_t edge=idleEdge;
        idleEdge=0;
        bool skipped=false;
        // Keep the idle guard bounded by elapsed time as well as requested sleep.
        // IOSleep may wake late, and that lateness must not delay the next touch edge.
        const uint64_t guardStart=mach_absolute_time();
        unsigned charged=0;
        auto wait=[&](unsigned limit) {
            unsigned step=0;
            const unsigned already=charged;
            const bool low=gaokun::waitForReport(limit,gaokun::geniPending,
                [&](unsigned ms){step=ms;IOSleep(ms);},true,[&] {
                    uint64_t ns=0;
                    absolutetime_to_nanoseconds(mach_absolute_time()-guardStart,&ns);
                    const uint64_t elapsed=ns/1000000ULL;
                    return elapsed>already?elapsed-already:0ULL;
                });
            if(low && step==1 && gaokun::geniIrqLatched()) {
                idleEdge=mach_absolute_time();
                // A 120 Hz display can still have a 60 Hz touch stream.
                // Require observed fast IRQ cadence before skipping a scan,
                // accounting for one deliberately skipped edge if present.
                fastIdle=false;
                if(skip && edge) {
                    uint64_t interval=0;
                    absolutetime_to_nanoseconds(idleEdge-edge,&interval);
                    const uint64_t expected=skipped?2*scan:scan;
                    fastIdle=interval>=expected-pollNs && interval<=expected+pollNs;
                }
            }
            return low;
        };
        // Synchronize on a fresh edge at startup and after every quiet guard.
        // An IRQ during the read must reach the next scan without an ACK here.
        if(!edge)return wait(guard);
        if(gaokun::geniPending())return true;
        auto elapsed=[&] {
            uint64_t ns=0;
            absolutetime_to_nanoseconds(mach_absolute_time()-edge,&ns);
            return ns;
        };
        // Allow for the previous 1 ms polling interval. Even at 60 Hz
        // the touch IC may scan at 120 Hz, independent of the display.
        const uint64_t ns=elapsed();
        if(ns>=earliest)return wait(guard);
        const bool decimate=skip && fastIdle;
        const unsigned lead=decimate?skip:unsigned((earliest-ns)/pollNs);
        if(!lead)return wait(guard);
        IOSleep(lead);
        charged+=lead;
        guard-=lead;
        if(decimate) {
            // Decimate only inside the first scan window. A late wake
            // can already be holding the second edge.
            if(gaokun::geniPending() && elapsed()<earliest+scan) {
                gaokun::geniAckPending();
                GaokunTouchStats::bump(timing.skipped);
                skipped=true;
            }
        }
        // One continuous wait keeps the fine probes and checks the IRQ
        // just once at the boundary with the post-skip schedule.
        return wait(guard);
    };
    auto pace=[&](bool busy) {
        const uint64_t beforeEdge=lastQuiet;
        lastQuiet=0;
        bool rateWake=false;
        if(GaokunTouchStats::get(gTouch.bus)==3) {
            const unsigned fails=resyncPolicy.consecutiveFailures;
            const bool idle=cadence.isIdle(busy,fails);
            const unsigned wait=cadence.waitMs(busy,fails);
            bool low=false;
            if(!idle)idleEdge=0;
            if(fails>=2U) {
                // Back off unconditionally on repeated failures so a stuck-low
                // IRQ line cannot exhaust resync limits in a tight loop.
                IOSleep(wait);
                low=gaokun::geniPending();
            } else if(hxIdle.useExtendedWait(idleEnabled,busy,fails)) {
                // HX83121A entering (Asked) or in hardware IDLE (On, ~0.33 Hz):
                // sleep cleanly on GPIO175 summary IRQ (or 4 ms polled fallback)
                // up to 7500 ms (above 6 s entry gap), waking immediately on touch,
                // shutdown, or a pending refresh-rate switch.
                idleEdge=0;
                timing.cold=true;
                low=waitIcIdle(rateWake);
            } else if(idle) {
                if(gaokun::geniIrqArmed()) {
                    // Use the latched edge directly. The polling predictor
                    // needs a fresh pair of edges if IRQ mode later drops.
                    idleEdge=0;
                    fastIdle=false;
                    const auto mode=count==0 && !busy ? WaitMode::Idle : WaitMode::Active;
                    low=waitWithIrq(cadence.idleWaitMs(gRuntimeRate.hz()),rateWake,mode);
                } else low=waitIdle();
                timing.cold=true;
                GaokunTouchStats::bump(timing.idle);
                if(!low)GaokunTouchStats::bump(timing.idleGuard);
            } else if(gaokun::geniIrqArmed()) {
                if(fails==1U) IOSleep(1U);
                // Never let a refresh request spin while contact is active.
                low=waitWithIrq(wait,rateWake,WaitMode::Active);
            } else if(!fails && gaokun::geniIrqLatched()) {
                const uint64_t guardStart=mach_absolute_time();
                // A quiet GPIO sample bounds the next edge from below. Keep
                // the first 1 ms probe after every transfer, including a late
                // wake. Pair only the next two sleeps, and only when both
                // precede a full 120 Hz scan from that earlier quiet sample.
                uint64_t quiet=0;
                auto pending=[&] {
                    const uint64_t now=mach_absolute_time();
                    if(gaokun::geniPending())return true;
                    quiet=now;
                    return false;
                };
                unsigned guard=wait;
                if(beforeEdge && guard>=3U) {
                    low=pending();
                    if(!low) {
                        IOSleep(1U);
                        --guard;
                        uint64_t elapsed=0;
                        absolutetime_to_nanoseconds(mach_absolute_time()-beforeEdge,&elapsed);
                        constexpr uint64_t scanNs=1000000000ULL/120;
                        if(elapsed<scanNs-2000000ULL) {
                            low=pending();
                            if(!low) {
                                IOSleep(2U);
                                guard-=2U;
                            }
                        }
                    }
                }
                if(!low) {
                    const unsigned charged=wait-guard;
                    low=gaokun::waitForReport(guard,pending,[](unsigned n){IOSleep(n);},true,[&] {
                        const auto elapsed=elapsedMs(guardStart);
                        return elapsed>charged?elapsed-charged:0ULL;
                    });
                }
                if(low)lastQuiet=quiet;
            } else {
                // Keep the recovery delay separate. A non-latching GPIO
                // still shares the active guard's elapsed-time deadline.
                if(fails==1U) IOSleep(1U);
                const uint64_t guardStart=mach_absolute_time();
                low=gaokun::waitForReport(wait,gaokun::geniPending,
                    [](unsigned ms){IOSleep(ms);},true,[&] {
                        return fails?0ULL:elapsedMs(guardStart);
                    });
            }
            GaokunTouchStats::bump(low?gTouch.low:gTouch.guardReads);
        } else IOSleep(active?1:24);
        return rateWake;
    };
    PE_parse_boot_argn("gaokun-touch-filter",&filterOn,sizeof(filterOn));
    unsigned recoverOn=1U;
    PE_parse_boot_argn("gaokun-touch-recover",&recoverOn,sizeof(recoverOn));
    const bool recoverEnabled=(recoverOn!=0U);
    bool i2cFallbackTried=false;
    gaokun::SpiOfflineRecovery offlineRecovery{};
    auto tryRateHandoff=[&](bool busy,bool drained,bool retry=false) -> bool {
        // A final UP can queue a release after the worker's initial flush.
        // Recheck both shutdown and the IRQ latch after the last delivery.
        if(busy || count!=0 || !drained || GaokunTouchStats::get(gTouch.bus)!=3)return false;
        const bool requested=liveRate && (gRuntimeRate.pending() || retry);
        if(!(panelTrial || requested) || !GaokunTouchStats::get(gTouch.ready) ||
           !touch->flushRelease() || !GaokunTouchStats::get(gTouch.ready))return false;
        if(!((panelTrial && gPanelHandoff.claim(count,gaokun::geniPending())) ||
             (requested && !gaokun::geniPending())))return false;
        idleEdge=0;
        lastQuiet=0;
        // Changing the panel does not wake the HX83121A. In particular the
        // 120 -> 60 path can complete without any call to postScan, and
        // restoreRawScan60() is a no-op if no raw override was armed.
        // Always keep wasSlow armed even after sending 0x0b ForceExitIdle:
        // if 0x0b wakes the IC, GPIO175 fires immediately and satisfies the
        // post-switch wait; if 0x0b fails, is transportLocked, or the IC stays
        // silent, wasSlow preserves the bounded slow-handoff guard intact.
        const bool wasSlow=idleEnabled && hxIdle.cascadeIdle();
        if(hxIdle.cascadeIdle() && !hxIdle.transportLocked) {
            const int woke=gaokun::requestExitIdle();
            if(woke>0) {
                GaokunTouchStats::bump(gTouch.idleExitCmds);
                IOSleep(12);
            } else if(woke<0) {
                hxIdle.onSendResult(gaokun::HxIdleController::SendLocked);
                hxFhop.onTransportLocked();
            }
        }
        // Clear IDLE, stylus-noise gate & in-flight freq-hop BEFORE touching the
        // master IC so gaokun-pen never assumes IDLE while resumeScan120() runs.
        hxIdle.reset();
        hxFhop.reset();
        setStylusNoise(false);
        syncIdleStats();
        syncFhopStats();
        if(uint32_t(hxIdle.state)!=lastIdleState && GaokunTouchStats::get(gTouch.ready)) {
            lastIdleState=uint32_t(hxIdle.state);
            touch->reportSpi();
        }
        // No SPI command is active here. Deliver the first post-switch
        // sample through the normal HID loop, including a fresh DOWN.
        struct Scan { GkContact *track; int rc; bool read, runtime, restarted, slow; } next{track,0,false,liveRate,false,wasSlow};
        // Only the first checked idle after reopening can retry the loss.
        // Keep a new explicit request on its normal path. Never put an
        // automatic retry in Pending, where it could wake another IRQ wait.
        gRuntimeRate.retryLoss=retry;
        gaokun_refresh_idle([](void *arg) {
            auto &n=*static_cast<Scan *>(arg);
            if(n.runtime) {
                // Independent of display ownership. Sample only checked
                // event stacks, preserving a contact that starts mid-test.
                GaokunTouchStats::set(gTouch.ratePending,0);
                GaokunTouchStats::set(gTouch.rateAttempts,0);
                GaokunTouchStats::set(gTouch.rateProbe,0);
                GaokunTouchStats::set(gTouch.rateArm,0);
                n.read=true;
                // Keep the existing two checked post-latch scans. A sleeping
                // controller reports every ~3 s, not every 10 ms. Bound the
                // entire extra wait and allow a contact to return at once.
                unsigned left=gaokun::HxIdleController::kIcIdleGuardMs;
                n.rc=gaokun::resumeScan120([&]{
                    if(n.slow && !n.restarted) {
                        if(left && !gaokun::geniPending() && GaokunTouchStats::get(gTouch.ready) &&
                           gaokun::geniIrqArmed()) {
                            uint64_t t0=0, t1=0;
                            absolutetime_to_nanoseconds(mach_absolute_time(),&t0);
                            bool extWoke=false;
                            const bool edge=gaokun::waitForGeniIrq(
                                left,
                                [](void *) -> bool { return !GaokunTouchStats::get(gTouch.ready); },
                                nullptr, extWoke);
                            absolutetime_to_nanoseconds(mach_absolute_time(),&t1);
                            const uint64_t elapsedMs=(t1>t0) ? ((t1-t0)/1000000ULL) : 0ULL;
                            left=(elapsedMs>=left) ? 0U : (left-unsigned(elapsedMs));
                            if(!edge && !extWoke && GaokunTouchStats::get(gTouch.ready) &&
                               gaokun::geniIrqArmed())
                                left=0U;
                        }
                        while(left && !gaokun::geniPending() && GaokunTouchStats::get(gTouch.ready)) {
                            constexpr unsigned step=gaokun::HxIdleController::kIcIdleStepMs;
                            const unsigned ms=left<step ? left : step;
                            IOSleep(ms);
                            left-=ms;
                        }
                        if(!GaokunTouchStats::get(gTouch.ready)) return -10;
                        // A missing edge is silence, not a failed SPI transfer.
                        // Keep the shared wait bound, then permit checked resume.
                        if(!gaokun::geniPending()) return -1;
                    }
                    if(gaokun::geniPending())GaokunTouchStats::set(gTouch.ratePending,1);
                    const int rc=gaokun::sampleScan120(n.track);
                    if(n.slow && rc>=0) n.slow=gaokun::geniFrameIdle();
                    return rc;
                },gaokun::geniStartingContact,[](unsigned ms){IOSleep(ms);},
                [&]{n.restarted=true;return gaokun::reprobeScan120();},gaokun::armRawScan120,
                []{return GaokunTouchStats::get(gTouch.rateBlank);},
                [](unsigned stage){GaokunTouchStats::set(gTouch.rateRecovery,stage);});
                return n.rc>=0;
            }
            gaokun::SpiRetryOutcome outcome{};
            n.read=true;
            n.rc=gaokun::sampleSpiWithRetry(8,10,
                [&]{return gaokun::sampleSpi(n.track);},
                [](unsigned ms){IOSleep(ms);},outcome);
            return outcome==gaokun::kSpiOk;
        },&next);
        // A new request may already be pending on the applied 60 Hz mode.
        if(next.runtime && gRuntimeRate.hz()==60) {
            next.restarted=true;
            if(!gaokun::restoreRawScan60()) {
                next.read=true;
                next.rc=-3; // route through normal resync, no stale event delivery
            }
        }
        if(next.restarted) {
            hxIdle.reset(true);
            hxFhop.reset(true);
            syncIdleStats();
            syncFhopStats();
            ego_pen::forgetSlaveFrames();
        }
        // Restore the IRQ wait if the mode change did not consume a scan.
        // The next checksum-valid frame, not the old panel mode, decides
        // whether the IC is awake. Never treat a timing change as an edge.
        if(wasSlow && !next.read) {
            hxIdle.state=gaokun::HxIdleController::Asked;
            syncIdleStats();
        }
        recovery.arm(next.runtime && next.read && next.rc==0 &&
                     gRuntimeRate.load()==120 && !gaokun::geniStartingContact());
        if(next.read) {count=next.rc;return true;}
        return false;
    };
#endif
    // Invariant: SPI is open on every entry to this outer loop and closed
    // unconditionally before breaking out, even if gTouch.ready clears right
    // after publishHid() or right after recoverSpiOffline() returns >= 0.
    for (;;) {
    while(GaokunTouchStats::get(gTouch.ready)) {
        GaokunTouchStats::bump(gTouch.polls);
        [[maybe_unused]] bool drained=touch->flushRelease();
#if GK3_MAIN
        const bool retryRate=retryAfterOpen;
        retryAfterOpen=false;
        // After a verified restore, allow one extra attempt for a failed
        // lift. Give a fresh contact or a latched IRQ priority.
        if(retryLift) {
            if(drained || count!=0 || gaokun::geniStartingContact())retryLift=false;
            else if(GaokunTouchStats::get(gTouch.ready) && !gaokun::geniPending()) {
                retryLift=false;
                drained=touch->flushRelease();
            }
        }
        if(!GaokunTouchStats::get(gTouch.ready))break;
        // A lid transition must release HID even on a duplicate or a bad
        // sample. Transport recovery still consumes the original result.
        const bool wasClosed=lidGate.released;
        const auto lidAction=lidGate.step(gaokun_ec_is_lid_closed()!=0u);
        if(lidAction==gaokun_standby::TouchAction::Release) {
            timing.reset();
            palmFilter.reset();
            if(active) touch->frame(0,nullptr,nullptr,nullptr,true);
            active=false;
            if(filterOn==1) for(auto &f:filters) f.reset();
            gaokun::clearSpiContacts();
            idleEdge=0;
            lastQuiet=0;
            fastIdle=false;
            if(count>=0)resyncPolicy.onSample(count);
        }
        if(lidGate.released) {
            // Leave the IRQ latch alone. Keep retrying any failed HID lift
            // while the EC owns the debounced lid state.
            const unsigned recheck=gaokun_ec_lid_recheck_ms();
            // Only the early OPEN hint needs a sub-scan recheck. Even a
            // 60 Hz panel can have two 120 Hz scans confirming the first tap.
            const bool retry=!drained || lidAction==gaokun_standby::TouchAction::Release;
            IOSleep(retry ? 16U : (geni==1 && recheck==16U ? 8U : recheck));
            continue;
        }
        if(wasClosed && (count>=0 || count==gaokun::kSpiDuplicate)) {
            // Never deliver the pre-close sample. A real error still goes
            // through the usual recovery path below, exactly once.
            // Reuse the bounded interactive window on the polled 120 Hz
            // path. Skipping either scan can discard a two-frame tap.
            if(geni==1 && gRuntimeRate.hz()==120 && !gaokun::geniIrqArmed())
                cadence.warm=gaokun::SpiReportPace::kWarmScans;
            count=sample(false);
            continue;
        }
        if(count==gaokun::kSpiDuplicate) {
            lastQuiet=0;
            // Duplicate raw ADC frame (IC has not refreshed event stack yet):
            // do not feed zero-displacement frame into hx-algo or bump failures.
            // Do not clear irqLatch here: if a new edge arrived during the read,
            // wake immediately to fetch the fresh frame.
            bool ignored=false;
            const bool low=waitWithIrq(10U,ignored,WaitMode::Active);
            GaokunTouchStats::bump(low?gTouch.low:gTouch.guardReads);
            if(!GaokunTouchStats::get(gTouch.ready))break;
            count=sample(active || gaokun::geniStartingContact());
            continue;
        }
#endif
        if(count<0) {
#if GK3_MAIN
            lastQuiet=0;
            const bool busy=active || gaokun::geniStartingContact();
            const auto gap=hxIdle.onGap(count,idleEnabled,busy,rateSwitchPending());
            if(gap==gaokun::HxIdleController::WaitForEdge) {
                setStylusNoise(false);
                syncIdleStats();
                bool rateWake=false;
                (void)waitIcIdle(rateWake);
                if(!GaokunTouchStats::get(gTouch.ready)) break;
                // count is invalid. A new checked scan is mandatory before
                // changing rate, including a request made during this wait.
                count=sample(false);
                continue;
            }
            if(gap==gaokun::HxIdleController::FallBack) {
                idleEnabled=false;
                GaokunTouchStats::set(gTouch.idleEnabled,0);
                hxIdle.reset();
                hxFhop.reset();
                setStylusNoise(false);
                syncIdleStats();
                syncFhopStats();
                ego_pen::forgetSlaveFrames();
                // Reuse the board's checked Linux resume on the SPI owner
                // before escalation could roll back the panel or close SPI.
                if(!gaokun::geniPending() && gaokun::reprobeScan120()) {
                    hxIdle.reset(true);
                    hxFhop.reset(true);
                    syncIdleStats();
                    syncFhopStats();
                    count=sample(false);
                    if(count>=0) continue;
                }
            }
            hxIdle.reset();
            hxFhop.reset();
            setStylusNoise(false);
            syncIdleStats();
            syncFhopStats();
            const auto action=resyncPolicy.onSample(count);
            if(geni==1 && action==gaokun::kSpiContinue) {
                // Do not send CANCEL + DOWN for a finger that never lifted.
                pace(busy);
                if(!GaokunTouchStats::get(gTouch.ready))break;
                count=sample(busy);
                continue;
            }
            if(liveRate && action==gaokun::kSpiResync && recovery.armed) {
                unsigned stage=0;
                bool zeroOnly=true;
                const int rc=recovery.recover([&] {
                    return zeroOnly && !active && gRuntimeRate.load()==120 &&
                        GaokunTouchStats::get(gTouch.ready) && !gaokun::geniStartingContact();
                },[&] {
                    const auto zeros=GaokunTouchStats::get(gTouch.rateZero);
                    GaokunTouchStats::set(gTouch.ratePending,unsigned(gaokun::geniPending()));
                    const int ret=gaokun::sampleScan120(track);
                    zeroOnly=GaokunTouchStats::get(gTouch.rateZero)!=zeros;
                    return ret;
                },[&]{
                    hxIdle.reset(true);
                    hxFhop.reset(true);
                    syncIdleStats();
                    syncFhopStats();
                    ego_pen::forgetSlaveFrames();
                    return gaokun::reprobeScan120();
                },[](unsigned ms){IOSleep(ms);},stage);
                GaokunTouchStats::set(gTouch.rateRecovery,stage);
                if(rc>=0) {count=rc;continue;}
            }
#endif
            if(active && GaokunTouchStats::get(gTouch.ready))
                touch->frame(0,nullptr,nullptr,nullptr,true);
            active=false;
#if GK3_MAIN
            palmFilter.reset();
#endif
            if(filterOn==1) for(auto &f:filters) f.reset();
#if GK3_MAIN
            timing.reset();
            // A reset, transport loss or persistent corrupt frame must
            // leave a working input path without registering a second HID.
            // Count consecutive recovery failures, not lifetime failures.
            if(action==gaokun::kSpiResync) {
                GaokunTouchStats::bump(gTouch.recoveries);
                IOLog("GK3Touch: SPI resync #%u after rc=%d\n",resyncPolicy.resyncs,count);
                // #49028: a valid frame at latch+50 ms preceded complete scan
                // loss. Restore our own VFP change before resetting the TDDI.
                if((panelTrial || (liveRate && gRuntimeRate.hz()==120)) && gaokun_refresh_lost_touch()) {
                    gaokun::SpiRetryOutcome outcome{};
                    if(!liveRate || gaokun::restoreRawScan60()) {
                        // A verified panel restore can reuse the old solver. A
                        // cancelled track must not survive into its first empty scan.
                        gaokun::clearSpiContacts();
                        if(liveRate) {
                            hxIdle.reset(true);
                            hxFhop.reset(true);
                            syncIdleStats();
                            syncFhopStats();
                            ego_pen::forgetSlaveFrames();
                        }
                        count=gaokun::sampleSpiWithRetry(8,10,
                            [&]{return gaokun::sampleSpi(track);},
                            [](unsigned ms){IOSleep(ms);},outcome);
                    }
                    if(count>=0) {
                        retryLift=true;
                        if(GaokunTouchStats::get(gTouch.ready))touch->reportSpi();
                        continue;
                    }
                }
                const bool retry=liveRate && gRuntimeRate.retryLoss;
                gRuntimeRate.retryLoss=false;
                gaokun::closeSpi();
                setStylusNoise(false);
                ego_pen::setCascadeIdle(false);
                ego_pen::forgetSlaveFrames();
                IOSleep(100);
                if(!GaokunTouchStats::get(gTouch.ready))break;
                if(resyncPolicy.onResyncOpenResult(gaokun::openSpi())==gaokun::kSpiContinue) {
                    hxIdle.reset(true);
                    hxFhop.reset(true);
                    syncIdleStats();
                    syncFhopStats();
                    count=geni==1?gaokun::sampleSpiFirst(track,hdr):gaokun::sampleSpi(track);
                    retryAfterOpen=retry && count==0 && gRuntimeRate.hz()==120;
                    if(geni==1 && GaokunTouchStats::get(gTouch.ready))touch->reportSpi();
                    continue;
                }
                break;
            }
            if(action==gaokun::kSpiFallbackI2c) break;
#else
            if(count==-3)break;
#endif
        } else {
#if GK3_MAIN
            resyncPolicy.onSample(count);
#endif
            GaokunTouchStats::bump(gTouch.packets);
            if(count)GaokunTouchStats::bump(gTouch.contacts);
            // A pen can withdraw every HID tip while the checked SPI frame
            // still contains contacts. Only a physical lift permits retiming.
            bool routed=count!=0;
#if GK3_MAIN
            if(count==0 && !active) {
                palmFilter.reset();
                // A pen withdrawal can leave a smoothed track behind while
                // routing is already idle. Clear it once on physical lift.
                if(filterOn==1) for(auto &f:filters) if(f.active) f.reset();
            }
#endif
            if(count || active) {
                pianotouch::NativeContact native[10]{};
                int ids[10],xs[10],ys[10];
                bool seen[10]{};
                unsigned n=0,palms=0;
#if GK3_MAIN
                const auto pitchKind=static_cast<gaokun::touch_opt::PanelPitchKind>(
                    GaokunTouchStats::get(gTouch.panelPitch));
                int32_t rawIds[10]{}, rawXs[10]{}, rawYs[10]{};
                bool rawPalms[10]{};
                for(int i=0;i<count;++i) {
                    const auto &t=track[i];
                    int fx=gaokun::touch_opt::remapFingerPitchX(t.x,pitchKind);
                    int fy=t.y;
                    if(filterOn==1 && !t.palm && t.id>=1 && t.id<=10) {
                        const unsigned slot=unsigned(t.id-1);
                        seen[slot]=true;
                        const auto pt=filters[slot].update(fx,fy,0,gaokun::himax::kGaokun3Defaults);
                        fx=gaokun::himax::clampI32(pt.x,0,gaokun::himax::kPanelSizeX-1);
                        fy=gaokun::himax::clampI32(pt.y,0,gaokun::himax::kPanelSizeY-1);
                    }
                    rawIds[i]=t.id;
                    rawXs[i]=fx;
                    rawYs[i]=fy;
                    rawPalms[i]=t.palm;
                }
                if(filterOn==1) {
                    for(unsigned s=0;s<10;++s) if(!seen[s]) filters[s].reset();
                }
                gaokun::touch_opt::StylusPalmState palmSt{};
#ifdef EGO_PEN_HAS_PALM_SNAPSHOT
                ego_pen::palmSnapshot(palmSt);
#else
                palmSt.enabled=true;
                palmSt.sinceRangeMs=ego_pen::palmActive()?0ULL:UINT64_MAX;
#endif
                bool rejected[gaokun::touch_opt::kMaxTouchSlots]{};
                const auto palmRes=palmFilter.evaluate(
                    palmSt,rawIds,rawXs,rawYs,rawPalms,unsigned(count),rejected);
                const bool wasInFanWindow=inFanWindow;
                inFanWindow=palmSt.enabled && palmSt.poseValid &&
                    palmSt.sinceRangeMs<gaokun::touch_opt::StylusPalmFilter::kFanWindowMs;
                GaokunTouchStats::set(gTouch.palmFullRej,palmFilter.fullRejects);
                GaokunTouchStats::set(gTouch.palmFanRej,palmFilter.fanRejects);
                if(palmRes.fullWithdraw) {
#ifdef EGO_PEN_HAS_PALM_SNAPSHOT
                    if(count>0) ego_pen::notePalmBlocked();
#endif
                    if(active) {
                        if(touch->isNative()) touch->direct(native,0,true);
                        else touch->frame(0,ids,xs,ys,true);
                    }
                    routed=false;
                } else {
                    unsigned outNative=0;
                    // Native reports already use panel pixels. Only the pointer
                    // needs a second projection into the I2C coordinate space.
                    const bool nativeMode=touch->isNative();
                    for(int i=0;i<count;++i) {
                        // A miss may bridge a routed tip or preserve a lift
                        // guard, never start a new gesture after withdrawal.
                        if(track[i].held && !rawPalms[i] && !rejected[i] &&
                           (!active || !touch->routeHeld(rawIds[i],rawPalms[i]))) continue;
                        // Keep the pointer's tracked IDs even when the pen
                        // filter removes one contact from a multi-finger drag.
                        if((rawPalms[i] || rejected[i]) && rawIds[i]>=1 && rawIds[i]<=10)
                            palms|=1u<<rawIds[i];
                        if(rejected[i]) continue;
                        native[outNative++]={uint8_t(rawIds[i]),rawPalms[i],
                                             rawXs[i],rawYs[i],rawXs[i],rawYs[i]};
                        if(!nativeMode && !rawPalms[i]) {
                            ids[n]=rawIds[i]-1;
                            xs[n]=gaokun::project(unsigned(rawXs[i]),2559,30480);
                            ys[n++]=gaokun::project(unsigned(rawYs[i]),1599,20320);
                        }
                    }
                    if(palmRes.anyFanRejected) {
#ifdef EGO_PEN_HAS_PALM_SNAPSHOT
                        ego_pen::notePalmBlocked();
#endif
                    }
                    if(outNative==0 && palmRes.anyFanRejected && active) {
                        if(nativeMode) touch->direct(native,0,true);
                        else touch->frame(0,ids,xs,ys,true);
                    } else if(outNative>0 || active) {
                        if(nativeMode) {
                            // A resting wrist remains blocked after the hover window expires.
                            const bool refresh=wasInFanWindow && !inFanWindow && palmRes.anyFanRejected;
                            touch->direct(native,outNative,false,refresh);
                        } else touch->frame(n,ids,xs,ys,false,palms,&gTouch.scanStart);
                    }
                    routed=outNative!=0;
                }
#else
                for(int i=0;i<count;++i) {
                    const auto &t=track[i];
                    int fx=t.x, fy=t.y;
                    if(filterOn==1 && !t.palm && t.id>=1 && t.id<=10) {
                        const unsigned slot=unsigned(t.id-1);
                        seen[slot]=true;
                        const auto pt=filters[slot].update(t.x,t.y,0,gaokun::himax::kGaokun3Defaults);
                        fx=gaokun::himax::clampI32(pt.x,0,gaokun::himax::kPanelSizeX-1);
                        fy=gaokun::himax::clampI32(pt.y,0,gaokun::himax::kPanelSizeY-1);
                    }
                    if(touch->isNative()) {
                        native[i]={uint8_t(t.id),t.palm,fx,fy,fx,fy};
                    } else if(t.palm) {
                        if(t.id>=1 && t.id<=10) palms|=1u<<t.id;
                    } else {
                        ids[n]=t.id-1;
                        xs[n]=gaokun::project(unsigned(fx),2559,30480);
                        ys[n++]=gaokun::project(unsigned(fy),1599,20320);
                    }
                }
                if(filterOn==1) {
                    for(unsigned s=0;s<10;++s) if(!seen[s]) filters[s].reset();
                }
                if(touch->isNative()) touch->direct(native,unsigned(count),false);
                else touch->frame(n,ids,xs,ys,false,palms);
#endif
            }
            active=routed;
        }
#if GK3_MAIN
        if(!GaokunTouchStats::get(gTouch.ready))break;
        // Only a new scan mutates the solver. Reuse the same pending-contact
        // decision for housekeeping, cadence and the next raw-frame dedupe.
        const bool busy=active || gaokun::geniStartingContact();
        if(!busy || lidGate.released || (active && !touch->routedTip()))timing.reset();
        else if(GaokunTouchStats::get(gTouch.bus)==3)timing.busyScan(active);
        if(geni==1 && count>=0 && GaokunTouchStats::get(gTouch.bus)==3) {
            uint64_t nowNs=0;
            absolutetime_to_nanoseconds(mach_absolute_time(),&nowNs);
            const uint64_t nowMs=nowNs/1000000ULL;
            const bool ratePending=rateSwitchPending();
            const bool frameIdle=gaokun::geniFrameIdle();
            // Do not put the controller to sleep during panel discovery.
            // gRuntimeRate is zero until the session publishes its timing gate.
            const bool stableRate=!liveRate || (gRuntimeRate.hz()==60 || gRuntimeRate.hz()==120);
            const bool frameQuiet=stableRate && count==0 && !busy && drained && !ratePending &&
                                  gaokun::geniFrameQuiet();
            const auto meta=gaokun::geniFrameMeta();
            const bool penRecent=ego_pen::recentForIdleHold();
            // Do not enter hardware IDLE in the middle of an active 0x0c -> 0x06 freq hop.
            if(hxIdle.observeFrame(nowMs,idleEnabled,frameIdle,frameQuiet && !hxFhop.inFlight,penRecent)) {
                const int sent=gaokun::requestEnterIdle();
                hxIdle.onSendResult(sent>0 ? gaokun::HxIdleController::SendOk
                                  : sent<0 ? gaokun::HxIdleController::SendLocked
                                           : gaokun::HxIdleController::SendRetry);
                if(sent<0) hxFhop.onTransportLocked();
            }
            // Master suffix[24] >= 3000 stylus noise gate (fail-open 200 ms lease,
            // immediately cleared when IC enters IDLE or noise drops below 3000).
            if(meta.stylusNoise>GaokunTouchStats::get(gTouch.stylusNoisePeak))
                GaokunTouchStats::set(gTouch.stylusNoisePeak,meta.stylusNoise);
            const bool stylusNoiseRaw=(meta.stylusNoise>=gaokun::geni_frame::kStylusNoiseThreshold);
            if(stylusNoiseRaw) GaokunTouchStats::bump(gTouch.stylusNoiseHits);
            // This worker owns the lease. Renew every high frame, but only
            // publish the first clear in a run of low frames. Recovery and
            // shutdown still clear unconditionally.
            const bool noiseHigh=stylusNoiseRaw && !hxIdle.cascadeIdle();
            if(noiseHigh || !noiseClearSent)setStylusNoise(noiseHigh);
            noiseClearSent=!noiseHigh;
            // Always-on charger-noise telemetry + hysteresis-gated 0x0c/0x06 mutual-cap hop.
            const auto hopAction=hxFhop.observeFrame(
                nowMs, fhopEnabled, hxIdle.cascadeIdle(), frameQuiet,
                meta.freqSlot, meta.freqShiftDone, meta.noiseF0, meta.noiseF1);
            if(hopAction==gaokun::HxFreqHopController::HopToSlot0 ||
               hopAction==gaokun::HxFreqHopController::HopToSlot1) {
                const uint8_t target=(hopAction==gaokun::HxFreqHopController::HopToSlot1) ? 1U : 0U;
                const int sent=gaokun::requestFreqPoint(target);
                hxFhop.onHopResult(sent>0 ? gaokun::HxFreqHopController::SendOk
                                 : sent<0 ? gaokun::HxFreqHopController::SendLocked
                                          : gaokun::HxFreqHopController::SendRetry,
                                   nowMs);
                if(sent<0) hxIdle.onTransportLocked();
            } else if(hopAction==gaokun::HxFreqHopController::ClearShiftDone) {
                const int sent=gaokun::requestClearStatus(gaokun::geni_frame::kClearStatusFreqShift);
                hxFhop.onClearResult(sent>0 ? gaokun::HxFreqHopController::SendOk
                                   : sent<0 ? gaokun::HxFreqHopController::SendLocked
                                            : gaokun::HxFreqHopController::SendRetry,
                                     nowMs);
                if(sent<0) hxIdle.onTransportLocked();
            }
            syncIdleStats();
            syncFhopStats();
            const bool idleChanged=(uint32_t(hxIdle.state)!=lastIdleState) ||
                                   (frameIdle && !(hxIdle.idleFrames%2u));
            const bool fhopChanged=!active && (hxFhop.scanFreq!=lastScanFreq ||
                                               hxFhop.fhopCmds!=lastFhopCmds ||
                                               hxFhop.fhopAcks!=lastFhopAcks);
            if((idleChanged || fhopChanged) && GaokunTouchStats::get(gTouch.ready)) {
                lastIdleState=uint32_t(hxIdle.state);
                lastScanFreq=hxFhop.scanFreq;
                lastFhopCmds=hxFhop.fhopCmds;
                lastFhopAcks=hxFhop.fhopAcks;
                lastIrqMode=GaokunTouchStats::get(gTouch.irqMode);
                lastReportPolls=GaokunTouchStats::get(gTouch.polls);
                touch->reportSpi(true);
            }
        }
        if(geni==1 && !busy && count==0 && GaokunTouchStats::get(gTouch.ready)) {
            const uint32_t polls=GaokunTouchStats::get(gTouch.polls);
            const uint32_t curIrqMode=GaokunTouchStats::get(gTouch.irqMode);
            if(polls-lastReportPolls>=128U || curIrqMode!=lastIrqMode) {
                lastReportPolls=polls;
                lastIrqMode=curIrqMode;
                touch->reportSpi(true);
            }
        }
        if(tryRateHandoff(busy,drained,retryRate))continue;
        if(!GaokunTouchStats::get(gTouch.ready))break;
        if(geni==1) {
            const bool rateWake=pace(busy);
            if(!GaokunTouchStats::get(gTouch.ready))break;
            if(rateWake) {
                if(tryRateHandoff(busy,drained)) continue;
                if(!GaokunTouchStats::get(gTouch.ready))break;
                if(hxIdle.cascadeIdle()) {
                    bool pending=false;
                    (void)waitIcIdle(pending);
                    if(!GaokunTouchStats::get(gTouch.ready)) break;
                    if(pending) continue;
                }
            }
        } else
#endif
        IOSleep(active?1:24);
        if(!GaokunTouchStats::get(gTouch.ready))break;
#if GK3_MAIN
        count=sample(busy);
#else
        count=gaokun::sampleSpi(track);
#endif
    }
    active=false;
    if(filterOn==1) for(auto &f:filters) f.reset();
    gaokun::closeSpi();
#if GK3_MAIN
    hxIdle.reset();
    hxFhop.reset();
    setStylusNoise(false);
    syncIdleStats();
    syncFhopStats();
    ego_pen::forgetSlaveFrames();
    if(!GaokunTouchStats::get(gTouch.ready))break;
    if(geni==1) {
        GaokunTouchStats::set(gTouch.bus,0);
        touch->reportSpi();
    }
    if(!i2cFallbackTried) {
        i2cFallbackTried=true;
        const bool restored=configurePanelWithRetry(3);
        GaokunTouchStats::set(gTouch.bus,restored?1U:0U);
        if(!GaokunTouchStats::get(gTouch.ready))break;
        if(geni==1)touch->reportSpi();
        IOLog("GK3Touch: SPI fallback to I2C ready=%u\n",unsigned(restored));
        if(restored) {
            poll(touch);
            break;
        }
    }
    if(!recoverEnabled)break;
    IOLog("GK3Touch: entering bounded SPI recovery backoff (offline)\n");
    resyncPolicy.reset();
    cadence={};
    hxIdle.reset(true);
    hxFhop.reset(true);
    setStylusNoise(false);
    syncIdleStats();
    syncFhopStats();
    recovery.arm(false);
    const int recoveredCount=gaokun::recoverSpiOffline(
        offlineRecovery,
        []{return GaokunTouchStats::get(gTouch.ready)!=0U;},
        []{return gaokun_ec_is_lid_closed()!=0U;},
        gaokun::openSpi,
        [&]{return geni==1?gaokun::sampleSpiFirst(track,hdr):gaokun::sampleSpi(track);},
        gaokun::closeSpi,
        [&](unsigned attempt,bool opened,int rc) {
            if(geni==1 && GaokunTouchStats::get(gTouch.ready)) {
                GaokunTouchStats::set(gTouch.bus,0);
                touch->reportSpi();
            }
            if(gaokun::SpiOfflineRecovery::shouldLog(attempt)) {
                IOLog("GK3Touch: SPI offline probe #%u failed open=%u rc=%d\n",
                      attempt,unsigned(opened),rc);
            }
        },
        [](unsigned ms){IOSleep(ms);});
    if(recoveredCount<0)break;
    const unsigned took=offlineRecovery.attempts;
    offlineRecovery.reset();
    GaokunTouchStats::bump(gTouch.recoveries);
    GaokunTouchStats::bump(gTouch.offlineRecoveries);
    if(geni==1 && GaokunTouchStats::get(gTouch.ready))touch->reportSpi();
    IOLog("GK3Touch: SPI recovered after %u offline probe(s) bus=%u\n",
          took,GaokunTouchStats::get(gTouch.bus));
    count=recoveredCount;
    continue;
#else
    break;
#endif
    }
    touch->release();
    return true;
}
#endif
void start(void *,wait_result_t) {
    thread_set_thread_name(current_thread(),"gaokun-touch");
    unsigned i2cAttempts=1;
#if GK3_SPI
#if GK3_MAIN
    unsigned spi=0, digitizer=0, survey=0, recoverOn=1U;
    GK_BOOT_ARG("gaokun-touch-spi",&spi,sizeof(spi));
    PE_parse_boot_argn("gaokun-se6-probe",&survey,sizeof(survey));
    GK_BOOT_ARG("gaokun-digitizer",&digitizer,sizeof(digitizer));
    PE_parse_boot_argn("gaokun-touch-recover",&recoverOn,sizeof(recoverOn));
    const bool wantSpi=(spi==1 && survey==0 && digitizer==1);
    if(wantSpi) {
        if(runSpi()) {thread_terminate(current_thread());return;}
        i2cAttempts=3;
    }
#else
    if(runSpi()) { thread_terminate(current_thread()); return; }
    i2cAttempts=3;
#endif
#endif
#if GK3_NATIVE_TOUCH
    GaokunTouchStats::set(gTouch.bus,1);
#endif
    if (configurePanelWithRetry(i2cAttempts)) {
        auto *device=publishHid();
        if (device) {
#if GK3_SPI && GK3_MAIN
            unsigned geni=0;
            if(spi==1 && GK_BOOT_ARG("gaokun-touch-geni",&geni,sizeof(geni)) && geni==1)
                device->reportSpi();
#endif
            IOLog("GK3Touch: HID ready display=2560x1600\n");
            poll(device);
            device->release();
        } else IOLog("GK3Touch: HID registration failed\n");
    } else {
        IOLog("GK3Touch: controller unavailable\n");
#if GK3_SPI && GK3_MAIN
        if (wantSpi && recoverOn != 0U) {
            GaokunTouchStats::set(gTouch.bus,0);
            gaokun::SpiOfflineRecovery coldRecovery{};
            for (;;) {
                IOSleep(coldRecovery.nextBackoffMs());
                while (gaokun_ec_is_lid_closed() != 0U) IOSleep(100);
                if (runSpi()) break;
                if (gaokun::SpiOfflineRecovery::shouldLog(coldRecovery.attempts))
                    IOLog("GK3Touch: cold SPI retry #%u failed\n", coldRecovery.attempts);
            }
        }
#endif
    }
    thread_terminate(current_thread());
}
}
extern "C" void gaokun_touch_start(void) {
    unsigned enabled=0;
    if (!PE_parse_boot_argn("gaokun-touch",&enabled,sizeof(enabled)) || enabled!=1) return;
#if GK3_MAIN
    ego_pen::start();
#endif
    // GENI SPI PIO transfers a 5,135-byte HX83121A frame in one CS window (~4.3 ms).
    // Running at BASEPRI_UTILITY (20 -> TH_BUCKET_SHARE_UT) sits 11 levels below
    // sched-daemon-ecore=1 launchd daemons (DF=31) on the E-cluster with E->P mig=0,
    // causing 141 ms - 2.55 s boot-storm preemption stalls and mid-transfer SRAM tears.
    // kGaokunPriHidPoll (47 = BASEPRI_FOREGROUND) is the lowest TH_BUCKET_FIXPRI
    // priority: strictly above all user timeshare buckets (FG/IN/DF/UT/BG) with
    // symmetric P<->E spill, while remaining below WindowServer (55..63) and kernel (81).
    // Override with gaokun-touch-prio=<4..95>.
    unsigned prio=static_cast<unsigned>(kGaokunPriHidPoll);
    PE_parse_boot_argn("gaokun-touch-prio",&prio,sizeof(prio));
    if (prio < 4u || prio > 95u) prio = static_cast<unsigned>(kGaokunPriHidPoll);
#if GK3_NATIVE_TOUCH
    GaokunTouchStats::set(gTouch.prio,prio);
#endif
    thread_t thread=nullptr;
    if (kernel_thread_start_priority(start,nullptr,static_cast<integer_t>(prio),&thread)==KERN_SUCCESS)
        thread_deallocate(thread);
}
