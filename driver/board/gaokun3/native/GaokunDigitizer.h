// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "TouchNative.h"
#include "GaokunTouchStats.h"

namespace gaokun {
// NativeLegacyDisplay publishes the UUID consumed by QuartzCore. The same
// value must be present on the digitizer service at first publication.
inline bool bindPanel(IOService *touch) {
    auto *q=IOService::serviceMatching("NativeLegacyDisplay");
    if(!q)return false;
    auto *it=IOService::getMatchingServices(q);
    q->release();
    if(!it)return false;
    bool found=false;
    while(auto *obj=it->getNextObject()) {
        auto *svc=OSDynamicCast(IOService,obj);
        if(!svc)continue;
        auto *prop=svc->copyProperty("IOMFBUUID");
        auto *uuid=OSDynamicCast(OSString,prop);
        if(uuid && pianotouch::screenUuidValid(uuid->getCStringNoCopy()))
            found=touch->setProperty("displayUUID",uuid);
        OSSafeReleaseNULL(prop);
        if(found) break;
    }
    it->release();
    return found;
}
struct Digitizer {
    pianotouch::NativeRouter router{};
    pianotouch::NativeDelivery delivery{};
    pianotouch::NativeOut output{};
    uint8_t stationary=0;
    bool recovering=false;

    // NativeDelivery sent or queued the union lift. Keep the router's
    // original track assignments and palm history, but never replay an
    // UP or a tip+Untouch for a contact the receiver already released.
    void resumeTips() {
        using namespace pianotouch;
        ScreenSlot tips[kScreenSlots]{};
        bool any=false;
        for(unsigned i=0;i<kScreenSlots;++i) {
            const auto &s=router.slot[i];
            if(s.state!=NativeSlotState::touching)continue;
            tips[i]={uint8_t(kSlotTip|kSlotInRange|kSlotValid),uint8_t(i+1),s.x,s.y};
            any=true;
        }
        if(any)screenReport(tips,output.report[0]);
        router.reports-=output.count-unsigned(any);
        output.count=unsigned(any);
    }

    // A note-free contact report keeps the same tracks in the same slots.
    // Compare the selected, clamped HID axes against the last accepted tips.
    bool samePosition(unsigned contacts) const {
        for(unsigned i=0;i<pianotouch::kScreenSlots;++i) {
            const auto &now=router.slot[i];
            if(now.state!=pianotouch::NativeSlotState::touching)continue;
            const auto &last=delivery.slots[i];
            if(last.contact!=i+1 || last.x!=now.x || last.y!=now.y)return false;
            // Each touching slot matched a distinct input ID. Untracked
            // palms can leave contacts nonzero, so still scan past holes.
            if(--contacts==0)break;
        }
        return true;
    }

    template<typename Send> void update(const pianotouch::NativeContact *c,unsigned n,bool cancel,const Send &send) {
        using namespace pianotouch;
        if(n>kScreenSlots || (n && !c))cancel=true;
        for(unsigned i=0;i<n && !cancel;++i) {
            if(!c[i].id)cancel=true;
            for(unsigned j=0;j<i;++j)if(c[i].id==c[j].id)cancel=true;
        }
        if(cancel)nativeCancel(router,output);
        else nativeUpdate(router,c,n,2560,1600,2560,1600,output);
        // Count only checked, routed holds. Every eighth unchanged sample
        // refreshes all tips (~133 ms at 60 Hz, ~67 ms at 120 Hz).
        const bool held=output.count==1 && !output.noteCount && !delivery.retry && !recovering;
        if(held && stationary<7 && samePosition(n)) {
            ++stationary;
            output.count=0;
            --router.reports;
        } else {
            stationary=0;
            if(recovering && output.count && output.noteCount)resumeTips();
            recovering=false;
            delivery.submit(output,[&](const uint8_t *b){
                if(send(b,kScreenReportBytes))return true;
                // A move has no edges. Retry it once before NativeDelivery
                // falls back to lifting every slot, including held fingers.
                if(held && b==output.report[0] && send(b,kScreenReportBytes))return true;
                recovering=true;
                return false;
            });
        }
        if(n>=2)GaokunTouchStats::bump(gTouch.two);
        GaokunTouchStats::set(gTouch.peak,router.maxFingers);
        GaokunTouchStats::set(gTouch.down,router.downs);
        GaokunTouchStats::set(gTouch.up,router.ups);
        GaokunTouchStats::set(gTouch.cancel,router.cancels);
        GaokunTouchStats::set(gTouch.palms,router.palms);
    }
};
}
