// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "PianoTouch/TouchGesture.h"
#include "GaokunTouchStats.h"

// Input coordinates are normalized to the existing Gaokun I2C bridge.
// Rotate once, at the sensor, before mapping into gesture pixels.
namespace gaokun {
inline int project(unsigned value, unsigned maximum, int extent, bool invert = false) {
    if (!maximum) return 0;
    if (value > maximum) value = maximum;
    return int(uint64_t(invert ? maximum - value : value) * unsigned(extent - 1) / maximum);
}
inline void orient(unsigned rot, unsigned x, unsigned y, unsigned mx, unsigned my, int &sx, int &sy) {
    sx = rot & 1 ? project(y, my, 30480, rot == 1) : project(x, mx, 30480, rot == 2);
    sy = rot & 1 ? project(x, mx, 20320, rot == 3) : project(y, my, 20320, rot == 2);
}

class TouchPointer {
    pianotouch::Gesture gesture{};
    pianotouch::PointerDelivery delivery{};
    int w = 2560, h = 1600;
    int dragSlop = 32;
    enum class Motion : uint8_t { still, fine, drag };
    Motion motion=Motion::still;
    bool direct=false, pairCanTap=false;
    // A nonzero mask waits for no tips and no masked palms. Cancellation
    // still waits for every track, even one that changes classification.
    static constexpr unsigned allPalms=~0u;
    unsigned liftMask=0, dragPeers=0, routedTips=0;
    int landX=0,landY=0,px=0,py=0;
    uint8_t owner=0, survivor=0;
    uint64_t startMs=0;
    struct Point { int x,y; };
    Point pairStart[2]{};
    Point previous{}, travel{};
    uint64_t xMs=0,yMs=0;

    // Keep the normal slop for isolated shifts. As in HimaxDrag, look for
    // ten pixels of sustained motion and break the run on a 70 ms pause.
    // Limiting each step to four pixels requires at least three real moves.
    bool fineDrag(int x,int y,uint64_t ms) {
        const int dx=x-previous.x,dy=y-previous.y;
        if (!dx && !dy) return false;
        previous={x,y};
        if (dx*dx+dy*dy>4*4) {
            travel={};
            xMs=yMs=ms;
            return false;
        }
        auto advance=[ms](int &run,uint64_t &last,int step,int offset) {
            if (!step) return false;
            const auto gap=ms-last;
            last=ms;
            if (!gap || gap>=70) {
                run=0;
                return false;
            }
            if (run*step<0) run=0;
            run+=step;
            return (run>=10 && offset>=10) || (run<=-10 && offset<=-10);
        };
        return advance(travel.x,xMs,dx,x-landX) || advance(travel.y,yMs,dy,y-landY);
    }

    // SPI already truncated panel pixels into the I2C bridge range. Round
    // the inverse once so even a one-pixel drag step survives that round trip.
    static int pixel(int value, int maximum, int extent) {
        if (value<=0) return 0;
        if (value>=maximum) return extent-1;
        return (value*(extent-1)+maximum/2)/maximum;
    }

public:
    void configure(bool landscape, bool desktopDrag=false) {
        w = landscape ? 2560 : 1600;
        h = landscape ? 1600 : 2560;
        // A short I2C tap can have only one contact report and one lift.
        gesture.cfg.minFrames = 1;
        gesture.cfg.slopPx = 32;
        gesture.cfg.doubleTapPx = 28;
        // The desktop mouse path has already passed the Himax anchor.
        // Avoid a second 32 px dead zone at the title bar. Leave two-finger
        // tap and scroll thresholds independent of this single-tip threshold.
        dragSlop = desktopDrag ? 6 : gesture.cfg.slopPx;
    }

    template<class Send>
    bool flushRelease(const Send &send) {
        return delivery.flush(send);
    }

    bool waitingForLift() const { return liftMask!=0; }

    bool routeHeld(int id, bool &palm) const {
        if (id<1 || unsigned(id)>pianotouch::kMaxTracks) return false;
        const unsigned bit=1u<<id;
        // A cancelled gesture still needs a real lift. Only visible tips
        // may bridge a miss, even when another finger keeps the route busy.
        if (waitingForLift() || (routedTips & bit)) return true;
        // A hidden drag peer must still guard the owner's lift. Forward
        // only its palm marker, never an extra finger or a new press.
        if (!direct || !(dragPeers & bit)) return false;
        palm=true;
        return true;
    }

    template<class Send>
    void frame(unsigned n, const int *ids, const int *xs, const int *ys,
               uint64_t ms, bool cancelled, const Send &send, unsigned palms=0) {
        using namespace pianotouch;
        if (liftMask) {
            if (!n) {
                if (!palms) liftMask=0;
                // A lifted peer's slot can be reused by an unrelated palm.
                else if (liftMask!=allPalms) liftMask &= palms;
            }
            return;
        }
        // SPI omits palms from the pointer coordinates. A followed ID that
        // turns palm must cancel and stay suppressed until all tracks lift,
        // even if the solver calls it a finger again on the very next scan.
        for (unsigned id=1; palms && id<=kMaxTracks; ++id) {
            if ((palms & (1u<<id)) &&
                (direct ? id==owner : detail::following(gesture,uint8_t(id)))) {
                cancelled=true;
                break;
            }
        }
        // Three fingers cancel even an established drag. Never transfer a
        // held button to whichever contact survives a malformed frame.
        GestureContact contacts[2];
        routedTips=0;
        if (n>2) cancelled=true;
        for (unsigned i = 0; i < n && !cancelled; ++i) {
            // The gesture engine reserves ID 0 for "no second contact".
            if (ids[i] < 0 || ids[i] >= 255) { cancelled = true; break; }
            const auto id = uint8_t(ids[i] + 1);
            if (id<=kMaxTracks) routedTips |= 1u<<id;
            for (unsigned j = 0; j < i; ++j) if (contacts[j].id == id) cancelled = true;
            contacts[i] = {id, false, pixel(xs[i],30479,w), pixel(ys[i],20319,h), 1};
        }
        if (!cancelled && gesture.mode==GestureMode::two) {
            // Crossed IDs can retain the exact same centroid and spread.
            // Check each track against its own landing, including after the
            // first lift. Disarm the tap without blocking a scroll or pinch.
            for (unsigned i=0; pairCanTap && i<n; ++i) {
                const auto &c=contacts[i];
                const auto &p=pairStart[c.id==gesture.id1 ? 0 : 1];
                if (detail::dist2(c.x,c.y,p.x,p.y)>detail::sq(gesture.cfg.slopPx))
                    pairCanTap=false;
            }
            if (pairCanTap && n==2) {
                // A close pair can trade places inside both tap radii. Require
                // each ID to cross the original bisector and their relative
                // travel along the landing axis to exceed slop. Common drift
                // cancels. Compare squared projections to avoid a square root.
                const unsigned first=contacts[0].id==gesture.id1 ? 0 : 1;
                const auto &a=contacts[first], &b=contacts[1-first];
                const auto &p=pairStart[0], &q=pairStart[1];
                const int dx=q.x-p.x, dy=q.y-p.y;
                const auto span2=detail::sq(dx)+detail::sq(dy);
                const int towardB=(a.x-p.x)*dx+(a.y-p.y)*dy;
                const int towardA=(q.x-b.x)*dx+(q.y-b.y)*dy;
                if (2*towardB>span2 && 2*towardA>span2 &&
                    detail::sq(towardA+towardB)>detail::sq(gesture.cfg.slopPx)*span2)
                    pairCanTap=false;
            }
            if (n<2 && !pairCanTap) cancelled=true;
            else if (n==1) {
                if (!gesture.lifting) survivor=contacts[0].id;
                else if (survivor!=contacts[0].id) cancelled=true;
            } else if (n==2 && gesture.lifting) cancelled=true;
        }
        if (cancelled && (n || palms)) liftMask=allPalms;
        // D33's gesture tap emitted both button edges in the lift packet.
        // Send the down at contact time and the up at physical lift. Anchor
        // jitter to the original hit until sustained motion or a slop crossing.
        auto post=[&](uint8_t buttons,int x,int y) {
            delivery.submit(PointerReport{buttons,x,y,0,0,0},w,h,false,send);
            // A failed DOWN or drag queues an UP (possibly already flushed).
            // Subsequent motion must not start a fresh click mid-contact.
            if (buttons && (delivery.buttons!=buttons || delivery.releaseBytes)) {
                direct=false;
                liftMask=allPalms;
                GaokunTouchStats::bump(gTouch.cancel);
            }
        };
        const bool wasDirect=direct;
        if (direct) {
            unsigned at=0;
            if (!cancelled) while (at<n && contacts[at].id!=owner) ++at;
            if (cancelled || at==n) {
                post(0,px,py);
                GaokunTouchStats::bump(cancelled?gTouch.cancel:
                                       (motion==Motion::still?gTouch.taps:gTouch.drags));
                GaokunTouchStats::set(gTouch.heldMs,uint32_t(ms-startMs));
                // With no surviving tips, only former drag peers hidden
                // in the palm mask can reappear as a second press. A wrist
                // that was never a tip must not block the next gesture.
                if (!cancelled) liftMask=n ? allPalms : (dragPeers & palms);
                direct=false;
                return;
            }
            // Evaluate the original owner's motion on *this* sample. A peer
            // arriving exactly on the threshold crossing must not generate
            // a spurious button-up during a desktop window drag.
            if (dragSlop < gesture.cfg.slopPx && motion!=Motion::drag &&
                detail::dist2(contacts[at].x,contacts[at].y,landX,landY)>detail::sq(dragSlop))
                motion=Motion::drag;
            if (n>=2 && motion!=Motion::drag) {
                post(0,px,py);
                GaokunTouchStats::bump(gTouch.two);
                direct=false;
            } else {
                // A new peer can join while an earlier one is still a palm.
                // Forget IDs absent from both lists before they are reused.
                dragPeers &= palms;
                if (n==2 && contacts[1-at].id<=kMaxTracks)
                    dragPeers |= 1u<<contacts[1-at].id;
                const int x=contacts[at].x,y=contacts[at].y;
                if (motion!=Motion::drag &&
                    detail::dist2(x,y,landX,landY)>detail::sq(dragSlop))
                    motion=Motion::drag;
                else if (motion==Motion::still && fineDrag(x,y,ms))
                    motion=Motion::fine;
                if (motion!=Motion::still && (px!=x || py!=y)) {px=x;py=y;post(kButtonLeft,x,y);}
                return;
            }
        }
        if (!cancelled && gestureIdle(gesture) && n==1) {
            direct=true;
            motion=Motion::still;
            owner=contacts[0].id;
            dragPeers=0;
            landX=px=contacts[0].x;
            landY=py=contacts[0].y;
            previous={px,py};
            travel={};
            startMs=xMs=yMs=ms;
            GaokunTouchStats::bump(gTouch.direct);
            post(0,px,py);
            post(kButtonLeft,px,py);
            return;
        }
        GestureOut out;
        if (!cancelled && gestureIdle(gesture) && n==2) {
            // Both IDs already qualify (minFrames=1). Starting in "one"
            // loses the first scroll delta and can click on the next lift.
            gesture.id1=contacts[0].id;
            gesture.downMs=gesture.lastMs=ms;
            detail::enterTwo(gesture,out,contacts[0],contacts[1]);
            pairCanTap=!wasDirect; // A staggered landing already sent a left click.
            if (wasDirect) {
                // Keep the last direct position. Only centroid deltas drive
                // scrolling; don't send enterTwo's move to the midpoint.
                gesture.px=px;
                gesture.py=py;
                return;
            }
            for (unsigned i=0; i<2; ++i) pairStart[i]={contacts[i].x,contacts[i].y};
        } else if (cancelled) gestureCancel(gesture, out, ms);
        else gestureUpdate(gesture, contacts, n, ms, out);
        if (gesture.mode==GestureMode::inert) {
            // A surviving finger may turn into a palm, which SPI omits
            // from contacts. Only a scan with both lists empty ends it.
            gestureAbandon(gesture);
            liftMask=allPalms;
        }
        for (unsigned i = 0; i < out.n; ++i)
            delivery.submit(out.r[i], w, h, false, send);
    }
};
}
