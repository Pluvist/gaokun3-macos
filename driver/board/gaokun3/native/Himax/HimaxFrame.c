// SPDX-License-Identifier: GPL-2.0-only
// Frame integrity and solver order from gaokun3-dev/linux 63f4921e,
// drivers/input/touchscreen/himax-spi-core.c. The stream has a trailing
// scratch area which is not part of the 5060-byte master checksum.
#include <stdbool.h>
#include "HimaxFrame.h"
#include "hx-algo.h"
_Static_assert(HX_PIXELS==2400 && HIMAX_MAX_TOUCH==10,"HX83121A frame changed");
size_t gk_hx_state_size(void) {return sizeof(struct hx_algo);}
void gk_hx_begin(void *state) {
    memset(state,0,sizeof(struct hx_algo));
    hx_algo_init_defaults(state);
}
#if GK3_MAIN
// A scan gap breaks tracking continuity, including a half-debounced DOWN.
// Retain the adaptive baseline: relearning it under a held finger hides it.
void gk_hx_clear_contacts(void *state) {
    struct hx_algo *a=state;
    memset(a->tracks,0,sizeof(a->tracks));
    a->touch_active=false;
    a->gk_split_gaps=0;
    a->gk_cancel.id=0;
    hx_hand_reset(a);
}
bool gk_hx_held_only(const void *state) {
    const struct hx_algo *a=state;
    bool held=false;
    for(unsigned i=0;i<HIMAX_MAX_TOUCH;++i) {
        const struct hx_track *t=&a->tracks[i];
        if(!t->active || t->debounce || t->palm)continue;
        if(!t->missed)return false;
        held=true;
    }
    return held;
}
#endif
bool gk_hx_starting(const void *state) {
    const struct hx_algo *a=state;
    if(!a || a->touch_active)return false;
    for(unsigned i=0;i<HIMAX_MAX_TOUCH;++i)
        if(a->tracks[i].active && !a->tracks[i].palm)return true;
    return false;
}
bool gk_hx_frame_quiet(const void *state) {
    const struct hx_algo *a=state;
    if(!a || a->fw_finger || a->zone_count!=0 || a->touch_active || a->touch_start_frames!=0)
        return false;
    for(unsigned i=0;i<HIMAX_MAX_TOUCH;++i)
        if(a->tracks[i].active)return false;
    return true;
}
unsigned gk_hx_set_interval(void *state,uint64_t ns) {
    struct hx_algo *a=state;
    if(!ns) {a->filter_rate_hz=0;return 0;}
    // Integer Hz for the existing Linux velocity and both low-pass stages.
    // A ready indication just after a guard read cannot raise the IC rate.
    const uint64_t hz=(1000000000ULL+ns/2)/ns;
    a->filter_rate_hz=hz>120?120:hz?(int)hz:1;
    return (unsigned)a->filter_rate_hz;
}
int gk_hx_frame_hash(const uint16_t *frame, size_t length, uint64_t *hashOut) {
    if (!frame || length != 5132 || frame[0] != 0xa55a) return -1;
    uint32_t sum = 0;
    uint64_t h = 14695981039346656037ULL;
    for (unsigned i = 1; i < 2 + HX_PIXELS + 128; ++i) {
        const uint16_t w = frame[i];
        sum += w;
        h ^= (uint64_t)w;
        h *= 1099511628211ULL;
    }
    if (!sum || (sum & 0xffff)) return -2;
    if (hashOut) *hashOut = h;
    return 0;
}
#if GK3_MAIN
// A weak centroid can disappear one scan before the first empty firmware
// report. Count that first empty report as a single miss on a moving tip.
// Only an established sole finger qualifies. A second empty frame releases
// it, as does the ordinary two-frame lift from an uninterrupted drag.
static bool gk_hx_drag_gap(const struct hx_algo *a) {
    if(!a->touch_active || a->gk_cancel.id || a->track_fw_lost_frames!=1 ||
       (a->palm_seen && a->palm_seen_seq==a->frame_seq))return false;
    bool one=false;
    for(unsigned i=0;i<HIMAX_MAX_TOUCH;++i) {
        const struct hx_track *t=&a->tracks[i];
        if(!t->active)continue;
        if(one || t->palm || t->debounce || t->anchored || t->missed!=1)return false;
        one=true;
    }
    return one;
}
#endif
static int decode_frame(void *state,const uint16_t *frame,size_t length,
                        struct GkContact contacts[10],bool desktop) {
    if(!state || !frame || !contacts || length!=5132 || frame[0]!=0xa55a)return -1;
    uint32_t sum=0;
    for(unsigned i=1;i<2+HX_PIXELS+128;++i)sum+=frame[i];
    if(!sum || (sum & 0xffff))return -2;
    const uint16_t *fw=frame+2+HX_PIXELS;
    if(fw[6])return -3;
    struct hx_algo *a=state;
#if GK3_MAIN
    const bool priorFinger=a->fw_finger;
#else
    (void)desktop;
#endif
    a->fw_finger=(fw[54]&255)!=255 || (fw[55]&255)!=255;
    hx_preprocess_frame(a,frame+2);
    hx_detect_macro_zones(a);
    hx_reject_palms(a);
    hx_hand_update(a);
    hx_detect_peaks(a);
    hx_hand_filter(a);
    struct input_mt_pos pos[HIMAX_MAX_TOUCH]={0};
    int n=0;
    hx_expand_and_resolve(a,pos,&n);
    if(n<0 || n>HIMAX_MAX_TOUCH)return -4;
#if GK3_MAIN
    const bool bridge=desktop && priorFinger && !a->fw_finger && !n && gk_hx_drag_gap(a);
    if(bridge)a->track_fw_lost_frames=2;
#endif
    hx_track_contacts(a,pos,n);
#if GK3_MAIN
    if(bridge)a->track_fw_lost_frames=1;
#endif
    if(!a->touch_active) {
        // Only matches age a track. Two unrelated spikes (or a spike
        // reclassified as a palm) must not confirm each other's DOWN.
        bool aged=false;
        for(unsigned i=0;i<HIMAX_MAX_TOUCH;++i) {
            const struct hx_track *t=&a->tracks[i];
            if(t->active && !t->debounce && !t->palm && t->age>=a->track_start_debounce) {
                aged=true;
                break;
            }
        }
        if(!aged)return 0;
    }
    bool stationary=true, pending=false;
    n=0;
    for(unsigned i=0;i<HIMAX_MAX_TOUCH;++i) {
        const struct hx_track *t=&a->tracks[i];
        if(!t->active)continue;
        if(t->debounce) {pending=true;continue;}
        if(t->palm || t->missed || !t->anchored)stationary=false;
        s32 x,y;
        hx_track_report_pos(a,t,&x,&y);
        // DT inverts X then swaps to panel coordinates. The board rotates
        // GOP clockwise; invert that mapping to return landscape pixels.
        contacts[n++]=(struct GkContact){2559-clamp_val(x,0,2559),1599-clamp_val(y,0,1599),(int)i+1,t->palm,t->missed!=0};
        if(t->palm && a->touch_active) {
            a->gk_cancel.id=i+1;
            a->gk_cancel.x=contacts[n-1].x;
            a->gk_cancel.y=contacts[n-1].y;
        }
    }
    // Permit one missing scan in a tentative neighbor (down, gap, down,
    // down), but never assemble three isolated peaks into another DOWN.
    // All reported fingers must still be present and stationary.
    const uint16_t gaps=a->gk_split_gaps;
    a->gk_split_gaps=0;
    if(n && stationary && pending) {
        for(unsigned i=0;i<HIMAX_MAX_TOUCH;++i) {
            struct hx_track *t=&a->tracks[i];
            if(!t->active || !t->debounce || t->palm)continue;
            const unsigned bit=1u<<i;
            // Two consecutive misses also expire a pair of initial
            // hits. Otherwise hit,hit,gap,gap,hit would bypass debounce.
            const bool had_gap=t->age==2 && (gaps&bit);
            if(t->missed>1 || (had_gap && t->missed))
                memset(t,0,sizeof(*t));
            else if((t->age==1 && t->missed) || had_gap)
                a->gk_split_gaps|=bit;
        }
    }
    // Linux retires a cancelled track after one report. Both HID routes
    // unblock on zero, even if the palm is still down or a survivor is
    // debouncing. Repeat only the palm marker until a real empty scan.
    if(!n && a->gk_cancel.id) {
        if(pending || (a->palm_seen && a->palm_seen_seq==a->frame_seq))
            contacts[n++]=(struct GkContact){a->gk_cancel.x,a->gk_cancel.y,a->gk_cancel.id,true,false};
        else a->gk_cancel.id=0;
    }
    a->touch_active=n!=0;
    return n;
}

int gk_hx_decode(void *state,const uint16_t *frame,size_t length,struct GkContact contacts[10]) {
    return decode_frame(state,frame,length,contacts,false);
}
#if GK3_MAIN
int gk_hx_decode_desktop(void *state,const uint16_t *frame,size_t length,struct GkContact contacts[10]) {
    return decode_frame(state,frame,length,contacts,true);
}
#include "GaokunPenMaster.h"
// linux-patches 023f5d7 input/0029 and EGoTouchRev 6365e32 BuildStylus.
// The pinned tracker leaves frame[] intact after hx_preprocess_frame.
int gk_hx_decode_master(void *state, const uint16_t *frame, size_t length,
                        struct GkContact contacts[10], uint64_t us, uint32_t seq,
                        struct GkHxMaster *out) {
    _Static_assert(HX_ROWS == 40 && HX_COLS == 60, "master sensor changed");
    const int rc = gk_hx_decode(state, frame, length, contacts);
    if (!out) return rc;
    out->seq = 0;
    if (rc < 0 || !seq) return rc;

    const struct hx_algo *a = state;
    for (unsigned r = 0; r < HX_ROWS; ++r) {
        uint64_t bits = 0;
        for (unsigned c = 0; c < HX_COLS; ++c)
            if (a->frame[r][c] >= a->macro_threshold)
                bits |= 1ULL << c;
        out->touched[r] = bits;
    }
    out->noise = frame[2 + HX_PIXELS + 24];
    out->us = us;
    out->seq = seq;
    return rc;
}
#endif
