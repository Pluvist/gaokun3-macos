// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace gkpen {
// Huawei 12d1:10b8, interface 0, collection 1. EGoTouchRev's
// PenPressurePacketParser and both gk3pend implementations agree on
// 55 freq1 freq2 and four LE16 samples (newest at bytes 9..10). EGoTouchRev
// divides Raw14Bit16382 by four before capping at 4095. IF0 alone cannot
// select the range. Keep all slots raw, including zero and repeated values.
// gk3pend observes 10-17 ms between reports with gaps of 50+ ms. The slots
// are not timestamps or independent SPI20 position / proximity events.
constexpr unsigned reportId=0x55, minBytes=11, maxBytes=64, descriptorLimit=256;

struct PressureDescriptor {
    uint8_t bytes[descriptorLimit]{};
    unsigned length=0,reportBytes=0;

    // gk3pend identifies the first vendor application by page FF0A and ID 55.
    // Keep its original input items, never the rest of the composite HID
    // descriptor (which can also describe a mouse, consumer keys and outputs).
    bool select(const uint8_t *d,unsigned n) {
        length=reportBytes=0;
        if(!d || n<9 || n>descriptorLimit || d[0]!=0x06 || d[1]!=0x0a || d[2]!=0xff)
            return false;
        unsigned size=0,count=0,bits=0,end=0;
        bool usage=false,application=false,id=false,tail=false;
        for(unsigned pos=3;pos<n;) {
            const uint8_t tag=d[pos++];
            const unsigned width=(tag&3)==3?4:tag&3;
            if(width>n-pos)return false;
            if(tag==0xc0) {
                if(!end || bits%8 || bits/8<minBytes-1 || !separateInputs(d+pos,n-pos))
                    return false;
                for(unsigned i=0;i<end;++i)bytes[i]=d[i];
                bytes[end]=0xc0;
                length=end+1;
                reportBytes=1+bits/8;
                return true;
            }
            // Preserve Logical Minimum / Maximum, including 32-bit encodings.
            // These globals do not change the identity or size of any field.
            if((tag&0xfc)==0x14 || (tag&0xfc)==0x24) {
                if(!width)return false;
                pos+=width;
                continue;
            }
            // No extended (cross-page) usages, nested collections, long
            // items or global stack. Only a flat vendor input is supported.
            if(!width || width>2)return false;
            const unsigned value=d[pos] | (width==2?unsigned(d[pos+1])<<8:0);
            pos+=width;
            switch(tag&0xfc) {
            case 0x08:
                if(usage && !application)return false;
                usage=true;
                break;
            case 0xa0:
                if(!usage || application || tag!=0xa1 || value!=1)return false;
                application=true;
                usage=false;
                break;
            case 0x84:
                if(!application || id || tag!=0x85 || value!=reportId)return false;
                id=true;
                break;
            case 0x74: if(!value || value>32)return false; size=value; break;
            case 0x94: if(!value || value>(maxBytes-1)*8)return false; count=value; break;
            case 0x80:
                if(!id || tail || !size || !count || size*count>(maxBytes-1)*8-bits)
                    return false;
                if(value&1) {
                    if(bits<(minBytes-1)*8)return false; // only trailing padding
                } else {
                    // A vendor byte buffer can be longer than the known prefix.
                    // Split fields must describe the two bytes and four LE16
                    // slots, with no separate status input after the slots.
                    const bool byteField=size==8 && (value==2 || value==0x102); // absolute or buffered
                    const bool slotField=size==16 && value==2 && bits>=16 && bits%16==0;
                    if(!usage || (!byteField && !slotField) ||
                       (bits && bits+size*count>(minBytes-1)*8))return false;
                }
                bits+=size*count;
                end=pos;
                usage=false;
                break;
            case 0x90: case 0xb0: // omit trailing Output / Feature items
                if(!end)return false;
                tail=true;
                break;
            default: return false;
            }
        }
        return false;
    }

    template<class Send> bool deliver(const uint8_t *packet,unsigned n,const Send &send) const {
        if(!length || !packet || n<reportBytes || n>maxBytes || packet[0]!=reportId)
            return false;
        return send(packet,reportBytes); // discard any USB transfer padding
    }

private:
    // IF0 also has vendor 10, mouse 04 and consumer 0f reports. Report ID
    // is global across End Collection. A second Input on 55 would extend
    // the same wire report, invalidating the extracted descriptor's length.
    static bool separateInputs(const uint8_t *d,unsigned n) {
        unsigned depth=0,pushed=0;
        // Only membership in ID 55 matters here. A 256-byte descriptor
        // holds at most 128 Push/Pop pairs. Keep one bit per saved ID.
        uint64_t low=0,high=0;
        bool pressure=true;
        for(unsigned pos=0;pos<n;) {
            const uint8_t tag=d[pos++];
            const unsigned width=(tag&3)==3?4:tag&3;
            if(width>n-pos || (pos+width==n && tag!=0xc0 && tag!=0xb4))return false;
            switch(tag&0xfc) {
            case 0xa4:
                if(tag!=0xa4 || pushed>=128)return false;
                high=(high<<1)|(low>>63);
                low=(low<<1)|unsigned(pressure);
                ++pushed;
                break;
            case 0xb4:
                if(tag!=0xb4 || !pushed)return false;
                --pushed;
                pressure=(low&1)!=0;
                low=(low>>1)|(high<<63);
                high>>=1;
                break;
            case 0x84:
                if(tag!=0x85 || !d[pos])return false;
                pressure=d[pos]==reportId;
                break;
            case 0xa0:
                if(tag!=0xa1)return false;
                ++depth;
                break;
            case 0xc0:
                if(tag!=0xc0 || !depth)return false;
                --depth;
                break;
            case 0x80:
                if(pressure)return false;
                [[fallthrough]];
            case 0x90: case 0xb0:
                if(!depth || !width)return false;
                break;
            default:
                // Skip short locals and globals only.
                const unsigned type=tag&0x0c;
                if(!width || tag>=0xa4 || (type!=0x04 && type!=0x08))return false;
            }
            pos+=width;
        }
        return depth==0 && pushed==0;
    }
};
}
