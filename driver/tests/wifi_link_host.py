# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline replay of controller publication, link quality and IPCR burst handling."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "board/gaokun3/package/GaokunClockEthernet.cpp"
NATIVE = ROOT / "board/gaokun3/native"
PORT = ROOT / "tools/_lib/wifi/port.py"


def harness(s):
    def part(start,end):
        return s[s.index(start):s.index(end,s.index(start))]
    return r"""
#include <cassert>
#include <cerrno>
#include <cstdio>
using UInt32=unsigned;
using IOReturn=int;
using IONetworkInterface=int;
using mbuf_t=int*;
constexpr int kIOReturnSuccess=0,kIONetworkLinkValid=1,kIONetworkLinkActive=2,kIOReturnOutputDropped=99;
static bool gAth=true;
static unsigned live,enabled,athTx;
static void (*interleave)();
static int state,calls,depth,maxDepth,drops;
static int freed,consumed;
namespace gkwlan { void bump(unsigned& x){++x;} }
static int sendFrame(mbuf_t p){ assert(++*p==1); ++consumed; return ENOBUFS; }
static int (*gWifiOutput)(mbuf_t)=sendFrame;
""" + part('static bool online()', 'static unsigned enqueue(') + r"""
struct Controller {
    bool wireless=true;
    static void freePacket(mbuf_t p){ assert(++*p==1); ++freed; }
    static unsigned enqueue(mbuf_t){ assert(false); return 0; }
    static const void *getSelectedMedium(){return &state;}
    static void setLinkStatus(int link,const void *medium){
        ++calls;
        if(++depth>maxDepth)maxDepth=depth;
        if(interleave){auto f=interleave; interleave=nullptr; f();}
        assert(bool(link&2)==bool(medium));
        state=link;
        drops+=link==1;
        --depth;
    }
""" + part('    void publishStationLink(', '    bool receive(').replace(' override','') + r"""
} c;
static int countdown;
static void nestedEnable() {
    if(--countdown>0)interleave=nestedEnable;
    c.enable(nullptr);
}
int main(){
    c.enable(nullptr);
    assert(!online() && !calls);
    c.stationLink(true);
    assert(online() && state==3 && calls==1);
    gWifiOutput=nullptr;
    int unattached=0;
    assert(c.outputPacket(&unattached,nullptr)==ENETDOWN && unattached==1 && !athTx && freed==1);
    freed=0;
    gWifiOutput=sendFrame;
    int pkt=0;
    assert(c.outputPacket(&pkt,nullptr)==ENOBUFS && pkt==1 && consumed==1 && freed==0);
    c.disable(nullptr);
    interleave=[](){ c.stationLink(false); };
    c.enable(nullptr);
    assert(!online());
    int blocked=0;
    for(int i=0;i<256;++i){
        int m=0;
        if(c.outputPacket(&m,nullptr)==ENETDOWN)++blocked;
        assert(m==1);
    }
    assert(blocked==256 && freed==256 && consumed==1 && athTx==1);
    const bool stale=(state!=1);
    printf("drop during enable: published=%d live=%u blocked=%d freed=%d\n",state,live,blocked,freed);
    c.stationLink(true);
    int resumed=0;
    assert(c.outputPacket(&resumed,nullptr)==ENOBUFS && resumed==1 && athTx==2);
    assert(state==3 && online());
    interleave=[](){ c.stationLink(true); };
    c.stationLink(false);
    const bool lostReconnect=(state!=3);
    assert(online());
    printf("reconnect during drop: published=%d live=%u\n",state,live);

    calls=drops=maxDepth=0;
    interleave=[](){ for(int i=0;i<2048;++i)c.stationLink(i%2==1); };
    c.enable(nullptr);
    assert(online() && state==3 && drops>0);
    printf("2048 transitions within one replay: publishes=%d drops=%d depth=%d\n",calls,drops,maxDepth);
    const bool merged=calls==3 && drops==1 && maxDepth==1;
    calls=drops=maxDepth=0;
    countdown=64;
    interleave=nestedEnable;
    c.enable(nullptr);
    interleave=nullptr;
    printf("re-enter on every publish (cap 64): publishes=%d depth=%d\n",calls,maxDepth);
    assert(state==3 && !drops && online());
    const bool reentered=maxDepth>1;
    assert(reentered ? (calls==65 && maxDepth==65) : calls==1);
    c.stationLink(false);
    assert(!online() && state==1);
    c.stationLink(true);
    assert(online() && state==3);
    // Legacy w6 and identity-only modes must retain their original enable semantics.
    gAth=false;
    calls=0;
    c.disable(nullptr);
    assert(!online());
    c.enable(nullptr);
    assert(online() && state==3 && calls==1);
    c.disable(nullptr);
    c.wireless=false;
    c.enable(nullptr);
    assert(!online() && calls==1);
    int local=0;
    assert(c.outputPacket(&local,nullptr)==kIOReturnOutputDropped && local==1);
    return stale | (lostReconnect<<1) | (reentered<<2) | ((!merged)<<3);
}
"""

def replay(port):
    # Use the literal emitted by adapt_net. Do not import the build/export helpers.
    head = '    post_new = """'
    start = port.index(head + 'void refresh_link_quality() {') + len(head)
    quality = port[start:port.index('""" + post_old', start)]
    template = Path(__file__).with_name("wifi_link_replay.cpp.in").read_text(encoding="utf-8")
    assert template.count("@QUALITY@") == 1
    return template.replace("@QUALITY@", quality)


def run(td, name, body, native=NATIVE):
    cpp = Path(td) / (name + ".cpp")
    exe = cpp.with_suffix(".exe")
    cpp.write_text(body, encoding="utf-8")
    subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    "-O1", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-fno-exceptions", "-fno-rtti", "-I", native, cpp, "-o", exe], check=True)
    subprocess.run([exe], check=True, timeout=15)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as td:
        run(td, "link", harness(SOURCE.read_text(encoding="utf-8")))
        run(td, "replay", replay(PORT.read_text(encoding="utf-8")))
