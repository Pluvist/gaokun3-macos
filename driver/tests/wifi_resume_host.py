# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline power, notification and menu scan replay. Supply the local GTS package directory."""
import argparse
import ast
import os
from pathlib import Path
import subprocess
import tempfile


def adapted(port, package):
    tree = ast.parse(port.read_text(encoding="utf-8"))
    tree.body = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                 and node.name in ("adapt_net", "_guard_join_events")]
    def require(ok, message):
        if not ok:
            raise AssertionError(message)
    ns = {"require": require}
    exec(compile(tree, "port.py", "exec"), ns)
    return ns["adapt_net"]((package / "Gts8WifiNet.cpp").read_text(encoding="utf-8"))


def harness(net):
    def part(a, b):
        start = net.index(a)
        return net[start:net.index(b, start)]
    state = part("unsigned gScanCursor", "// When the channels")
    events = part("// ---- what the module tells us", "void on_connect_done")
    quality = part("void refresh_link_quality()", "// link state for")
    link = part("void post_link(bool up)", "\n}") + "\n}\n"
    power = net[net.index('extern "C" int gaokun_wifi_set_power(bool want, bool replay) {'):]
    start = part("      // The held results are asked for:", "    case kAssociate:")
    return r"""
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "WifiScanPolicy.h"
using u8=uint8_t;
using u32=uint32_t;
enum { NW_STA_OFF, NW_STA_IDLE, NW_STA_AUTH=3, NW_STA_UP=5 };
enum { kScanTypeCached=3,kEvPowerChanged=1,kEvLinkChanged=2,kEvScanDone=10,kEvScanCacheUpdated=15 };
enum { KEV_VENDOR_APPLE, kMillisecondScale };
struct nw_wifi_status { int state,signal_dbm; };
static nw_wifi_status raw{NW_STA_IDLE,-60};
static struct { unsigned scans; } nw_wifi_stats{};
static unsigned gResultsShown,depth,done,submitted,wakes,held=1;
static int gLock,gIf=1,lastQuality;
static bool gPower=true,gUserJoin,gLinkSuppressed;
static bool merged,completedInline,ackOnly;
static uint64_t ticks=100000,gLinkUpMs,completion,serial;
static sheng_wifi_air gAir;
static void lck_mtx_lock(int) { assert(depth==0); ++depth; }
static void lck_mtx_unlock(int) { assert(depth==1); --depth; }
static void nw_wifi_status_get(nw_wifi_status *s) { *s=raw; }
static uint64_t nw_wifi_scan_completion_v1() { return completion; }
static int nw_wifi_bss_count() { return held; }
struct nw_bss_info { uint32_t age_ms; uint8_t ssid_len=1, ssid[32]={'x'}; };
static int nw_wifi_bss_get(int index, nw_bss_info *out) {
    assert(depth == 1 && static_cast<unsigned>(index) < held);
    out->age_ms = 0;
    return 0;
}
static uint64_t continuous_ms() { return ticks; }
static void log(int,const char *,...) {}
static void sheng_wifi_wake() { ++wakes; }
static void sheng_ethernet_wifi_link(bool) { assert(!depth); }
static int ifnet_set_link_quality(int i,int q) { assert(!depth && i==gIf); lastQuality=q; return 0; }
struct kev_msg {
    unsigned vendor_code,kev_class,kev_subclass,event_code;
    struct { size_t data_length; void *data_ptr; } dv[2];
};
static int sheng_kev_post(kev_msg *m) {
    assert(!depth);
    if (m->event_code==kEvScanDone) ++done;
    return 0;
}
using thread_call_param_t=void*;
using thread_call_t=void(*)(void*,void*);
struct Timer { thread_call_t fn; void* arg; uint64_t at; };
static Timer timer;
static thread_call_t thread_call_allocate(thread_call_t fn,void*) { return fn; }
static void clock_interval_to_deadline(unsigned ms,int,uint64_t *at){ *at=ticks+ms; }
static void thread_call_enter1_delayed(thread_call_t fn,void *arg,uint64_t at) {
    assert(depth && fn); timer={fn,arg,at};
}
static int nw_wifi_scan_request_v1(uint64_t *ticket,const u8*,size_t,const u32*,unsigned) {
    assert(depth && gPower);
    if (merged) { assert(*ticket==serial); return 1; }
    if (ackOnly) { *ticket=++serial; return 1; }
    if (completedInline) ++nw_wifi_stats.scans;
    *ticket=++serial; ++submitted; return 0;
}
""" + state + quality + link + events + r"""
static bool prepare_disconnect(bool &) { assert(depth); advance_join_generation(); return true; }
static void publish_disconnect(bool) { post_link(false); post_event(kEvLinkChanged,nullptr,0); }
static void nw_wifi_power(bool on) { assert(depth); raw.state=on?NW_STA_IDLE:NW_STA_OFF; }
""" + power + r"""
static int request(unsigned freq, unsigned scanType=0) {
    unsigned frequencies=!!freq;
    nw_wifi_status st{}; nw_wifi_status_get(&st);
    const u8 *ssid=nullptr; size_t ssidLength=0;
    u32 mhz[1]={freq};
    {
""" + start + r"""
}
static void complete(uint64_t ticket, bool fresh) {
    if (fresh) ++nw_wifi_stats.scans;
    completion=ticket; on_scan_done();
}
static void up() {
    raw.state=NW_STA_UP; post_link(true); post_event(kEvLinkChanged,nullptr,0);
    assert(lastQuality==100);
}
enum Scenario { Cancel, Completed, Idle, Empty, Published, Other, Inline, LatePublished };
static bool exercise(unsigned gap,Scenario scenario) {
    assert(!depth && !gScanning);
    ticks+=SHENG_WIFI_RESCAN_MS+100;
    held=1; up();
    ticks+=SHENG_WIFI_LINK_SETTLE_MS;
    // Preserve a known completed channel when a different request is interrupted.
    assert(!request(2412) && gScanning==kScanAir);
    complete(gAirTicket,true);
    completedInline=scenario==Inline;
    assert(!request(5180) && gScanning==kScanAir);
    completedInline=false;
    const auto old=gAirTicket;
    if (scenario==Cancel) {
        merged=true;
        assert(!request(5200) && old==gAirTicket);
        merged=false;
    }
    if (scenario==Completed) complete(old,true);
    if (scenario==Published) ++nw_wifi_stats.scans; // physical completion beat its callback
    assert(!gaokun_wifi_set_power(false,false) && lastQuality==-2 && !gScanning && gUserJoin);
    assert(request(5180)==ENETDOWN);
    ticks+=gap;
    assert(!gaokun_wifi_set_power(true,false) && lastQuality==-1);
    if (scenario==LatePublished) ++nw_wifi_stats.scans; // pre-OFF worker published after ON
    if (scenario!=Idle) up();
    held=scenario!=Empty;
    const unsigned initial=done,count=submitted;
    if (scenario==Idle || scenario==Empty) {
        assert(!request(5180) && gScanning==kScanAir && submitted==count+1);
        complete(gAirTicket,true); assert(done==initial+1);
        return true;
    }
    const auto target=scenario==Other?2412u:5180u;
    ticks+=SHENG_WIFI_LINK_SETTLE_MS-1;
    assert(!request(target) && gScanning==kScanDeferred && count==submitted && gResultsShown==24);
    const Timer prior=timer;
    ++ticks;
    assert(!request(target));
    const bool air=gScanning==kScanAir;
    const auto current=gAirTicket;
    assert(submitted==count+unsigned(air));
    complete(old,false);
    assert(done==initial && gScanning);
    ticks=prior.at; prior.fn(nullptr,prior.arg);
    if (air) {
        assert(done==initial && gScanning==kScanAir && current!=old);
        complete(current,true);
    }
    assert(done==initial+1 && !gScanning && !depth);
    if (scenario!=Cancel) assert(!air);
    return air;
}
static void cycle() {
    assert(!gaokun_wifi_set_power(false,false) && !gScanning);
    ++ticks;
    assert(!gaokun_wifi_set_power(true,false) && gScanRefreshAfterPower);
}
// The worker may have released its ticket before OFF, but still be waiting
// to count success. Its callback runs before the replacement can complete.
static void crossed(bool published, bool retire, bool timerFirst) {
    ticks+=SHENG_WIFI_RESCAN_MS+1;
    held=1; up(); ticks+=SHENG_WIFI_LINK_SETTLE_MS;
    assert(!request(2462) && gScanning==kScanAir);
    complete(gAirTicket,true);
    assert(!request(2462) && gScanning==kScanDeferred);
    const Timer stale=timer;
    ticks=stale.at; // dequeued, still waiting for the menu lock
    const auto at=ticks;
    held=0;
    assert(!request(2412,kScanTypeCached) && gScanning==kScanAir);
    const auto old=gAirTicket;
    const unsigned base=done, sent=submitted, gen=scan_generation();
    for (unsigned i=0;i<3;++i) cycle();
    assert(!request(5180,kScanTypeCached) && gScanning==kScanAir);
    const auto live=gAirTicket;
    assert(old!=live && submitted==sent+1);
    if (retire) cycle();
    if (timerFirst) stale.fn(nullptr,stale.arg);
    complete(old,published);
    assert(done==base && gScanRefreshAfterPower && scan_generation()==gen+published);
    assert(retire ? !gScanning : gScanning==kScanAir && gAirTicket==live);
    complete(live,!retire);
    assert(!gScanning && done==base+!retire && gScanRefreshAfterPower==retire);
    held=1; up(); ticks+=SHENG_WIFI_LINK_SETTLE_MS;
    assert(!request(2462) && gScanning==kScanDeferred);
    const Timer current=timer;
    if (!timerFirst) stale.fn(nullptr,stale.arg);
    assert(gScanning==kScanDeferred && done==base+!retire);
    if (!retire) assert(!request(5180) && gScanning==kScanDeferred);
    if (published) assert(!request(2412) && gScanning==kScanDeferred);
    assert(submitted==sent+1);
    ticks=current.at; current.fn(nullptr,current.arg);
    assert(!gScanning && done==base+!retire+1 && !depth);
    if (published && !retire) {
        ticks=at+SHENG_WIFI_RESCAN_MS-1;
        assert(!request(2412) && gScanning==kScanDeferred);
        ++ticks;
    }
    assert(!request(retire ? 5180 : 2412) && gScanning==kScanAir && submitted==sent+2);
    complete(gAirTicket,true);
}
static void retired_wildcard(bool discovery) {
    ticks+=SHENG_WIFI_RESCAN_MS+1;
    held=0;
    uint64_t old=0;
    if (!discovery) {
        assert(!request(2412,kScanTypeCached) && gScanning==kScanAir);
        old=gAirTicket;
        cycle();
    }
    assert(!request(0,kScanTypeCached) && gScanning==kScanAir);
    const auto wildcard=gAirTicket;
    const unsigned base=done;
    if (!discovery) ++nw_wifi_stats.scans; // 2412 published before OFF
    cycle();
    if (discovery) {
        assert(!request(5180) && gScanning==kScanAir);
        const auto live=gAirTicket;
        complete(0,true); // untagged discovery won the publication gap
        complete(wildcard,false);
        assert(done==base && gScanning==kScanAir && gAirTicket==live);
        complete(live,true);
    } else {
        ackOnly=true; // DISCONNECT occupies the worker slot
        assert(!request(5200) && gScanning==kScanAir && gAirTicket!=wildcard);
        ackOnly=false;
        const auto ack=gAirTicket;
        complete(old,false);
        assert(done==base && gScanning==kScanAir && gAirTicket==ack);
        complete(ack,false);
    }
    assert(done==base+1 && !gScanning && gScanRefreshAfterPower==!discovery);
    const unsigned sent=submitted;
    held=1; up(); ticks+=SHENG_WIFI_LINK_SETTLE_MS;
    assert(!request(discovery ? 5180 : 2412) && gScanning==kScanDeferred && submitted==sent);
    const Timer prior=timer;
    assert(!request(discovery ? 2412 : 5180) && gScanning==kScanAir && submitted==sent+1);
    ticks=prior.at; prior.fn(nullptr,prior.arg);
    assert(done==base+1 && gScanning==kScanAir);
    complete(gAirTicket,true);
    assert(!gScanning && done==base+2 && !depth);
}
int main() {
    constexpr unsigned gaps[]={1,4999,5000,65000};
    int missed=0;
    for (unsigned gap:gaps) {
        unsigned admitted=0;
        for (unsigned i=0;i<32;++i) admitted+=exercise(gap,Cancel);
        std::printf("off_ms=%u settled_admitted=%u/32\n",gap,admitted);
        missed+=32-admitted;
    }
    exercise(1,Completed); exercise(1,Published); exercise(1,Other);
    assert(exercise(1,Idle) && exercise(1,Empty));
    exercise(1,Inline); exercise(1,LatePublished);
    for (unsigned mask=0;mask<8;++mask) crossed(mask&1,mask&2,mask&4);
    retired_wildcard(false); retired_wildcard(true);
    std::puts("rapid power cycles: 8 timer orders, ACK-only and discovery wildcard retirement passed");
    std::printf("missed=%d controls=7 wakes=%u\n",missed,wakes);
    return missed ? 42 : 0;
}
"""


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("--package", type=Path, required=True)
    args.add_argument("--port", type=Path, default=Path(__file__).resolve().parents[1]/"tools/_lib/wifi/port.py")
    opts = args.parse_args()
    with tempfile.TemporaryDirectory() as td:
        src = Path(td)/"resume.cpp"
        exe = Path(td)/"resume.exe"
        src.write_text(harness(adapted(opts.port, opts.package)), encoding="utf-8")
        subprocess.run([os.getenv("CXX", "clang++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                        "-O1", "-fno-exceptions", "-fno-rtti", "-fsanitize=address,undefined",
                        "-fno-sanitize-recover=all", "-I", opts.package, src, "-o", exe], check=True)
        raise SystemExit(subprocess.run([exe],timeout=15).returncode)
