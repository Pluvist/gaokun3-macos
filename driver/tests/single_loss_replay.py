# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay one SPI reset against a timed-out ordered rotation.

Use --root TREE and optionally --overlay TREE for the three changed native files.
--baseline asserts the old stranded rate while using the same display fixture.
"""
import argparse
import contextlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import tempfile
from unittest import mock


def part(s, a, b):
    i = s.index(a)
    return s[i:s.index(b, i)]


def replace(s, a, b):
    assert s.count(a) == 1, a
    return s.replace(a, b)


def prepare_display(root, tmp):
    # Reuse the upstream extractor without invoking its compiler or test main.
    path = root / "tests/ordered_display_host.py"
    spec = importlib.util.spec_from_file_location("ordered_display", path)
    ordered = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ordered)
    with mock.patch.object(ordered, "tempfile") as work, mock.patch.object(ordered, "subprocess"):
        work.TemporaryDirectory.return_value = contextlib.nullcontext(tmp)
        ordered.run(argparse.Namespace(cxx="unused", baseline=None, sanitize=False))
    host = path.with_suffix(".cpp").read_text(encoding="utf8")
    host = replace(host, "unsigned gaokun_runtime_hz(){return hz;}",
                   'extern "C" unsigned gaokun_runtime_hz();')
    assert host.count("int main()") == 1
    (tmp / "display.cpp").write_text(host.split("int main()")[0] + DISPLAY, encoding="utf8")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    ap.add_argument("--overlay", type=Path)
    ap.add_argument("--baseline", action="store_true")
    sanitizers = ap.add_mutually_exclusive_group()
    sanitizers.add_argument("--ubsan", action="store_true")
    sanitizers.add_argument("--asan", action="store_true", help="use both address and undefined sanitizers")
    args = ap.parse_args()
    root = args.root.resolve()
    tree = (args.overlay or root).resolve()
    native = root / "board/gaokun3/native"
    edited = tree / "board/gaokun3/native"
    touch = (edited / "GaokunTouch.cpp").read_text(encoding="utf8")
    session = (edited / "GaokunSession.cpp").read_text(encoding="utf8")
    loops = (part(touch, "static struct TouchTiming {", 'extern "C" int gaokun_touch_read(')
             + part(touch, "void poll(GaokunTouch *touch)", "bool configurePanelWithRetry(")
             + part(touch, "bool runSpi()", "\n#endif\nvoid start("))
    loops = replace(loops, "gaokun_refresh_lost_touch()", "observeLoss()")
    rates = (part(session, "static bool gAdoptPanel;", "#endif")
             + part(session, "static bool applyRuntimeRate(", 'extern "C" void gaokun_wallpaper_exit('))
    bus = (root / "tests/ecopanel_host.cpp").read_text(encoding="utf8").split("void testRecovery()")[0] + "}\n"
    # Borrow the simulator and the production worker bodies, not the
    # standalone I2C stress tests which have their own entry point.
    workers = '#include "workers.inc"'
    host, marker, _ = (root / "tests/tloop.cpp").read_text(encoding="utf8").partition(workers)
    assert marker
    host += marker + "\n"
    host = replace(host, part(host, "bool gaokun_refresh_lost_touch(){", "bool configurePanelWithRetry("),
                   '#include "session.inc"\n')
    host = replace(host, "    bool flushRelease(){", """    bool flushRelease(){
        if(mode==HidBusy && opens==2 && t.reads==3)return false;""")
    host = replace(host, "bool openSpi(){", "bool openSpi(){ ++opens;")
    host = replace(host, "bool restoreRawScan60(){return true;}", "bool restoreRawScan60(){++raw;return true;}")
    host = replace(host, "void IOSleep(unsigned ms){", """void IOSleep(unsigned ms){
    if(ms==100) {assert(!lease && !held && opens==1); ++backoffs;}
    if(ms==1 && lease) {
        ++waits;
        if(waits==(mode==Last?79u:80u)) finishGpu(mode==BadMarker,mode==Blocked,noTimer());
    }""")
    host = replace(host, "uint32_t gaokun_ec_is_lid_closed(){",
                   "uint32_t gaokun_ec_is_lid_closed(){if(opens==2 && mode==Closed)return 1;")
    sample = part(host, "    if(t.mode==Loss) {\n        if(t.reads==1)return 1;", "    if(t.mode==Drag) {")
    host = replace(host, sample, """    if(t.mode==Loss) {
        if(t.reads==1)return 1;
        if(t.reads==2)return -3; // one FW reset, then healthy scans forever
        assert(mode==Last ? (opens==1 && !backoffs) : (opens==2 && backoffs==1));
        if(t.reads==3) {
            if(mode==Irq)t.latched=true;
            if(mode==Starting)t.starting=true;
            if(mode==Stop)gTouch.ready=0;
            if(mode==NewRequest || mode==NewNoTimer)assert(gRuntimeRate.request(60));
            if(mode==LateDrift)device->slave.at(kDsiTotalOff)^=1;
            if(mode==LateClock)device->master.at(kDsi6gHwVerOff)=0;
            if(mode==Contact)return 1;
        } else t.starting=false;
        return 0;
    }
""")
    host = replace(host, "t.mode==ClosedDuplicate || t.mode==Loss", "t.mode==ClosedDuplicate")
    with tempfile.TemporaryDirectory() as folder:
        tmp = Path(folder)
        def emit(name, text):
            (tmp/name).write_text(text, encoding="utf8")
        prepare_display(root, tmp)
        emit('sys/systm.h', '#include <cstdio>\n#include <cstring>\n')
        emit("workers.inc", "static bool observeLoss();\n" + loops)
        emit("pointer.inc", part(touch, "    void frame(unsigned count,", "\n};"))
        emit("session.inc", ADAPTER + rates)
        emit("host.cpp", bus + PRE + host + CASES)
        # The same header is included via both ../ and direct paths.
        emit("overlay.json", json.dumps({"version":0,"roots":[{"type":"file",
             "name":str(native / "GaokunTouchStats.h"),
             "external-contents":str(edited / "GaokunTouchStats.h")}]}))
        exe = tmp / "single.exe"
        flags = ["-fsanitize=undefined", "-fsanitize-trap=undefined"] if args.ubsan else []
        if args.asan:
            flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        overlay = ["-ivfsoverlay", tmp/"overlay.json"] if args.overlay else []
        common = [os.environ.get("CXX", "clang++"), "-std=c++17", "-O1", "-Wall", "-Wextra",
                  "-Werror", "-UNDEBUG", "-DGK3_MAIN=1", "-pthread", *flags,
                  "-I", tmp, "-I", root/"tests"]
        subprocess.run([*common, "-DGK3_DISPLAY_IRQ=0", "-DBASELINE=0", "-I", native.parent/"display",
                        "-c", tmp/"display.cpp", "-o", tmp/"display.o"], cwd=tmp, check=True, timeout=60)
        subprocess.run([*common, "-DGK3_NATIVE_TOUCH=1", "-DBASELINE="+str(int(args.baseline)),
                        *overlay, "-I", native, tmp/"host.cpp",
                        tmp/"display.o", "-o", exe], cwd=tmp, check=True, timeout=60)
        subprocess.run([exe], check=True, cwd=tmp, timeout=15)

DISPLAY = r"""
// Use the real scheduling, ordered retire, private marker and CTL lease code.
// Only GPU/VM progress, the marker value, register contents and time are simulated.
void startGpu() {
    assert(!livePanel);
    auto &p=*new LivePanel;
    hz=120;
    reset(p,Timeout,0);
    enter(p);
    gaokun_live_drop();
    p.deferNext=true;
    assert(postFrame()==-1 && p.stop==5 && p.lateFence==43 && p.pendingHandle==7);
    assert(!gaokun_live_return(false) && !desktop.vm.attempts && !p.job.armed);
}
void finishGpu(bool corrupt,bool blocked,bool noPoll) {
    auto &p=*livePanel;
    assert(!p.timingGate && p.stop==5 && !desktop.vm.attempts);
    if(!blocked)ring.done=43;
    if(noPoll)return;
    badMarker=corrupt;
    assert(!gaokun_scan_gate(false,false));
    badMarker=false;
    assert(desktop.vm.attempts==unsigned(!blocked));
    assert(desktop.vm.retired==unsigned(!blocked));
    assert(p.stop==(blocked?5u:corrupt?8u:0u));
    assert(!p.fresh && !p.ubwcScan.posts && !p.ubwcScan.restores);
    assert(p.job.armed==(!blocked && !corrupt));
}
void pollGpu(bool corrupt,bool busy,bool vmFail,bool nonsleep) {
    assert(!locked && !livePanel->timingGate);
    const auto oldTick=tick;
    badMarker=corrupt;
    denyGate=busy;
    desktop.vm.fail=vmFail;
    denied=nonsleep?3:0;
    assert(!gaokun_scan_gate(false,false));
    denied=0;
    desktop.vm.fail=denyGate=badMarker=false;
    assert(!locked && !queued && tick==oldTick && !livePanel->timingGate);
}
bool displayTiming(bool release) {
    return gaokun_scan_gate(true,release);
}
bool timingOwned() {
    return livePanel && livePanel->held==LivePanel::Owned && livePanel->timingGate;
}
void endGpu(bool corrupt,bool pending,bool retired,bool vmFail) {
    auto &p=*livePanel;
    assert(!p.timingGate && !locked && !queued && !p.ubwcScan.posts && !p.ubwcScan.restores);
    if(corrupt) {
        assert(p.stop==8 && !p.lateResumed && !p.job.armed && desktop.vm.retired==1);
        assert(!gaokun_live_return(false) && postFrame()==-1 && !p.ubwcScan.restores);
        assert(!gaokun_scan_gate(true,false) && !p.timingGate);
    }
    if(pending)assert(p.stop==5 && p.pendingHandle==7 && !desktop.vm.attempts && !p.job.armed);
    if(retired)assert(!p.stop && !p.pendingHandle && p.lateResumed==1 && p.job.armed &&
                      desktop.vm.attempts==1 && desktop.vm.retired==1);
    if(vmFail)assert(p.stop==6 && p.pendingHandle==7 && !p.job.armed &&
                     desktop.vm.attempts==1 && !desktop.vm.retired);
    delete livePanel;
    livePanel=nullptr;
}
"""

PRE = r"""
void startGpu();
void finishGpu(bool corrupt,bool blocked,bool noPoll);
void pollGpu(bool corrupt,bool busy,bool vmFail,bool nonsleep);
bool displayTiming(bool release);
bool timingOwned();
void endGpu(bool corrupt,bool pending,bool retired,bool vmFail);
static Panel *device;
static unsigned opens, backoffs, waits, raw, gates, notices, lossCalls, polls;
static bool lease, held;
enum Scenario { Recover, Last, Blocked, BadMarker, Drift, Unclocked, Unverified,
                Irq, Contact, Starting, Closed, Stop, NoLease, NoPoll, NewRequest,
                LateDrift, LateClock, StopAtLease, StopAtGate, IdleBadMarker, RendererBusy,
                RetireFail, NonSleep, HidBusy, LoseBinding, LoseBus, NewNoTimer };
static Scenario mode;
bool noTimer() {
    return mode==NoPoll || mode==IdleBadMarker || mode==RendererBusy || mode==RetireFail ||
           mode==NonSleep || mode==NewNoTimer;
}
"""

ADAPTER = r"""
using IOInterruptState = unsigned;
using IOSimpleLock = int;
static IOInterruptState IOSimpleLockLockDisableInterrupt(IOSimpleLock *) {assert(false);return 0;}
static void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *, IOInterruptState) {assert(false);}
static bool gaokun_panel_adopt(GaokunPanelRate::Report *) {assert(false);return false;}
extern "C" unsigned gaokun_runtime_hz() {return gRuntimeRate.hz();}
static bool gaokun_panel_lease(bool take) {
    assert(take!=lease && !held);
    if(take && mode==NoLease)return false;
    if(take && opens==2 && mode==StopAtLease)gTouch.ready=0;
    if(take && opens==2 && mode==LoseBinding)gTouch.bound=0;
    if(take && opens==2 && mode==LoseBus)gTouch.bus=0;
    lease=take;
    return true;
}
static bool gaokun_scan_gate(bool takeTiming, bool release) {
    if(!takeTiming) {
        assert(!release && !held && !lease && opens==2 && !polls);
        ++polls;
        pollGpu(mode==IdleBadMarker,mode==RendererBusy,mode==RetireFail,mode==NonSleep);
        return false;
    }
    assert(lease && release==held);
    if(!release)++gates;
    if(!displayTiming(release))return false;
    held=!release;
    if(held && mode==StopAtGate)gTouch.ready=0;
    assert(held==timingOwned());
    return true;
}
static void gaokun_display_rate_changed() {assert(!held && !lease);++notices;}
namespace gaokun {
struct ReadBus {
    Bus *b=nullptr;
    bool map(unsigned base,unsigned bytes) {
        if(base==kMdss0Base)b=&device->mdss;
        else if(base==kDpu0Base)b=&device->dpu;
        else if(base==kDsi0Base)b=&device->master;
        else if(base==kDsi1Base)b=&device->slave;
        else return false;
        return b->map(base,bytes);
    }
    unsigned read(unsigned off) const {assert(b);return b->read(off);}
};
}
struct DpuRwBus:gaokun::ReadBus {
    void write(unsigned off,unsigned value) {assert(lease && held && timingOwned()); b->write(off,value);}
    void delayUs(unsigned us) {assert(b==&device->dpu);b->held=held;b->delayUs(us);}
};
static GaokunDpuRefresh::TimingReceipt gPanelTiming{};
"""

CASES = r"""
static bool observeLoss() {
    ++lossCalls;
    return gaokun_refresh_lost_touch();
}
int main() {
    std::setbuf(stdout,nullptr);
    unsigned runs=0;
    for(bool race:{false,true})for(auto m:{NoPoll,Recover,Last,Blocked,BadMarker,Drift,Unclocked,Unverified,
                                          Irq,Contact,Starting,Closed,Stop,NoLease,NewRequest,
                                          LateDrift,LateClock,StopAtLease,StopAtGate,IdleBadMarker,
                                          RendererBusy,RetireFail,NonSleep,HidBusy,LoseBinding,LoseBus,NewNoTimer}) {
        Panel panel;
        assert(!strcmp(panel.up(),"latched"));
        device=&panel;
        panel.dpu.lines(kVfpSafeLine);
        gPanelTiming=panel.receipt;
        gAdoptPanel=true;
        static int lock;
        gShortenLock=&lock;
        mode=m;
        if(mode==Drift)panel.master.at(kDsiTotalOff)^=1;
        if(mode==Unclocked)panel.slave.at(kDsi6gHwVerOff)=0;
        if(mode==Unverified)panel.dpu.pendingRestore=true;
        const unsigned writes=panel.writes();
        reset(Loss,120,320000,0);
        gTouch.bound=1;
        opens=backoffs=waits=raw=gates=notices=lossCalls=polls=0;
        startGpu();
        if(race)assert(gRuntimeRate.request(60));
        const bool ran=runSpi();
        assert(ran && !held && !lease && gTouch.recoveries==1 && !gRuntimeRate.pending());
        assert(lossCalls==1);
#if !BASELINE
        assert(!gRuntimeRate.retryLoss);
#endif
        if(mode==NoPoll || mode==IdleBadMarker || mode==NewNoTimer)
            printf("no timer, bad=%u new=%u race=%u polls=%u gates=%u Hz=%u writes=%u\n",
                   mode==IdleBadMarker,mode==NewNoTimer,race,polls,gates,gRuntimeRate.hz(),panel.writes()-writes);
        endGpu(mode==BadMarker || (!BASELINE && mode==IdleBadMarker),
               (noTimer() && BASELINE) || mode==RendererBusy || mode==NonSleep || mode==Blocked,
               !BASELINE && (mode==NoPoll || mode==NewNoTimer),!BASELINE && mode==RetireFail);
        const bool retry=mode==NewRequest || mode==NewNoTimer || (!BASELINE && (mode==Recover || mode==Blocked ||
            mode==BadMarker || mode==Unverified || mode==NoPoll || mode==LateDrift ||
            mode==LateClock || mode==StopAtLease || mode==StopAtGate || mode==IdleBadMarker ||
            mode==RendererBusy || mode==RetireFail || mode==NonSleep || mode==LoseBinding || mode==LoseBus));
        const bool good=mode==Last || mode==NewRequest || (retry && (mode==Recover || mode==NoPoll)) ||
                        (!BASELINE && mode==NewNoTimer);
        assert(polls==unsigned(retry && !BASELINE));
        if(mode==BadMarker || mode==StopAtLease)
            printf("mode=%s checks=%u gate_sleep_ms=%u Hz=%u writes=%u\n",
                    mode==BadMarker?"bad-marker":"stop-at-lease",gates,waits,
                    gRuntimeRate.hz(),panel.writes()-writes);
        const bool unknown=retry && mode==Unverified;
        assert(gRuntimeRate.load()==(good?60u:unknown?unsigned(GaokunRuntimeRate::Unknown):120u));
        assert(gPanelTiming.armed==!(good || unknown));
        if(good)assert(panel.dpu.at(period)==ht*kVtotal60Hz);
        assert((panel.writes()!=writes)==(good || unknown));
        assert(notices==1u+unsigned(retry) && gRuntimeRate.changes()==notices);
        assert(raw==unsigned(good) && backoffs==unsigned(mode!=Last));
        assert(opens==1+backoffs && t.cancel==1);
        if(mode==Recover) {
            assert(waits==80 && gates==80u+unsigned(retry));
            printf("single FW reset race=%u checks=%u backoff=%u Hz=%u writes=%u\n",
                   race,gates,backoffs,gRuntimeRate.hz(),panel.writes()-writes);
        }
        if(mode==Last)assert(waits==79 && gates==80);
        if(mode==NewNoTimer && BASELINE)assert(gates==160 && waits==160);
        else if(mode==Blocked || mode==BadMarker || noTimer() || mode==StopAtGate)
            assert(gates==80u+unsigned(retry) && waits==80);
        if(mode==NewRequest)assert(gates==81 && waits==80);
        if(mode==LateClock || mode==LateDrift || mode==StopAtLease ||
           mode==LoseBinding || mode==LoseBus)assert(gates==80);
        if(mode==Drift || mode==Unclocked || mode==NoLease)assert(!gates);
        if(unknown)assert(gRuntimeRate.last==3);
        if(good)assert(gRuntimeRate.last==((mode==NewRequest || mode==NewNoTimer)?0u:4u));
        ++runs;
    }
    printf("PASS %u single-loss replays baseline=%u\n",runs,BASELINE);
}
"""


if __name__ == "__main__":
    main()
