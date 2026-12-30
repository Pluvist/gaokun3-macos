#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the XNU Wi-Fi boot gate and directory preparation on the host."""
from pathlib import Path
import hashlib
import json
from unittest.mock import patch
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/_lib"))
from wifi import ath11k, port
from wifi.port import adapt_net
from wifi.ath11k import publish_scan_counter


class WifiService(unittest.TestCase):
    def test_mainline_scan_generation(self):
        sample = "nw_wifi_stats.scans++; if (nw_events.scan_done) nw_events.scan_done();"
        self.assertEqual(publish_scan_counter(sample),
                         "__atomic_add_fetch(&nw_wifi_stats.scans, 1u, __ATOMIC_RELEASE); "
                         "if (nw_events.scan_done) nw_events.scan_done();")
        for bad in ("", sample * 2, sample + "nw_wifi_stats.scans = 0;"):
            with self.assertRaises(SystemExit):
                publish_scan_counter(bad)

    def test_scheduler_does_not_consume_a_turn_when_checking_backlog(self):
        source = ("  int q = tx_next_queue(dev);\n"
                  "  if (dev->carrier && tx_next_queue(dev) >= 0) lx_netdev_tx_kick(dev);")
        fixed = ath11k.preserve_tx_cursor(source)
        self.assertEqual(fixed.count("tx_next_queue(dev)"), 1)
        self.assertEqual(fixed.count("lx_netdev_tx_kick(dev)"), 1)
        for drift in ("", source * 2, fixed):
            with self.assertRaises(SystemExit):
                ath11k.preserve_tx_cursor(drift)

    def test_old_core_is_rejected_before_linking(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(port, "OUT", Path(directory)):
            data = b"stale archive"
            (port.OUT / "libAth11kCore.a").write_bytes(data)
            base = dict(gts8wifi=port.GTS_REV, module=port.MODULE_REV,
                        generator=ath11k.GENERATOR_SHA256, target=ath11k.TARGET,
                        sha256=hashlib.sha256(data).hexdigest(), objects=110, unresolved=[], collisions=[])
            for versions in (dict(), dict(scan_abi=port.SCAN_ABI), dict(tx_rev=port.TX_REV),
                             dict(tx_rev=port.TX_REV + 1, scan_abi=port.SCAN_ABI),
                             dict(tx_rev=port.TX_REV, scan_abi=port.SCAN_ABI + 1)):
                (port.OUT / "ath11k.json").write_text(json.dumps(dict(base, **versions)))
                with self.assertRaisesRegex(SystemExit, "Rebuild ath11k-core"):
                    port.objects(None, None, None, [])

    def test_worker_cache_and_archive_snapshot(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(port, "OUT", Path(directory)):
            data = b"current core"
            shared = port.OUT / "libAth11kCore.a"
            shared.write_bytes(data)
            recipe = Path(ath11k.__file__).read_text(encoding="utf-8")
            fields = dict(gts8wifi=port.GTS_REV, module=port.MODULE_REV, target=ath11k.TARGET,
                          scan_abi=port.SCAN_ABI, tx_rev=port.TX_REV, objects=110,
                          generator=hashlib.sha256(recipe.encode()).hexdigest(),
                          sha256=hashlib.sha256(data).hexdigest(), unresolved=[], collisions=[])
            manifest = port.OUT / "ath11k.json"
            for field, value in [("generator", None), ("generator", "0" * 64),
                                 ("target", "wrong"), ("collisions", ["name"]),
                                 ("unresolved", ["symbol"]), ("sha256", "0" * 64)]:
                with self.subTest(field=field, value=value):
                    bad = fields.copy()
                    if value is None:
                        del bad[field]
                    else:
                        bad[field] = value
                    manifest.write_text(json.dumps(bad))
                    with self.assertRaisesRegex(SystemExit, "Rebuild ath11k-core"):
                        port.checked_core()
            manifest.write_text(json.dumps(fields))
            self.assertEqual(port.checked_core(), (fields, data))

            def stop_at_unpack(cmd, *, cwd, check):
                self.assertEqual(cmd[:3], ["xcrun", "ar", "-x"])
                self.assertTrue(check)
                shared.write_bytes(b"next core")
                self.assertEqual(Path(cmd[-1]).parent, Path(cwd).resolve())
                self.assertEqual(Path(cmd[-1]).read_bytes(), data)
                raise InterruptedError("snapshot checked")
            with patch.object(port.sp, "run", side_effect=stop_at_unpack):
                with self.assertRaisesRegex(InterruptedError, "snapshot checked"):
                    port.objects(None, port.OUT, None, [])
            with self.assertRaisesRegex(SystemExit, "Rebuild ath11k-core"):
                port.checked_core()

    def test_bringup_platform_type(self):
        native = ROOT / "board/gaokun3/native"
        probe = (native / "GaokunWifiProbe.cpp").read_text()
        # The XNU IOService header only forward declares IOPlatformExpert.
        # The probe and worker publish registry properties through it.
        self.assertIn("IOService::getPlatform()", (native / "GaokunAth11k.inc").read_text())
        self.assertIn("#include <IOKit/IOPlatformExpert.h>", probe[:probe.index('#include "GaokunAth11k.inc"')])

    def test_wifi_without_keyboard(self):
        patch = (ROOT / "board/gaokun3/patches/xnu/wifi-service.patch").read_text()
        body = "\n".join(row[1:] for row in patch.splitlines()
                         if row.startswith("+") and not row.startswith("+++"))
        gate = body[body.index("unsigned gk_radio = 0;"):]
        dirs = body[body.index("for (unsigned i = 0; i < 3; i++)"):
                    body.index("for (unsigned i = 0; i < 4; i++)")]
        harness = r"""
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <string.h>
#define printf(...) ((void)0)
static int result, radio, calls;
#define gaokun_wifi_service_result result
#define gaokun_wifi_prepare(...) (++calls, 0)
#define PE_parse_boot_argn(key, out, n) (assert(!strcmp(key,"gaokun-wifi")), *(out)=radio, radio!=0)
static void prepare(int error, int osk_mode, int gaokun_osk_result) {
    (void)osk_mode; (void)gaokun_osk_result;
    calls=0; result=ENXIO;
    @GATE@
}
static int missing, creates, denial, raced;
static int check_dir(int dir) {
    return dir==missing ? (denial ? EPERM : ENOENT) : 0;
}
struct mkdir_args {char *path; int mode;};
static int create(struct mkdir_args *args) {
    assert(!strcmp(args->path,"/Library/Gaokun3") && args->mode==0755);
    ++creates; missing=-1;
    return raced ? EEXIST : 0;
}
#define mkdir(p,a,r) ((void)(r),create(a))
#define gaokun_osk_check(path,...) check_dir(i)
#define copyout(src,dst,len) (memcpy(dst,src,len),0)
static int dirs_check(void) {
    int error;
    char name[80];
    const char *dirs[]={"/Library","/Library/Gaokun3","/Library/LaunchDaemons"};
    @DIRS@
    return 0;
}
int main(void) {
    for (int osk=0;osk<=2;++osk) for (int status=-1;status<=1;++status) {
        radio=5;prepare(0,osk,status);assert(result==0 && calls==1);
        prepare(EIO,osk,status);assert(result==ENXIO && !calls);
        radio=4;prepare(0,osk,status);assert(result==ENXIO && !calls);
        radio=0;prepare(0,osk,status);assert(result==ENXIO && !calls);
    }
    missing=-1;assert(!dirs_check() && !creates);
    missing=0;assert(dirs_check()==ENOENT && !creates);
    missing=2;assert(dirs_check()==ENOENT && !creates);
    missing=1;denial=1;assert(dirs_check()==EPERM && !creates);
    denial=0;assert(!dirs_check() && creates==1);
    missing=1;raced=1;assert(!dirs_check() && creates==2);
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "gate"
            subprocess.run(["clang", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O1",
                            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                            "-x", "c", "-", "-o", exe], text=True, check=True,
                           input=harness.replace("@DIRS@", dirs).replace("@GATE@", gate))
            subprocess.run([exe], check=True)

    def _net_harness(self):
        stub = (
            'void disconnect_user() {\n'
            '  if (gKeepJoin) return;\n'
            '  const bool pending = __atomic_exchange_n(&gJoinPending, false, __ATOMIC_ACQ_REL);\n'
            '  nw_wifi_disconnect();\n  sheng_wifi_wake();\n'
            '  post_link_down(false, 0);\n  if (pending) post_association_result();\n}\n'
            '  if (result == NW_RES_OK && snapshot.state != NW_STA_UP) { return; }\n'
            'enum { kEvPowerChanged = 1, kEvSsidChanged = 2, kEvBssidChanged = 3, kEvLinkChanged = 4, kEvAssocDone = 9, kEvScanDone = 10 };\n'
            'unsigned gScanCursor, gScanning;\n'
            'void on_scan_done() { __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE); gScanCursor = 0; post_event(kEvScanDone, nullptr, 0); }\n'
            'thread_call_t gCachedScan;\n'
            'void cached_scan_done(thread_call_param_t, thread_call_param_t) { on_scan_done(); }\n'
            'void post_event(uint32_t code, const void *payload, size_t length) {\n'
            '  if (code != kEvScanDone || error) log(6, "wifi-net: event %u bytes %u -> %d", code, static_cast<unsigned>(length), error);\n'
            '  mbuf_pkthdr_setlen(m, length); mbuf_pkthdr_setrcvif(m, gIf);\n'
            '  mbuf_pkthdr_setheader(m, mbuf_data(m)); mbuf_adj(m, 14);   // the stack wants the Ethernet header apart from the payload\n'
            '    case kPower: { uint32_t in[6]; if (copy_in(rq, in, sizeof in)) return EFAULT; '
            'gUserJoin = true; gPower = in[2] != 0; log(6, "wifi-net: power set %u", in[2]); '
            'if (!gPower) disconnect_user(); nw_wifi_power(gPower); sheng_wifi_wake(); '
            'post_event(kEvPowerChanged, nullptr, 0); return 0; }\n'
            '      // The held results are asked for:\n'
            '      if (scanType == kScanTypeCached && nw_wifi_bss_count() > 0) { gScanCursor = 0; gResultsShown = 24; return 0; }\n'
            '      const uint64_t now = continuous_ms();\n'
            '      const bool link = delayed;\n'
            '      if (!sheng_wifi_scan_on_air(&gAir, link, now, nw_wifi_bss_count() > 0, mhz, frequencies, now)) {\n'
            '        if (!gCachedScan) gCachedScan = thread_call_allocate(cached_scan_done, nullptr);\n'
            '        gScanning = 1; gScanCursor = 0; gResultsShown = 24; uint64_t at; '
            'clock_interval_to_deadline(2000, kMillisecondScale, &at); thread_call_enter_delayed(gCachedScan, at); return 0; }\n'
            '      const bool merged = __atomic_load_n(&gScanning, __ATOMIC_ACQUIRE) != 0;\n'
            '      gScanning = 1; gScanCursor = 0;\n'
            '      int result = nw_wifi_scan_frequencies(fail);\n'
            '      if (result) { __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE); return ENETDOWN; }\n'
            '      if (!merged) sheng_wifi_air_mark(&gAir, mhz, frequencies, now);\n'
            '    case kScanCacheClear: case kLocale: case kCountryCode: case kPowerSave: case kAuthType: case kCipherKey: return 0;\n'
            '  case kPhyMode: w[0] = 1; w[1] = 0x1 | 0x2 | 0x4 | 0x8 | 0x10 | 0x20 | 0x40; w[2] = st.state == NW_STA_UP ? 0x8 : 0; return copy_out(rq, w, 12);\n'
            '  case kScanResult: {\n'
            '    // A held network that has not been heard for a minute is passed over (WifiScanPolicy.h).\n'
            '    nw_bss_info b; const int count = nw_wifi_bss_count();\n'
            '    do {\n'
            '      if (gScanCursor >= static_cast<unsigned>(count) || nw_wifi_bss_get(static_cast<int>(gScanCursor), &b)) { gScanCursor = 0; return EIO; }   // after the last record\n'
            '      gScanCursor++;\n'
            '    } while (sheng_wifi_held_stale(b.age_ms));\n'
            '    fill_result(out.res, b, rq.req_len);\n'
            '    if (gResultsShown < 24) { ++gResultsShown; log(6, "wifi-net: scan result %u: %u MHz, %d dBm, name of %u bytes", gScanCursor, b.freq_mhz, b.signal_dbm, b.ssid_len); }\n'
            '    return copy_out(rq, &out.res, sizeof out.res); }\n'
            '  bool attached = false;\n'
            '  for (unsigned waited = 0; !(attached = sheng_ethernet_wifi_attach(ethernet_output, request, kernelRequest)) && waited < 30000; waited += 100) IOSleep(100);\n'
            '  if (!attached) { log(3, "wifi-net: no Ethernet controller (ethernet=1) to carry the module\'s frames"); return; }\n'
            '  gIf = sheng_ethernet_ifnet();\n'
        )
        adapted = adapt_net(stub)
        self.assertIn('kEvScanCacheUpdated = 15', adapted)
        self.assertIn('code != kEvScanDone && code != kEvScanCacheUpdated', adapted)
        self.assertIn('gaokun_wifi_consume_preready_power', adapted)
        tap_pos = adapted.index('bpf_tap_in(gIf, DLT_EN10MB, m, nullptr, 0);')
        adj_pos = adapted.index('mbuf_adj(m, 14);')
        self.assertLess(tap_pos, adj_pos)

        cursor_decl = adapted[adapted.index('unsigned gScanCursor'):adapted.index('void on_scan_done')]
        on_scan_done = adapted[adapted.index('void on_scan_done'):adapted.index('void refresh_link_quality()')]
        quality_body = adapted[adapted.index('void refresh_link_quality()'):adapted.index('void post_event(')]
        scan_pos = adapted.index('      // The held results are asked for:')
        case_body = adapted[adapted.index('    case kPower: {'):scan_pos]
        scan_start = adapted[scan_pos:adapted.index('    case kScanCacheClear:')]
        clear_body = adapted[adapted.index('    case kScanCacheClear:'):adapted.index('  case kPhyMode: {')]
        phy_body = adapted[adapted.index('  case kPhyMode: {'):adapted.index('  case kScanResult: {')]
        scan_body = adapted[adapted.index('  case kScanResult: {'):adapted.index('  auto applyPreReadyPower')]
        attach_body = adapted[adapted.index('  auto applyPreReadyPower'):adapted.index('\nextern "C" void gaokun_wifi_power_ready')]

        harness = r"""
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <string.h>
namespace net {
enum {
    kPower = 1, kPhyMode = 14, kScanResult = 11, kScanCacheClear = 90,
    kLocale = 28, kCountryCode = 51, kPowerSave = 5, kAuthType = 2, kCipherKey = 3,
    kEvPowerChanged = 1, kEvScanDone = 10, kEvScanCacheUpdated = 15
};
enum { NW_STA_OFF = 0, NW_STA_IDLE = 1, NW_STA_SCAN = 2, NW_STA_UP = 5 };
struct nw_wifi_status { uint32_t state; uint8_t bssid[6]; uint32_t freq_mhz; int8_t signal_dbm; };
struct nw_bss_info { uint8_t bssid[6]; uint32_t freq_mhz; int8_t signal_dbm; uint8_t ssid_len, ssid[32]; uint32_t age_ms; uint16_t ie_len; uint8_t ie[384]; };
struct apple80211req { uint32_t val; bool fail; uint32_t req_len; uint64_t req_data = 1; };
struct scan_result { uint32_t freq_mhz; };
struct Out { scan_result res; };

static bool gUserJoin = false, gPower = true, gLinkSuppressed;
static uint32_t gRawState = NW_STA_UP;
static int gDisconnects = 0, gPowerCalls = 0, gLastPowerArg = -1, gWakes = 0;
static int gEvents = 0, gLastEvent = 0, gScanCacheEvents = 0, gScanDoneEvents = 0;
static nw_bss_info gBss[8]{};
static int gBssCount = 0;
static int gFailBssIndex = -1;
static bool gFailCopyOut = false;
static uint32_t gCopyOutWords[4]{};
static unsigned gResultsShown = 0;
static int gPreReadyConsumeQueue[4] = {-1, -1, -1, -1};
static int gPreReadyConsumeIdx = 0;
static int gLock = 0, gIf = 0;
static int ethernet_output = 0, request = 0, kernelRequest = 0;
static int gLockDepth = 0, gLockAcquires = 0;
static void lck_mtx_lock(int &) { assert(gLockDepth == 0); ++gLockDepth; ++gLockAcquires; }
static void lck_mtx_unlock(int &) { assert(gLockDepth == 1); --gLockDepth; }
static struct { unsigned scans; } nw_wifi_stats{};
static void (*gDuringCopy)();
static void nw_wifi_status_get(nw_wifi_status *);

static void post_event(int ev, const void *, size_t) {
    assert(!gLockDepth);
    gLastEvent = ev;
    ++gEvents;
    if (ev == kEvScanCacheUpdated) ++gScanCacheEvents;
    if (ev == kEvScanDone) ++gScanDoneEvents;
}
using thread_call_param_t = void *;
using thread_call_t = void (*)(void *, void *);
constexpr int kMillisecondScale = 1;
static unsigned schedules, airMarks;
static uint64_t completion, nextScan;
static uint64_t nw_wifi_scan_completion_v1() { return completion; }
static uint64_t continuous_ms() { return 1; }
static bool sheng_wifi_air_recent(uint64_t at, uint64_t now) {
    return at && now >= at && now - at < 20000u;
}
struct sheng_wifi_air { uint64_t every_ms; };
static sheng_wifi_air gAir{};
static unsigned mhz, frequencies;
// Supply the admission decision independently of the real policy replay in wifi_resume_host.
static bool sheng_wifi_scan_on_air(const sheng_wifi_air *history, bool delayed,
                                   uint64_t, bool, unsigned, unsigned, uint64_t) {
    assert(history != nullptr && gLockDepth == 1);
    return !delayed;
}
constexpr uint32_t SHENG_WIFI_HELD_MS = 60000u;
static void sheng_wifi_air_mark(sheng_wifi_air *air, unsigned, unsigned count, uint64_t now) {
    assert(gLockDepth == 1); ++airMarks;
    if (!count) air->every_ms = now;
}
static void *ticket;
static thread_call_t thread_call_allocate(thread_call_t fn, void *) { return fn; }
static void clock_interval_to_deadline(unsigned ms, int, uint64_t *at) { *at = ms; }
static void thread_call_enter1_delayed(thread_call_t fn, void *arg, uint64_t at) {
    assert(fn && gLockDepth == 1 && at == 2000);
    ticket = arg; ++schedules;
}
@CURSOR_DECL@
@ON_SCAN_DONE@
static int nw_wifi_scan_request_v1(uint64_t *id, bool fail) {
    assert(gLockDepth == 1);
    if (fail) return -1;
    if (gScanning == kScanAir) return 1;
    *id = ++nextScan;
    return 0;
}

static int gaokun_wifi_consume_preready_power(void) {
    if (gPreReadyConsumeIdx >= 4) return -1;
    return gPreReadyConsumeQueue[gPreReadyConsumeIdx++];
}
static int copy_in(apple80211req &rq, uint32_t *in, size_t n) {
    if (rq.fail) return EFAULT;
    memset(in, 0, n);
    in[2] = rq.val;
    return 0;
}
static int copy_out(apple80211req &, const void *src, size_t n) {
    assert(!gLockDepth);
    if (gDuringCopy) { auto hook = gDuringCopy; gDuringCopy = nullptr; hook(); }
    if (gFailCopyOut) return EFAULT;
    if (n == 12 || n == sizeof(scan_result)) memcpy(gCopyOutWords, src, n);
    return 0;
}
static void log(int, const char *, ...) {}
static int8_t gSignal;
static void nw_wifi_status_get(nw_wifi_status *out) { out->state = gRawState; out->signal_dbm = gSignal; }
static int gQuality, gQualityDepth, gQualityCalls;
static bool gQualityFail;
static bool gDropDuringUpdate;
static int ifnet_set_link_quality(int ifp, int q);
@QUALITY@
static int ifnet_set_link_quality(int ifp, int q) {
    assert(ifp && !gLockDepth && ++gQualityDepth == 1);
    ++gQualityCalls;
    if (gQualityFail) { --gQualityDepth; return EIO; }
    if (gDropDuringUpdate) {
        gDropDuringUpdate = false;
        gRawState = NW_STA_IDLE;
        refresh_link_quality();
    }
    gQuality = q;
    --gQualityDepth;
    return 0;
}
static int nw_wifi_bss_count() { return gBssCount; }
static int nw_wifi_bss_get(int i, nw_bss_info *out) {
    if (i < 0 || i >= gBssCount || i == gFailBssIndex) return ENOENT;
    *out = gBss[i];
    return 0;
}
static bool sheng_wifi_held_stale(uint32_t age_ms) { return age_ms > SHENG_WIFI_HELD_MS; }
static void fill_result(scan_result &r, const nw_bss_info &b, uint32_t) { r.freq_mhz = b.freq_mhz; }
static bool prepare_disconnect(bool &) { assert(gLockDepth == 1); ++gDisconnects; return true; }
static void publish_disconnect(bool) { assert(!gLockDepth); }
static void nw_wifi_power(bool on) { ++gPowerCalls; gLastPowerArg = on ? 1 : 0; gRawState = on ? NW_STA_IDLE : NW_STA_OFF; }
static void sheng_wifi_wake() { ++gWakes; }
static bool sheng_ethernet_wifi_attach(int, int, int);
static int sheng_ethernet_ifnet() { return 1; }
static void IOSleep(int) {}
static void (*gDuringAttachHook)() = nullptr;
static bool sheng_ethernet_wifi_attach(int, int, int) {
    assert(gLockDepth == 0);
    if (gDuringAttachHook) gDuringAttachHook();
    return true;
}

@SET_POWER@
static int handle_power(apple80211req &rq) {
    switch (kPower) {
@CASE@
    }
    return EINVAL;
}
static int handle_clear() {
    switch (kScanCacheClear) {
@CLEAR@
    }
    return EINVAL;
}
static int handle_phy(const nw_wifi_status &st, apple80211req &rq) {
    uint32_t w[4]{};
    switch (kPhyMode) {
@PHY@
    }
    return EINVAL;
}
static int handle_scan_step(apple80211req &rq) {
    Out out{};
    nw_wifi_status st{}; nw_wifi_status_get(&st);
    switch (kScanResult) {
@SCAN@
    }
    return EINVAL;
}
static int start_scan(bool scanType = false, bool delayed = false, bool fail = false, unsigned ssidLength = 0) {
    constexpr bool kScanTypeCached = true;
    nw_wifi_status st{}; nw_wifi_status_get(&st);
@START@
    return 0;
}
static void scan_complete() { ++nw_wifi_stats.scans; on_scan_done(); }
static void run_attach_handover() {
@ATTACH@
}
static void reset_counts() {
    gDisconnects = gPowerCalls = gWakes = gEvents = gLastEvent = gScanCacheEvents = gScanDoneEvents = 0;
    gLockAcquires = 0;
    gLastPowerArg = -1;
    gDuringAttachHook = nullptr;
}
int check_net() {
    gIf = 0; refresh_link_quality(); assert(!gQuality);
    gIf = 1; gRawState = NW_STA_UP;
    gSignal = 0; refresh_link_quality(); assert(gQuality == -1);
    gSignal = -67; refresh_link_quality(); assert(gQuality == 100);
    gSignal = -68; refresh_link_quality(); assert(gQuality == 50);
    const int published = gQualityCalls;
    gSignal = -80;
    for (int n = 0; n < 4096; ++n) refresh_link_quality();
    assert(gQuality == 50 && gQualityCalls == published);
    gIf = 2; refresh_link_quality(); assert(gQualityCalls == published + 1);
    gQualityFail = true; gSignal = -81; refresh_link_quality();
    assert(gQuality == 50 && gQualityCalls == published + 2);
    gQualityFail = false;
    gSignal = -81; refresh_link_quality(); assert(gQuality == 20);
    assert(gQualityCalls == published + 3);
    gLinkSuppressed = true; refresh_link_quality(); assert(gQuality == -1);
    gPower = false; refresh_link_quality(); assert(gQuality == -2);
    gPower = true; gLinkSuppressed = false;
    gSignal = -60; gDropDuringUpdate = true; refresh_link_quality();
    assert(gQuality == -1 && !gDropDuringUpdate && !gQualityDepth);
    gRawState = NW_STA_OFF; refresh_link_quality(); assert(gQuality == -2);
    gIf = 0; gSignal = 0; gRawState = NW_STA_UP;

    // 1. Power idempotency checks.
    gUserJoin = false; gLivePowerSet = false; gPower = true; gRawState = NW_STA_UP; reset_counts();
    apple80211req r1{1, false, 24};
    assert(handle_power(r1) == 0 && gUserJoin && gLivePowerSet && gPower && gRawState == NW_STA_UP);
    // An older OFF may finish copyin only after this live SET took gLock.
    assert(gaokun_wifi_set_power(false, true) == 0);
    assert(gPower && gRawState == NW_STA_UP && !gDisconnects && !gWakes && !gPowerCalls);
    assert(gPowerCalls == 0 && gDisconnects == 0 && gWakes == 0 && gEvents == 1 && gLastEvent == kEvPowerChanged);

    gPower = true; gRawState = NW_STA_OFF; reset_counts();
    apple80211req r3{1, false, 24};
    assert(handle_power(r3) == 0 && gPower && gRawState == NW_STA_IDLE && gPowerCalls == 1 && gLastPowerArg == 1);

    gPower = true; gRawState = NW_STA_UP; reset_counts();
    apple80211req r4{0, false, 24};
    assert(handle_power(r4) == 0 && !gPower && gRawState == NW_STA_OFF && gDisconnects == 1 && gPowerCalls == 1 && gLastPowerArg == 0);
    assert(handle_power(r4) == 0 && !gPower && gDisconnects == 1 && gPowerCalls == 2 && gEvents == 2);

    apple80211req r6{0, true, 24};
    reset_counts();
    assert(handle_power(r6) == EFAULT && gPowerCalls == 0 && gEvents == 0);

    // 2. Full kScanResult walk: aged-only BSS (>60,000 ms) returns 0 records and posts 0 events.
    apple80211req scanRq{0, false, sizeof(scan_result)};
    assert(handle_scan_step(scanRq) == EIO && start_scan() == ENETDOWN);
    on_scan_done();
    assert(!gEvents);
    assert(handle_power(r3) == 0);
    scan_complete();
    reset_counts();
    gFailBssIndex = -1; gFailCopyOut = false;
    gBssCount = 1; gBss[0] = {}; gBss[0].age_ms = 60001u;
    assert(handle_scan_step(scanRq) == EIO);
    assert(gScanCursor == 0 && gScanCacheEvents == 0);

    // 3. Full kScanResult walk: reading the same unchanged cache 3 times posts event 15 only ONCE.
    reset_counts(); gBssCount = 2;
    gBss[0] = {}; gBss[0].freq_mhz = 5745; gBss[0].age_ms = 1000u;
    gBss[1] = {}; gBss[1].freq_mhz = 5180; gBss[1].age_ms = 2000u;
    // A missing direct ioctl destination may not consume the next usable row.
    apple80211req empty = scanRq;
    empty.req_data = 0;
    assert(handle_scan_step(empty) == EINVAL && !gScanCursor && !gScanOutstanding);
    empty.req_data = 1;
    empty.req_len = 0;
    assert(handle_scan_step(empty) == EINVAL && !gScanCursor && !gScanDelivered);
    assert(!gScanCacheEvents && !gLockDepth);
    for (int walk = 0; walk < 3; ++walk) {
        assert(handle_scan_step(scanRq) == 0);
        assert(handle_scan_step(scanRq) == 0);
        assert(handle_scan_step(scanRq) == EIO);
    }
    assert(gScanCacheEvents == 1);

    // An invalid read must not consume a live result after stale rows either.
    gBss[0].age_ms = 60001u;
    assert(handle_scan_step(empty) == EINVAL && gScanCursor == 1 && !gScanOutstanding);
    assert(handle_scan_step(scanRq) == 0 && handle_scan_step(empty) == EIO);
    assert(!gScanCursor && !gLockDepth && gScanCacheEvents == 1);
    gBss[0].age_ms = 1000u;

    // 4. New scan completion (on_scan_done) advances generation -> next full walk posts 1 new event.
    scan_complete();
    assert(gScanDoneEvents == 1);
    assert(handle_scan_step(scanRq) == 0);
    assert(handle_scan_step(scanRq) == 0);
    assert(handle_scan_step(scanRq) == EIO);
    assert(gScanCacheEvents == 2);

    // Cached replies and timeouts finish a request but do not refresh the module snapshot.
    assert(start_scan(true) == 0 && !gScanning);
    assert(start_scan(false, true) == 0 && gScanning);
    assert(handle_scan_step(scanRq) == 0 && start_scan(false, true) == 0 && gScanCursor == 1);
    assert(schedules == 1 && start_scan(false, false, true) == ENETDOWN && gScanning);
    gCachedScan(nullptr, ticket);
    assert(gScanDoneEvents == 2 && !gScanning);
    assert(handle_scan_step(scanRq) == 0);
    on_scan_done(); // duplicate cannot rewind an in-progress result walk
    assert(gScanDoneEvents == 2 && gScanCursor == 1);
    assert(handle_scan_step(scanRq) == 0 && handle_scan_step(scanRq) == EIO);
    assert(gScanCacheEvents == 2);
    assert(start_scan() == 0 && handle_power(r4) == 0);
    assert(!gScanning && handle_scan_step(scanRq) == EIO);
    scan_complete(); // late snapshot while off
    ++nw_wifi_stats.scans; // worker preempted before on_scan_done during OFF
    assert(handle_power(r3) == 0);
    on_scan_done(); // cancellation acknowledgement after ON
    assert(gScanDoneEvents == 2);
    assert(handle_scan_step(scanRq) == 0 && handle_scan_step(scanRq) == 0 && handle_scan_step(scanRq) == EIO);
    assert(gScanCacheEvents == 2);
    gRawState = NW_STA_OFF; // unsuccessful enable leaves the desired state ON
    scan_complete();
    assert(gScanDoneEvents == 2 && start_scan(true) == ENETDOWN && handle_scan_step(scanRq) == EIO);
    assert(handle_power(r3) == 0 && gRawState == NW_STA_IDLE);

    // A dequeued cached callback cannot finish work accepted after OFF/ON.
    assert(!start_scan(false, true));
    void *old = ticket;
    assert(!handle_power(r4) && !handle_power(r3) && !start_scan(false, true));
    gCachedScan(nullptr, old);
    assert(gScanning && gScanDoneEvents == 2);
    on_scan_done(); // A cancellation without a snapshot cannot consume a delayed reply.
    assert(gScanning && gScanDoneEvents == 2);
    const unsigned oldMarks = airMarks;
    assert(start_scan(false, false, true) == ENETDOWN && gScanning);
    assert(!start_scan() && !start_scan() && airMarks == oldMarks + 1);
    gCachedScan(nullptr, ticket);
    assert(gScanning && gScanDoneEvents == 2);
    completion = gAirTicket - 1;
    on_scan_done();
    assert(gScanning && gScanDoneEvents == 2);
    completion = gAirTicket;
    on_scan_done();
    assert(!gScanning && gScanDoneEvents == 3 && !gLockDepth);

    // 5. Failed second BSS lookup mid-walk posts 0 events even after first record succeeded.
    scan_complete();
    reset_counts();
    gFailBssIndex = 1;
    assert(handle_scan_step(scanRq) == 0);   // index 0 delivered
    assert(handle_scan_step(scanRq) == EIO); // index 1 lookup failure -> NO event 15!
    assert(gScanCursor == 0 && !gScanDelivered && gScanCacheEvents == 0);
    gFailBssIndex = -1;

    // 6. copy_out failure does not mark delivered and posts 0 events.
    scan_complete();
    reset_counts();
    gBssCount = 1; gFailCopyOut = true;
    assert(handle_scan_step(scanRq) == EFAULT);
    gFailCopyOut = false;
    assert(handle_scan_step(scanRq) == EIO);
    assert(gScanCacheEvents == 0);

    // Successful first record followed by failed last copy cannot publish a partial walk.
    gBssCount = 2;
    assert(handle_scan_step(scanRq) == 0);
    gFailCopyOut = true;
    assert(handle_scan_step(scanRq) == EFAULT);
    gFailCopyOut = false;
    assert(handle_scan_step(scanRq) == EIO && !gScanCacheEvents);
    // A result copied across a replacement cannot mark the new, empty snapshot delivered.
    gDuringCopy = []() { gBssCount = 0; scan_complete(); };
    assert(handle_scan_step(scanRq) == 0 && !gScanDelivered);
    assert(handle_scan_step(scanRq) == EIO && !gScanCacheEvents);
    gBssCount = 1;
    assert(handle_scan_step(scanRq) == 0 && handle_scan_step(scanRq) == EIO && gScanCacheEvents == 1);

    // 7. kScanCacheClear resets cursor/delivery and marks current generation notified.
    scan_complete();
    reset_counts();
    assert(handle_clear() == 0);
    assert(handle_scan_step(scanRq) == 0);
    assert(handle_scan_step(scanRq) == EIO);
    assert(gScanCacheEvents == 0);

    // 8. kPhyMode strict IE capability length validation matching nw_sta.c (HT>=26, 5GHz VHT>=12+HT, no HE overclaim).
    apple80211req dummy{};
    nw_wifi_status st{};
    const uint8_t bssid[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff};
    memcpy(st.bssid, bssid, 6);
    gBss[0] = {}; memcpy(gBss[0].bssid, bssid, 6);
    constexpr uint32_t kSup = 0x1u | 0x2u | 0x4u | 0x8u | 0x10u | 0x80u;

    st.state = NW_STA_IDLE; st.freq_mhz = 5745; gBssCount = 0;
    assert(handle_phy(st, dummy) == 0 && gCopyOutWords[0] == 1 && gCopyOutWords[1] == kSup && gCopyOutWords[2] == 0);

    st.state = NW_STA_UP; gBssCount = 1;

    // Empty HT (45,0), empty VHT (191,0), extension-only HE (255,1,35) MUST NOT report n/ac/ax!
    const uint8_t emptyIes[] = {45, 0, 191, 0, 255, 1, 35};
    memcpy(gBss[0].ie, emptyIes, sizeof emptyIes); gBss[0].ie_len = sizeof emptyIes;
    st.freq_mhz = 5745;
    assert(handle_phy(st, dummy) == 0 && gCopyOutWords[2] == 0x2u);
    st.freq_mhz = 2437;
    assert(handle_phy(st, dummy) == 0 && gCopyOutWords[2] == 0x8u);

    // Short HT (len=25) + short VHT (len=11) MUST NOT report n/ac!
    uint8_t shortIes[2 + 25 + 2 + 11]{};
    shortIes[0] = 45; shortIes[1] = 25;
    shortIes[27] = 191; shortIes[28] = 11;
    memcpy(gBss[0].ie, shortIes, sizeof shortIes); gBss[0].ie_len = sizeof shortIes;
    st.freq_mhz = 5745;
    assert(handle_phy(st, dummy) == 0 && gCopyOutWords[2] == 0x2u);

    // Full 26-byte HT on 2.4 GHz -> 802.11n (0x10); VHT on 2.4 GHz ignored.
    uint8_t htVhtIes[2 + 26 + 2 + 12 + 2 + 22]{};
    htVhtIes[0] = 45; htVhtIes[1] = 26;
    htVhtIes[28] = 191; htVhtIes[29] = 12;
    htVhtIes[42] = 255; htVhtIes[43] = 22; htVhtIes[44] = 35; // AP HE cap present
    memcpy(gBss[0].ie, htVhtIes, sizeof htVhtIes); gBss[0].ie_len = sizeof htVhtIes;
    st.freq_mhz = 2437;
    assert(handle_phy(st, dummy) == 0 && gCopyOutWords[2] == 0x10u);
    // On 5 GHz with valid HT(26) + VHT(12) + AP HE(22): reports negotiated 802.11ac (0x80), never overclaims 11ax.
    st.freq_mhz = 5745;
    assert(handle_phy(st, dummy) == 0 && gCopyOutWords[2] == 0x80u);

    // Valid VHT(12) WITHOUT valid HT(26) falls back to 11a (matches nw_sta.c line 285).
    uint8_t vhtOnly[2 + 12]{};
    vhtOnly[0] = 191; vhtOnly[1] = 12;
    memcpy(gBss[0].ie, vhtOnly, sizeof vhtOnly); gBss[0].ie_len = sizeof vhtOnly;
    st.freq_mhz = 5745;
    assert(handle_phy(st, dummy) == 0 && gCopyOutWords[2] == 0x2u);

    // 9. Deferred pre-ready power handover at attach (both directions + gLock serialization):
    // 9a. Pre-ready power-off only -> applies gPower=false before auto-join.
    reset_counts(); gUserJoin = false; gLivePowerSet = false; gPower = true; gRawState = NW_STA_IDLE;
    gPreReadyConsumeIdx = 0; gPreReadyConsumeQueue[0] = 0; gPreReadyConsumeQueue[1] = -1;
    run_attach_handover();
    assert(gIf == 1 && !gPower && gUserJoin && gPowerCalls == 1 && gLastPowerArg == 0 && gWakes == 1 && gRawState == NW_STA_OFF && gLockDepth == 0 && gLockAcquires == 2);

    // 9b. ON -> OFF during attach loop applies power-off once without cycling initial ON radio.
    reset_counts(); gUserJoin = false; gLivePowerSet = false; gPower = true; gRawState = NW_STA_IDLE;
    gPreReadyConsumeIdx = 0; gPreReadyConsumeQueue[0] = 1; gPreReadyConsumeQueue[1] = 0;
    run_attach_handover();
    assert(!gPower && gUserJoin && gPowerCalls == 1 && gLastPowerArg == 0 && gRawState == NW_STA_OFF && gLockDepth == 0);

    // 9c. OFF -> ON during attach loop restores radio back ON (reversing queued requests).
    reset_counts(); gUserJoin = false; gLivePowerSet = false; gPower = true; gRawState = NW_STA_IDLE;
    gPreReadyConsumeIdx = 0; gPreReadyConsumeQueue[0] = 0; gPreReadyConsumeQueue[1] = 1;
    run_attach_handover();
    assert(gPreReadyConsumeIdx == 2 && !gLivePowerSet && gPower && gUserJoin &&
           gPowerCalls == 2 && gLastPowerArg == 1 && gWakes == 2 && gRawState == NW_STA_IDLE && gLockDepth == 0);

    // 9d. ON -> ON on already-on radio never cycles nw_wifi_power().
    reset_counts(); gUserJoin = false; gLivePowerSet = false; gPower = true; gRawState = NW_STA_IDLE;
    gPreReadyConsumeIdx = 0; gPreReadyConsumeQueue[0] = 1; gPreReadyConsumeQueue[1] = 1;
    run_attach_handover();
    assert(gPower && gPowerCalls == 0 && gRawState == NW_STA_IDLE && gLockDepth == 0);

    // 9e. OFF -> OFF never double-toggles an already-off radio.
    reset_counts(); gUserJoin = false; gLivePowerSet = false; gPower = true; gRawState = NW_STA_IDLE;
    gPreReadyConsumeIdx = 0; gPreReadyConsumeQueue[0] = 0; gPreReadyConsumeQueue[1] = 0;
    run_attach_handover();
    assert(!gPower && gPowerCalls == 1 && gLastPowerArg == 0 && gRawState == NW_STA_OFF && gLockDepth == 0);

    // 9f. Live kPower SET(1) during attachment takes gLock and wins over a stale queued pre-ready OFF.
    reset_counts(); gUserJoin = false; gLivePowerSet = false; gPower = true; gRawState = NW_STA_IDLE;
    gPreReadyConsumeIdx = 0; gPreReadyConsumeQueue[0] = 0; gPreReadyConsumeQueue[1] = 0;
    gDuringAttachHook = []() {
        apple80211req onRq{1, false, 24};
        assert(handle_power(onRq) == 0);
    };
    run_attach_handover();
    assert(gLivePowerSet && gPower && gLastPowerArg == 1 && gPowerCalls == 2 && gRawState == NW_STA_IDLE &&
           gPreReadyConsumeIdx == 2 && gLockDepth == 0 && gLockAcquires == 3);

    // 9g. Live kPower SET(0) during attachment takes gLock and wins over a stale queued pre-ready ON.
    reset_counts(); gUserJoin = false; gLivePowerSet = false; gPower = true; gRawState = NW_STA_IDLE;
    gPreReadyConsumeIdx = 0; gPreReadyConsumeQueue[0] = 1; gPreReadyConsumeQueue[1] = 1;
    gDuringAttachHook = []() {
        apple80211req offRq{0, false, 24};
        assert(handle_power(offRq) == 0);
    };
    run_attach_handover();
    assert(gLivePowerSet && !gPower && gLastPowerArg == 0 && gPowerCalls == 1 && gRawState == NW_STA_OFF &&
           gPreReadyConsumeIdx == 2 && gLockDepth == 0 && gLockAcquires == 3);

    // An expired wildcard reply can suppress menu churn, never a directed request.
    assert(!handle_power(r3) && gPower && gRawState == NW_STA_IDLE);
    gBssCount = 1; gBss[0] = {}; gBss[0].age_ms = SHENG_WIFI_HELD_MS + 1;
    assert(!start_scan(true) && gScanning == kScanAir); // mandatory after ON
    completion = gAirTicket; scan_complete();
    assert(!start_scan(true) && gScanning == kScanAir); // still only old entries
    completion = gAirTicket; scan_complete();
    const auto afterRefresh = airMarks;
    assert(!start_scan(true) && !gScanning && airMarks == afterRefresh);
    assert(!start_scan(true, false, false, 4) && gScanning == kScanAir);
    assert(airMarks == afterRefresh + 1);
    completion = gAirTicket; on_scan_done(); // directed scan timed out
    assert(!start_scan(true) && gScanning == kScanAir && airMarks == afterRefresh + 2);
    completion = gAirTicket; scan_complete();
    assert(!gScanning && !gLockDepth);
    return 0;
}
} // namespace net
"""
        return (harness.replace("@CURSOR_DECL@", cursor_decl)
                       .replace("@ON_SCAN_DONE@", on_scan_done)
                       .replace("@QUALITY@", quality_body)
                       .replace("@SET_POWER@", adapted[adapted.index('extern "C" int gaokun_wifi_set_power(bool want, bool replay) {'):])
                       .replace("@CASE@", case_body)
                       .replace("@START@", scan_start)
                       .replace("@CLEAR@", clear_body)
                       .replace("@PHY@", phy_body)
                       .replace("@SCAN@", scan_body)
                       .replace("@ATTACH@", attach_body))

    def test_wifi_power_scan_phy_and_handover(self):
        self._run_menu(self._net_harness() + "int main() { return net::check_net(); }\n")

    def _run_menu(self, harness, cases=((),)):
        scan_abi = r"""
#pragma once
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <string.h>
#define SHENG_WIFI_SCAN_RESULT_BYTES 0x8e8
#define SHENG_WIFI_SCAN_ELEMENTS 0x8c
#define SHENG_WIFI_SCAN_ELEMENTS_BYTES 0x840
#define SHENG_WIFI_SCAN_TIMESTAMP 0x8d0
#define SHENG_WIFI_CAPS_BYTES 16
struct sheng_wifi_channel { uint32_t version, channel, flags; };
struct sheng_wifi_scan_result {
    uint32_t version;
    sheng_wifi_channel ch;
    int16_t rssi;
    uint16_t beacon_interval, capability;
    uint8_t bssid[6];
    uint8_t pad0[0x60 - 28];
    uint8_t ssid_length;
    uint8_t ssid[32];
    uint8_t pad1[0x8c - 0x60 - 33];
    uint8_t elements[SHENG_WIFI_SCAN_ELEMENTS_BYTES];
    uint16_t elements_length;
    uint8_t pad2[0x8d0 - 0x8c - SHENG_WIFI_SCAN_ELEMENTS_BYTES - 2];
    uint64_t timestamp;
    uint8_t pad3[0x8e8 - 0x8d0 - 8];
};
static inline void sheng_wifi_caps_fill(uint8_t *out) { memset(out, 0, SHENG_WIFI_CAPS_BYTES); out[0] = 0x55; }
static inline bool sheng_wifi_held_stale(uint32_t) { return false; }
static inline void sheng_wifi_scan_result_stamp(sheng_wifi_scan_result *, const uint8_t *, uint16_t, uint32_t, uint64_t, uint32_t) {}
"""
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "WifiScan.h").write_text(scan_abi)
            for hdr in ("WifiScanPolicy.h", "WifiScanResult.h", "IOKit/IOUserClient.h",
                        "IOKit/IOMemoryDescriptor.h", "sys/systm.h", "sys/kern_event.h",
                        "sys/kauth.h", "kern/clock.h"):
                path = Path(tmp) / hdr
                path.parent.mkdir(exist_ok=True)
                path.write_text("#pragma once\n")
            if sys.platform == "win32":
                (Path(tmp) / "sys/errno.h").write_text("#include <errno.h>\n")
            exe = Path(tmp) / "wifi_menu"
            subprocess.run(["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O1", "-pthread",
                            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                            f"-I{tmp}", f"-I{ROOT / 'board/gaokun3/package'}",
                            f"-I{ROOT / 'tests'}", "-x", "c++", "-", "-o", exe],
                           text=True, check=True, input=harness)
            for args in cases:
                subprocess.run([exe, *args], check=True)

    def test_wifi_menu_dispatch(self):
        self._run_menu(self._net_harness() + '#include "wifi_menu_dispatch.cpp"\n',
                       cases=((), ("failed",), ("reopen",), ("ioctl",)))

    def test_wifi_preready_request(self):
        self._run_menu(r"""
#include "GaokunWifiMenu.h"

int main() {
    using namespace gkwlan;
    Reply out{};
    unsigned size = 0;
    PreReadyPower pwrState{};

    // Early read-only bind queries succeed cleanly while WCN6855 firmware is still loading.
    Request drv{}; drv.type = Driver; drv.len = 256;
    assert(preReadyRequest(drv, false, nullptr, 0, out, size, &pwrState) == 0 && size == 256 && !strcmp((char *)out.bytes, "nativewifi 1"));

    Request hw{}; hw.type = Hardware; hw.len = 256;
    assert(preReadyRequest(hw, false, nullptr, 0, out, size, &pwrState) == 0 && size == 256 && !strcmp((char *)out.bytes, "WCN6855"));

    Request pwr{}; pwr.type = Power; pwr.len = 24;
    assert(preReadyRequest(pwr, false, nullptr, 0, out, size, &pwrState) == 0 && size == 24 && out.word[0] == 1 && out.word[1] == 1 && out.word[2] == 0);

    Request st{}; st.type = State; st.len = 0;
    assert(preReadyRequest(st, false, nullptr, 0, out, size, &pwrState) == 0 && size == 0 && st.value == 0);

    Request op{}; op.type = Op; op.len = 0;
    assert(preReadyRequest(op, false, nullptr, 0, out, size, &pwrState) == 0 && op.value == 1);

    Request phy{}; phy.type = Phy; phy.len = 12;
    assert(preReadyRequest(phy, false, nullptr, 0, out, size, &pwrState) == 0 && size == 12 && out.word[0] == 1 && out.word[1] == kPhySupported && out.word[2] == 0);

    Request caps{}; caps.type = Caps; caps.len = SHENG_WIFI_CAPS_BYTES;
    assert(preReadyRequest(caps, false, nullptr, 0, out, size, &pwrState) == 0 && size == SHENG_WIFI_CAPS_BYTES && out.bytes[0] == 0x55);

    Request cc{}; cc.type = CountryCode; cc.len = 3;
    assert(preReadyRequest(cc, false, nullptr, 0, out, size, &pwrState) == 0 && size == 3 && !memcmp(out.bytes, "00\0", 3));

    Request ch{}; ch.type = Supported; ch.len = sizeof(Channels);
    assert(preReadyRequest(ch, false, nullptr, 0, out, size, &pwrState) == 0 && size == sizeof(Channels) && out.bands.version == 1 && out.bands.count == 20);
    assert((out.bands.list[0].flags & 0x80u) != 0);

    Request ssid{}; ssid.type = Ssid; ssid.len = 32;
    assert(preReadyRequest(ssid, false, nullptr, 0, out, size, &pwrState) == ENOENT);

    Request next{}; next.type = Next; next.len = sizeof(Result);
    assert(preReadyRequest(next, false, nullptr, 0, out, size, &pwrState) == EIO);

    // Set operations: radio actions report ENETDOWN; zero-length / short Power SET rejected with EINVAL.
    Request scan{}; scan.type = Scan; scan.len = 64;
    assert(preReadyRequest(scan, true, nullptr, 0, out, size, &pwrState) == ENETDOWN);
    Request assoc{}; assoc.type = Assoc; assoc.len = 64;
    assert(preReadyRequest(assoc, true, nullptr, 0, out, size, &pwrState) == ENETDOWN);

    Request pwrSetZero{}; pwrSetZero.type = Power; pwrSetZero.len = 0;
    assert(preReadyRequest(pwrSetZero, true, nullptr, 0, out, size, &pwrState) == EINVAL);
    uint8_t shortBuf[8]{};
    Request pwrSetShort{}; pwrSetShort.type = Power; pwrSetShort.len = 8;
    assert(preReadyRequest(pwrSetShort, true, shortBuf, 8, out, size, &pwrState) == EINVAL);
    assert(pwrState.consume() == -1);

    // Valid Power SET(0) is retained and consumed cleanly; last valid request wins.
    uint32_t offWords[6] = {1, 1, 0, 0, 0, 0};
    uint32_t onWords[6] = {1, 1, 1, 0, 0, 0};
    Request pwrSet{}; pwrSet.type = Power; pwrSet.len = 24;
    assert(preReadyRequest(pwrSet, true, reinterpret_cast<const uint8_t *>(offWords), 24, out, size, &pwrState) == 0);
    assert(pwrState.consume() == 0);
    assert(pwrState.consume() == -1);
    assert(preReadyRequest(pwrSet, true, reinterpret_cast<const uint8_t *>(offWords), 24, out, size, &pwrState) == 0);
    assert(preReadyRequest(pwrSet, true, reinterpret_cast<const uint8_t *>(onWords), 24, out, size, &pwrState) == 0);
    assert(pwrState.consume() == 1);
    assert(preReadyRequest(pwrSet, true, reinterpret_cast<const uint8_t *>(onWords), 24, out, size, &pwrState) == 0);
    assert(preReadyRequest(pwrSet, true, reinterpret_cast<const uint8_t *>(offWords), 24, out, size, &pwrState) == 0);
    assert(pwrState.consume() == 0);

    // Bounds checks
    Request badLen{}; badLen.type = Driver; badLen.len = dataMax + 1;
    assert(preReadyRequest(badLen, false, nullptr, 0, out, size, &pwrState) == EINVAL);
    Request zeroBuf{}; zeroBuf.type = Power; zeroBuf.len = 0;
    assert(preReadyRequest(zeroBuf, false, nullptr, 0, out, size, &pwrState) == EINVAL);
    return 0;
}
""")

    def test_wifi_mrrs_cfgwrite(self):
        # Verify adapt() lifts Ath12kWifi@61c3fac's 128 B MRRS clamp (0x80000008) to 512 B
        # without clobbering other Device Control bits or non-zero MRRS settings.
        harness = r"""
#include <assert.h>
#include <errno.h>
#include <stdint.h>
static uint32_t gCfg[1024]{};
static uint32_t gPcieCap = 0x70;
static bool cfgValid(uint32_t off, int size) { return (size == 1 || size == 2 || size == 4) && off < 4096 && !(off & (unsigned(size) - 1)); }
static uint32_t cfgOffset(int off) { const uint32_t o = uint32_t(off); return o & 0x80000000u ? gPcieCap + (o & 0x7fffffffu) : o; }
static int cfgWrite(int off, int size, uint32_t v) {
  if (!cfgValid(cfgOffset(off), size)) return EINVAL;
  if (uint32_t(off) == 0x80000008u && size == 2 && !(v & 0x7000u)) v |= 2u << 12;
  const uint32_t o = cfgOffset(off), at = (o & 0xffcu) / 4;
  if (size != 4) {
    const unsigned shift = (size == 2 ? (o & 2) : (o & 3)) * 8;
    const uint32_t mask = (size == 2 ? 0xffffu : 0xffu) << shift;
    v = (gCfg[at] & ~mask) | ((v << shift) & mask);
  }
  gCfg[at] = v;
  return 0;
}
int main() {
  // 128 B clamp (bits 14:12 == 0) is lifted to 512 B (code 2) while preserving lower bits.
  assert(cfgWrite(int(0x80000008u), 2, 0x081fu) == 0);
  assert((gCfg[0x78 / 4] & 0xffffu) == 0x281fu);
  // Explicit non-zero MRRS (e.g. 256 B, code 1) is preserved untouched.
  assert(cfgWrite(int(0x80000008u), 2, 0x181fu) == 0);
  assert((gCfg[0x78 / 4] & 0xffffu) == 0x181fu);
  // Unrelated register writes are untouched.
  assert(cfgWrite(0x04, 2, 0x0006u) == 0);
  assert((gCfg[1] & 0xffffu) == 0x0006u);
  return 0;
}
"""
        port_src = (ROOT / "tools/_lib/wifi/port.py").read_text()
        self.assertIn("if (uint32_t(off) == 0x80000008u && size == 2 && !(v & 0x7000u)) v |= 2u << 12;", port_src)
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "wifi_mrrs"
            subprocess.run(["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O1",
                            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                            "-x", "c++", "-", "-o", exe], text=True, check=True,
                           input=harness)
            subprocess.run([exe], check=True)

    def test_wifi_association_event_patch(self):
        patch = (ROOT / "board/gaokun3/patches/xnu/wifi-association-event.patch").read_text()
        added = "\n".join(line[1:] for line in patch.splitlines()
                          if line.startswith("+") and not line.startswith("+++"))
        self.assertIn("KEV_IEEE80211_CLASS ? MCLBYTES : MLEN", added)
        self.assertIn("m_getcl(wait, MT_DATA, 0)", added)
        harness = r"""
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
typedef uint32_t u_int32_t;
#define MLEN 224u
#define MCLBYTES 2048u
#define KEV_VENDOR_APPLE 1u
#define KEV_IEEE80211_CLASS 6u
#define KEV_MSG_HEADER_SIZE 24u
#define MT_DATA 1
#define relaxed 0
#define os_atomic_inc(p, order) (++*(p))
struct kev_msg {
  uint32_t vendor_code, kev_class, kev_subclass, event_code;
  struct { uint32_t data_length; void *data_ptr; } dv[5];
};
struct mbuf { unsigned m_len; unsigned char data[MCLBYTES]; };
static struct { unsigned kes_toobig, kes_nomem; } kevtstat;
static unsigned small_allocs, cluster_allocs;
static int fail_alloc;
static struct mbuf *m_get(int wait, int type) {
  (void)wait; (void)type; ++small_allocs;
  return fail_alloc ? NULL : (struct mbuf *)calloc(1, sizeof(struct mbuf));
}
static struct mbuf *m_getcl(int wait, int type, int flags) {
  (void)wait; (void)type; (void)flags; ++cluster_allocs;
  return fail_alloc ? NULL : (struct mbuf *)calloc(1, sizeof(struct mbuf));
}
static int check_post(struct kev_msg *event_msg, int wait, unsigned *out_total) {
  struct mbuf *m = NULL;
  u_int32_t total_size;
  int i;
  @EVENT_PATCH@
  if (m == 0) {
    os_atomic_inc(&kevtstat.kes_nomem, relaxed);
    return ENOMEM;
  }
  *out_total = total_size;
  free(m);
  return 0;
}
int main(void) {
  char name[16] = "en0";
  unsigned char payload[540];
  memset(payload, 0x5a, sizeof payload);
  unsigned total = 0;
  struct kev_msg ev = { KEV_VENDOR_APPLE, KEV_IEEE80211_CLASS, 1, 9,
                        {{16, name}, {540, payload}, {0, NULL}, {0, NULL}, {0, NULL}} };
  // 540-byte macOS 27 association result allocates an mbuf cluster instead of failing EMSGSIZE.
  assert(check_post(&ev, 0, &total) == 0 && total == 580 && cluster_allocs == 1 && small_allocs == 0);
  // Small Wi-Fi event stays on single mbuf.
  ev.dv[1].data_length = 4;
  assert(check_post(&ev, 0, &total) == 0 && total == 44 && small_allocs == 1 && cluster_allocs == 1);
  // Non-IEEE80211 540-byte event still rejected with EMSGSIZE.
  ev.dv[1].data_length = 540; ev.kev_class = 1;
  assert(check_post(&ev, 0, &total) == EMSGSIZE && cluster_allocs == 1);
  // Overflow & >MCLBYTES bounds rejected safely.
  ev.kev_class = KEV_IEEE80211_CLASS;
  ev.dv[1].data_length = UINT32_MAX;
  assert(check_post(&ev, 0, &total) == EMSGSIZE);
  ev.dv[1].data_length = MCLBYTES;
  assert(check_post(&ev, 0, &total) == EMSGSIZE);
  ev.dv[1].data_length = MLEN - 40;
  assert(check_post(&ev, 0, &total) == 0 && total == MLEN && small_allocs == 2);
  ev.dv[1].data_length = MCLBYTES - 40;
  assert(check_post(&ev, 0, &total) == 0 && total == MCLBYTES && cluster_allocs == 2);
  ev.vendor_code = KEV_VENDOR_APPLE + 1;
  assert(check_post(&ev, 0, &total) == EMSGSIZE && cluster_allocs == 2);
  ev.vendor_code = KEV_VENDOR_APPLE;
  // Allocation failure maps cleanly to ENOMEM.
  ev.dv[1].data_length = 540; fail_alloc = 1;
  assert(check_post(&ev, 0, &total) == ENOMEM && kevtstat.kes_toobig == 4 && kevtstat.kes_nomem == 1);
  return 0;
}
"""
        # Exercise the actual post-patch allocation and length checks.
        hunk = "\n".join(line[1:] for line in patch.splitlines()
                         if line.startswith((" ", "+")) and not line.startswith("+++"))
        body = hunk[hunk.index("u_int32_t maximum ="):hunk.index("if (m == 0)")]
        harness = harness.replace("@EVENT_PATCH@", body)
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "wifi_assoc_ev"
            subprocess.run(["clang", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O1",
                            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                            "-x", "c", "-", "-o", exe], text=True, check=True,
                           input=harness)
            subprocess.run([exe], check=True)


if __name__ == "__main__":
    unittest.main()
