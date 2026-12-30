"""Pinned Tab S8 macOS network stack. No SM8450 controller, MSI or DRAM addresses."""
import hashlib
import json
import subprocess as sp
from tempfile import TemporaryDirectory
from pathlib import Path

from .ath11k import GENERATOR_SHA256, OUT, MODULE, MODULE_REV, SCAN_ABI, SCAN_FREQUENCIES, TARGET, TX_REV, require, scan_api
from .upstream import GTS, GTS_REV, export


def adapt(src):
    """Use the upstream allocator, config helpers and privileged control socket verbatim
    except for bounded DMA translation, heap overflow and our own health checks.
    Keep the polling worker independent of the Tab's optional MSI controller.
    """
    def part(a, b):
        return src[src.index(a):src.index(b, src.index(a))]

    code = (part("// SPDX", "// Scan test") + part("#include <stdint.h>", "#define LOG") +
            '#define LOG(...) ((void)0)\n' +
            part("namespace {", "// ---- the endpoint") +
            '#include "GaokunAthWorker.inc"\n' +
            part("void *heapAlloc", "// A line equal") +
            part("int macFile", "  static const char *const kNames") +
            '  return gaokun_ath_file(base, data, size);\n}\n' +
            part("// ---- configuration space", "// ---- the scan test") +
            part("// ---- the kernel control", "// gts8-wifi-oslog=") +
            '}\nextern "C" void sheng_wifi_wake(void) { gaokun_wifi_wake_irq(); }\n'
            'extern "C" void gaokun_wifi_msi_quiesce(void) { msiQuiesce(); }\n'
            'extern "C" void native_wifi_logf(int, const char *, ...) {}\n' +
            part('extern "C" int sheng_wifi_file(const char *name, const uint8_t **data, size_t *size) {', "// Called on") +
            part("// Called on", "  uint32_t oslog") +
            '#include "GaokunAthRun.inc"\n}\n')
    # Preserve Tab S8's single IOVA free list. Translate the CPU side of each
    # allocation to one of the ten independent, virtually disjoint WC slabs.
    sig = "uint8_t *window, uint64_t windowPa"
    require(code.count(sig) == 2, "Tab S8 window ABI drift")
    code = '#include <IOKit/IOPlatformExpert.h>\n#include "GaokunAthDma.h"\n' + code.replace(sig, "GaokunAthDma *window, uint64_t windowPa")
    for old, new in (
        # TX and MSI use one sticky wait event. A second flag costs an extra
        # empty pump after each wake and has no independent consumer here.
        ("volatile uint32_t gWake;", ""),
        ("struct { uint8_t *va; uint64_t pa;", "struct { GaokunAthDma *va; uint64_t pa;"),
        ("bool memInit(uint8_t *va, uint64_t pa, uint32_t bytes) {",
         "bool memInit(GaokunAthDma *va, uint64_t pa, uint32_t bytes) {\n"
         "  if (!va || !va->valid(pa, bytes)) return false;"),
        ("bzero(va, 4096);", "bzero(va->base[0], GaokunAthDma::msi);"),
        ("!want || want > gMem.bytes", "!want || want > GaokunAthDma::slab"),
        ("start = (b.off + align - 1) & ~(align - 1)", "start = GaokunAthDma::start(b.off, align, n)"),
        ("    const uint32_t tail = b.size - pad - n;",
         "    auto *cpu = gMem.va->at(start, n);\n    if (!cpu) return nullptr;\n"
         "    const uint32_t tail = b.size - pad - n;"),
        ("bzero(gMem.va + start, n);", "bzero(cpu, n);"),
        ("return gMem.va + start;", "return cpu;"),
        ("  if (!q || q < gMem.va || q >= gMem.va + gMem.bytes) return;\n"
         "  const uint32_t off = uint32_t(q - gMem.va);",
         "  const uint32_t off = gMem.va->offset(q, 1);\n  if (off == gMem.bytes) return;"),
        ("memMap(void *p, size_t, int)", "memMap(void *p, size_t len, int)"),
        ("  return q >= gMem.va && q < gMem.va + gMem.bytes ? gMem.pa + uint64_t(q - gMem.va) : 0;",
         "  const uint32_t off = gMem.va->offset(q, len);\n  return off < gMem.bytes ? gMem.pa + off : 0;"),
        ("void *heapAlloc(size_t n) {", "void *heapAlloc(size_t n) {\n  if (n > SIZE_MAX - 16) return nullptr;"),
        ("  const uint32_t o = cfgOffset(off), w", "  if (!v || !cfgValid(cfgOffset(off), size)) return EINVAL;\n  const uint32_t o = cfgOffset(off), w"),
        ("  const uint32_t o = cfgOffset(off), at",
         "  if (!cfgValid(cfgOffset(off), size)) return EINVAL;\n"
         "  // Keep PCIe Device Control MRRS at 512 B (code 2) instead of Ath12kWifi@61c3fac's 128 B clamp.\n"
         "  if (uint32_t(off) == 0x80000008u && size == 2 && !(v & 0x7000u)) v |= 2u << 12;\n"
         "  const uint32_t o = cfgOffset(off), at"),
    ):
        require(code.count(old) == 1, "Tab S8 adapter drift: " + old)
        code = code.replace(old, new)
    return code


def _guard_join_events(src):
    """Commit station transitions under gLock, then publish only while current."""
    def edit(old, new, count=1):
        nonlocal src
        require(src.count(old) == count, "Tab S8 wifi-net join drift: " + old)
        src = src.replace(old, new)

    # nw_wifi_connect only queues. The drain, wake and network callbacks must
    # all run unlocked and can synchronously select another station.
    edit('      // Consult the physical snapshot too:',
         '      unsigned generation = join_generation();\n'
         '      // Consult the physical snapshot too:')
    edit('int error = drain_disconnect();', 'int error = drain_disconnect(generation);')
    edit('      char pass[65];',
         '      lck_mtx_lock(gLock);\n'
         '      if (!gPower) { lck_mtx_unlock(gLock); return ENETDOWN; }\n'
         '      if (generation != join_generation()) { lck_mtx_unlock(gLock); return EBUSY; }\n'
         '      char pass[65];')
    edit('      gAssocResult = kAssocPending;',
         '      advance_join_generation();\n'
         '      gAssocResult = kAssocPending;')
    edit('      if (!r) sheng_wifi_wake();\n      else { gAssocResult = kAssocFailed;',
         '      if (r) { gAssocResult = kAssocFailed;')
    edit('      memset(pass, 0, sizeof pass); memset(&a, 0, sizeof a);',
         '      lck_mtx_unlock(gLock);\n'
         '      if (!r) sheng_wifi_wake();\n'
         '      memset(pass, 0, sizeof pass); memset(&a, 0, sizeof a);')
    # A switch can itself be superseded while draining the previous station.
    edit('int drain_disconnect() {\n  disconnect_user(); sheng_wifi_wake();',
         'int drain_disconnect(unsigned &generation) {\n'
         '  disconnect_user(&generation);')
    edit('    if (current.state < NW_STA_AUTH) return 0;',
         '    if (generation != join_generation()) return EBUSY;\n'
         '    if (current.state < NW_STA_AUTH) return 0;')

    edit('void post_link_down(bool involuntary, int reason) {\n  post_link(false);',
         'bool post_network_names(unsigned generation) {\n'
         '  if (generation != join_generation()) return false;\n'
         '  post_event(kEvSsidChanged, nullptr, 0);\n'
         '  if (generation != join_generation()) return false;\n'
         '  post_event(kEvBssidChanged, nullptr, 0);\n'
         '  return generation == join_generation();\n'
         '}\n'
         'void post_link_down(bool involuntary, int reason, unsigned generation) {\n'
         '  if (generation != join_generation()) return;\n'
         '  post_link(false);\n'
         '  if (generation != join_generation()) return;')
    edit('post_event(kEvSsidChanged, nullptr, 0); post_event(kEvBssidChanged, nullptr, 0);',
         'if (!post_network_names(generation)) return;', 2)

    # Check again after copying the current AP, before passing the payload to KEV.
    edit('void post_association_result() {',
         'void post_association_result(unsigned generation) {\n'
         '  if (generation != join_generation()) return;')
    edit('    post_event(kEvAssocDone, &event, sizeof event);',
         '    if (generation == join_generation()) post_event(kEvAssocDone, &event, sizeof event);')
    edit('void on_connect_done(int result) {\n',
         'void on_connect_done(int result) {\n  lck_mtx_lock(gLock);\n')
    # The worker clears a failed attempt before notifying us without its lock.
    # A newer join may already own gJoinPending when the old failure arrives.
    check = '  if (result == NW_RES_OK && snapshot.state != NW_STA_UP) {'
    edit(check, '  if (result != NW_RES_OK && snapshot.state >= NW_STA_AUTH) { lck_mtx_unlock(gLock); return; }\n'
         + check)
    for message in ('ignore join completion after explicit disconnect', 'ignore authorization without an active link'):
        marker = '    log(6, "wifi-net: ' + message
        edit(marker, '    lck_mtx_unlock(gLock);\n' + marker)
    edit('  log(6, "wifi-net: join finished:',
         '  // The supplicant can reconnect without any new kAssociate.\n'
         '  const unsigned generation = advance_join_generation();\n'
         '  lck_mtx_unlock(gLock);\n'
         '  if (generation != join_generation()) return;\n'
         '  log(6, "wifi-net: join finished:')
    edit('  post_link(result == NW_RES_OK);\n  if (pending) post_association_result();',
         '  post_link(result == NW_RES_OK);\n'
         '  if (result != NW_RES_OK) refresh_link_quality();\n'
         '  if (generation != join_generation() || gLinkSuppressed || !gPower) return;\n'
         '  if (pending) post_association_result(generation);\n'
         '  if (generation != join_generation() || gLinkSuppressed || !gPower) return;')
    edit('    link_event ev; memset(&ev, 0, sizeof ev); ev.rssi = st.signal_dbm;',
         '    if (generation != join_generation() || st.state != NW_STA_UP) return;\n'
         '    link_event ev; memset(&ev, 0, sizeof ev); ev.rssi = st.signal_dbm;')
    # The worker drops boundary_lock before invoking link_lost. It has already
    # cleared the lost station, so AUTH or later belongs to a replacement.
    edit('void on_link_lost(int reason) {\n',
         'void on_link_lost(int reason) {\n'
         '  lck_mtx_lock(gLock);\n'
         '  nw_wifi_status snapshot; nw_wifi_status_get(&snapshot);\n'
         '  if (!gPower || gLinkSuppressed || snapshot.state >= NW_STA_AUTH) { lck_mtx_unlock(gLock); return; }\n')
    edit('  post_link_down(true, reason);',
         '  const unsigned generation = advance_join_generation();\n'
         '  lck_mtx_unlock(gLock);\n'
         '  post_link_down(true, reason, generation);')
    # Signal delivery also follows boundary_lock release. Its saved UP state
    # alone says nothing about the station currently exposed to Apple80211.
    edit('  link_event event{}; event.rssi = status->signal_dbm;',
         '  const unsigned generation = join_generation();\n'
         '  nw_wifi_status current; nw_wifi_status_get(&current);\n'
         '  if (generation != join_generation() || current.state != NW_STA_UP || current.signal_dbm != status->signal_dbm ||\n'
         '      memcmp(current.bssid, status->bssid, sizeof current.bssid) ||\n'
         '      current.ssid_len != status->ssid_len || memcmp(current.ssid, status->ssid, sizeof current.ssid)) return;\n'
         '  link_event event{}; event.rssi = status->signal_dbm;')
    return src


def scan_header(src):
    """Read the mixed-band list before filtering to usable 2.4 and 5 GHz entries."""
    for key, old, new in (("CHANNELS_READ", 64, 128), ("FREQUENCIES", 32, SCAN_FREQUENCIES)):
        marker = f"#define SHENG_WIFI_SCAN_{key} {old}u "
        require(src.count(marker) == 1, "Wi-Fi channel window drift " + key)
        src = src.replace(marker, f"#define SHENG_WIFI_SCAN_{key} {new}u ")
    return src


def scan_storage(src):
    # Put parsed SSIDs behind the expanded request and keep both compile-time
    # size checks tied to the same offset in the pinned Out union.
    for marker in ("0x600 >= SHENG_WIFI_SCAN_MULTIPLE_CHANNELS",
                   "0x600 + sizeof(sheng_wifi_scan_multiple)", "out.raw + 0x600"):
        require(src.count(marker) == 1, "Wi-Fi parsed SSID offset drift")
        src = src.replace(marker, marker.replace("0x600", "0x900"))
    return src


def adapt_net(src):
    """Adapt Tab S8's Gts8WifiNet.cpp for gaokun3:
    1. Tap inbound Ethernet frames into /dev/bpf via bpf_tap_in() before stripping
       the 14-byte header so IPConfiguration's router ARP probe completes immediately
       instead of stalling IPv4/DNS publish for 60 s.
    2. Make APPLE80211_IOC_POWER (power=1) idempotent when the radio is already on.
       Otherwise `nw_wifi_power(1)` unconditionally calls `clear_connection(NW_STA_IDLE)`,
       dropping active associations or aborting in-flight auto-join scans on redundant
       `setairportpower en0 on` / airportd power assertions.
    3. Post APPLE80211_M_SCAN_CACHE_UPDATED (event 15) at most once per completed
       scan generation when a normal end-of-list kScanResult walk actually delivered
       at least one non-stale record (never on aged-only skips, failed BSS lookups,
       copy_out failures, or repeated reads of the same unchanged cache).
    4. Report accurate supported/active PHY modes (802.11a/b/g/n/ac) matching
       Ath12kWifi@61c3fac src/nw_sta.c negotiated HT (len>=26) and 5 GHz VHT
       (len>=12 with valid HT) rules without overstating 802.11ax.
    5. Apply any deferred pre-ready Power SET (recorded while WCN6855 firmware was
       still loading) inside sheng_wifi_net_start() before auto-join starts.
    """
    ev_old = 'enum { kEvPowerChanged = 1, kEvSsidChanged = 2, kEvBssidChanged = 3, kEvLinkChanged = 4, kEvAssocDone = 9, kEvScanDone = 10 };'
    ev_new = 'enum { kEvPowerChanged = 1, kEvSsidChanged = 2, kEvBssidChanged = 3, kEvLinkChanged = 4, kEvAssocDone = 9, kEvScanDone = 10, kEvScanCacheUpdated = 15 };'
    require(src.count(ev_old) == 1, "Tab S8 wifi-net event enum drift")

    cursor_old = 'unsigned gScanCursor, gScanning;'
    cursor_new = (
        'unsigned gScanCursor, gScanning, gScanCacheGen, gScanNotifiedGen = ~0u;\n'
        'enum { kScanAir = 1u, kScanDeferred = 2u };\n'
        'uintptr_t gCachedTicket;\n'
        'uint64_t gAirTicket, gLeaveTicket;\n'
        '// Link and KEV publication can synchronously start and even finish another join.\n'
        'unsigned gJoinGeneration;\n'
        'unsigned join_generation() { return __atomic_load_n(&gJoinGeneration, __ATOMIC_ACQUIRE); }\n'
        'unsigned advance_join_generation() { return __atomic_add_fetch(&gJoinGeneration, 1u, __ATOMIC_ACQ_REL); }\n'
        'uint64_t gScanWalk, gScanClosingWalk;\n'
        'unsigned gScanOutstanding, gScanClosing;\n'
        'bool gScanCopyFailed;\n'
        'bool gScanDelivered = false, gLivePowerSet = false;\n'
        'bool gScanRefreshAfterPower;\n'
        'unsigned gSupersededGen;\n'
        'uint64_t gSupersededMs;\n'
        '// Under gLock. A copyout may sleep through a clear, a new scan or a power cycle.\n'
        'void advance_scan_walk() {\n'
        '  ++gScanWalk; gScanCursor = 0; gScanOutstanding = 0; gScanDelivered = false;\n'
        '  gScanCopyFailed = false;\n'
        '}\n'
        'void reset_scan_walk() { gScanClosing = 0; advance_scan_walk(); }\n'
        'unsigned scan_generation() {\n'
        '  return static_cast<unsigned>(__atomic_load_n(&nw_wifi_stats.scans, __ATOMIC_ACQUIRE));\n'
        '}\n'
        '// Under gLock. The worker may have published a replacement before its callback.\n'
        'bool mark_scan_cache_update() {\n'
        '  const bool notify = gScanNotifiedGen != gScanCacheGen && gScanCacheGen == scan_generation();\n'
        '  if (notify) gScanNotifiedGen = gScanCacheGen;\n'
        '  return notify;\n'
        '}\n'
        'void reset_power_scan() {\n'
        '  gScanning = 0;\n'
        '  // Power changes retire the walk but the module retains its old rows.\n'
        '  gScanRefreshAfterPower = gPower; gLeaveTicket = 0; gSupersededMs = 0;\n'
        '  reset_scan_walk(); gScanNotifiedGen = gScanCacheGen = scan_generation();\n'
        '}'
    )
    require(src.count(cursor_old) == 1, "Tab S8 wifi-net scan cursor decl drift")

    scan_done_old = 'void on_scan_done() { __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE); gScanCursor = 0; post_event(kEvScanDone, nullptr, 0); }'
    scan_done_new = (
        '// One admitted menu request at a time. Keep the previous channel ages under gLock.\n'
        'static decltype(gAir) gAirBeforeRequest;\n'
        '// One worker can be between releasing a scan ticket and publishing success.\n'
        '// Keep its history with and without the replacement until that callback.\n'
        'static decltype(gAir) gRetiredAir, gRetiredWithRequest;\n'
        'static uint64_t gRetiredTicket;\n'
        'static unsigned gRetiredGeneration;\n'
        'static uint64_t gMarkedTicket, gPowerTicket, gScanSnapshotMs;\n'
        'static uint64_t gExpiredRefreshMs;\n'
        'static bool gMarkedExpiredRetry;\n'
        'static unsigned gMarkedGeneration;\n'
        'void finish_scan(bool cached, uint64_t ticket) {\n'
        '  lck_mtx_lock(gLock);\n'
        '  // A dequeued thread call may resume after OFF/ON or a new air scan.\n'
        '  if (cached && (!(gScanning & kScanDeferred) || ticket != gCachedTicket)) { lck_mtx_unlock(gLock); return; }\n'
        '  // An untagged discovery can own the publication gap. Its success\n'
        '  // cannot confirm a cancelled menu ticket when the ACK arrives.\n'
        '  if (!cached && !ticket) gRetiredTicket = 0;\n'
        '  // OFF may have raced the gap between releasing a ticket and counting\n'
        '  // success. Resolve its channel history before a rejoin can settle.\n'
        '  if (!cached && ticket && gPowerTicket) {\n'
        '    const uint64_t retired = gPowerTicket; gPowerTicket = 0;\n'
        '    const unsigned published = scan_generation();\n'
        '    if (gRetiredTicket && ticket == gRetiredTicket && published != gRetiredGeneration) {\n'
        '      gAirBeforeRequest = gRetiredAir;\n'
        '      // A later OFF may have cancelled the replacement after this counter\n'
        '      // advanced. An ACK-only reopen has no channel mark of its own.\n'
        '      const bool live = gScanning == kScanAir && gAirTicket == gMarkedTicket;\n'
        '      gAir = live ? gRetiredWithRequest : gRetiredAir;\n'
        '    }\n'
        '    gRetiredTicket = 0;\n'
        '    if (retired == gMarkedTicket && (ticket != retired || published == gMarkedGeneration))\n'
        '      gAir = gAirBeforeRequest;\n'
        '    // The single worker can still be completing an even older scan. Only\n'
        '    // a live post-ON ticket may publish this completion into the new cycle.\n'
        '    if (gScanning != kScanAir || ticket != gAirTicket) {\n'
        '      gScanNotifiedGen = gScanCacheGen = published;\n'
        '      if (gScanning == kScanAir) gMarkedGeneration = published;\n'
        '      lck_mtx_unlock(gLock); return;\n'
        '    }\n'
        '  }\n'
        '  // A previous acknowledgement may already be waiting for this lock.\n'
        '  if (!cached && gScanning && (gScanning != kScanAir || ticket != gAirTicket)) {\n'
        '    // The worker releases its ticket before incrementing scans. A replacement\n'
        '    // in that gap cannot count this generation as proof of its own success.\n'
        '    const unsigned observed = scan_generation();\n'
        '    // The old success cannot retire the new request, but its age starts\n'
        '    // now. A timeout of the replacement must not renew a hidden-only cache.\n'
        '    if (observed != gScanCacheGen && (!gSupersededMs || observed != gSupersededGen)) {\n'
        '      gSupersededGen = observed; gSupersededMs = continuous_ms();\n'
        '    }\n'
        '    if (observed != gMarkedGeneration) {\n'
        '      // Rebase the replacement without clearing its retry flag. It may still\n'
        '      // succeed. An ACK-only reopen can also supersede the marked success\n'
        '      // itself, in which case its generation must still protect the mark.\n'
        '      if (gScanning == kScanAir && ticket != gMarkedTicket) gMarkedGeneration = observed;\n'
        '    }\n'
        '    lck_mtx_unlock(gLock); return;\n'
        '  }\n'
        '  // nw_mainline.c increments scans before SCAN_DONE, never for a cancel,\n'
        '  // timeout or cached reply. Discovery can finish without a menu request.\n'
        '  const unsigned gen = scan_generation();\n'
        '  // A reopen while DISCONNECT is queued can replace the ACK ticket, but\n'
        '  // only another admitted scan can replace the channel mark.\n'
        '  if (gLeaveTicket && gLeaveTicket == gMarkedTicket && gen == gMarkedGeneration) gAir = gAirBeforeRequest;\n'
        '  gLeaveTicket = 0;\n'
        '  const bool changed = gen != gScanCacheGen;\n'
        '  const bool pending = gScanning != 0;\n'
        '  gScanning = 0;\n'
        '  if (pending || changed) reset_scan_walk();\n'
        '  gScanCacheGen = gen;\n'
        '  nw_wifi_status raw{};\n'
        '  if (gPower && (pending || changed)) nw_wifi_status_get(&raw);\n'
        '  const bool notify = gPower && (pending || changed) && raw.state != NW_STA_OFF;\n'
        '  if (notify && changed) {\n'
        '    gScanRefreshAfterPower = false;\n'
        '    gScanSnapshotMs = gSupersededMs && gen == gSupersededGen ? gSupersededMs : continuous_ms();\n'
        '    // A previous success can still be waiting for gLock when a replacement times out.\n'
        '    const bool refreshed = !cached && gMarkedExpiredRetry && ticket == gMarkedTicket && gen != gMarkedGeneration;\n'
        '    gExpiredRefreshMs = refreshed ? gAir.every_ms : 0;\n'
        '  }\n'
        '  gSupersededMs = 0;\n'
        '  if (!notify && changed) gScanNotifiedGen = gen;\n'
        '  lck_mtx_unlock(gLock);\n'
        '  if (notify) post_event(kEvScanDone, nullptr, 0);\n'
        '}\n'
        'void on_scan_done() { finish_scan(false, nw_wifi_scan_completion_v1()); }'
    )
    require(src.count(scan_done_old) == 1, "Tab S8 wifi-net on_scan_done drift")

    scan_cached_old = 'if (scanType == kScanTypeCached && nw_wifi_bss_count() > 0) { gScanCursor = 0; gResultsShown = 24; return 0; }'
    scan_cached_new = (
        '// Decide after taking the menu lock: a scan may complete while we wait.\n'
        '      lck_mtx_lock(gLock);\n'
        '      if (!gPower || st.state == NW_STA_OFF) { lck_mtx_unlock(gLock); return ENETDOWN; }\n'
        '      // Refresh an idle radio on the first menu request after ON.\n'
        '      bool expiredRetry = false;\n'
        '      if (scanType == kScanTypeCached && !(gScanRefreshAfterPower && st.state == NW_STA_IDLE)) {\n'
        '        // A hidden BSS alone cannot fill the idle menu. Reuse a recent snapshot\n'
        '        // so reading it after scan-done does not immediately start another scan.\n'
        '        const bool needName = st.state == NW_STA_IDLE && !sheng_wifi_air_recent(gScanSnapshotMs, continuous_ms());\n'
        '        nw_bss_info b;\n'
        '        uint32_t youngest = ~0u;\n'
        '        int i = 0, n = nw_wifi_bss_count();\n'
        '        for (; i < n; ++i) {\n'
        '          if (nw_wifi_bss_get(i, &b)) break;\n'
        '          if (b.age_ms < youngest) youngest = b.age_ms;\n'
        '          if (sheng_wifi_held_stale(b.age_ms)) continue;\n'
        '          // A hidden beacon can keep the SSID length and zero every byte.\n'
        '          // Compare the full name so a binary SSID containing NUL still counts.\n'
        '          static const uint8_t hidden[sizeof b.ssid] = {};\n'
        '          if (needName && (b.ssid_len > sizeof hidden || !memcmp(b.ssid, hidden, b.ssid_len))) continue;\n'
        '          reset_scan_walk(); gResultsShown = 24; lck_mtx_unlock(gLock); return 0;\n'
        '        }\n'
        '        // A wildcard refresh may return only the same old cfg80211 rows.\n'
        '        // Count from admission, since a row can expire before the callback takes gLock.\n'
        '        expiredRetry = st.state == NW_STA_IDLE && !frequencies && !ssidLength &&\n'
        '                       n > 0 && i == n && sheng_wifi_held_stale(youngest);\n'
        '        if (expiredRetry && gExpiredRefreshMs) {\n'
        '          const uint64_t checked = continuous_ms();\n'
        '          if (sheng_wifi_air_recent(gExpiredRefreshMs, checked) &&\n'
        '              youngest - SHENG_WIFI_HELD_MS > checked - gExpiredRefreshMs && scan_generation() == gScanCacheGen) {\n'
        '            reset_scan_walk(); gResultsShown = 24; lck_mtx_unlock(gLock); return 0;\n'
        '          }\n'
        '        }\n'
        '      }'
    )
    require(src.count(scan_cached_old) == 1, "Tab S8 wifi-net cached scan cursor drift")

    # The link can settle before the worker acknowledges the cancelled scan.
    # Use confirmed channels for admission, leaving the mark intact in case the
    # previous scan publishes its generation before its callback gets the lock.
    history_old = 'if (!sheng_wifi_scan_on_air(&gAir, link,'
    history_new = (
        'const bool unconfirmed = gPowerTicket && gPowerTicket == gMarkedTicket &&\n'
        '                               scan_generation() == gMarkedGeneration;\n'
        '      const auto *history = unconfirmed ? &gAirBeforeRequest : &gAir;\n'
        '      if (!sheng_wifi_scan_on_air(history, link,'
    )
    require(src.count(history_old) == 1, "Tab S8 wifi-net air history drift")

    callback_old = 'void cached_scan_done(thread_call_param_t, thread_call_param_t) { on_scan_done(); }'
    callback_new = ('void cached_scan_done(thread_call_param_t, thread_call_param_t arg) '
                    '{ finish_scan(true, reinterpret_cast<uintptr_t>(arg)); }')
    require(src.count(callback_old) == 1, "Tab S8 cached scan callback drift")
    policy_old = 'const uint64_t now = continuous_ms();'
    require(src.count(policy_old) == 1, "Tab S8 scan policy drift")
    delayed_old = 'if (!gCachedScan) gCachedScan = thread_call_allocate(cached_scan_done, nullptr);'
    delayed_new = (
        '// Share an existing deadline or air scan. A timer must not retire an air request.\n'
        '        if (gScanning) { lck_mtx_unlock(gLock); return 0; }\n'
        '        if (!gCachedScan) gCachedScan = thread_call_allocate(cached_scan_done, nullptr);\n'
        '        if (!gCachedScan) { lck_mtx_unlock(gLock); return ENOMEM; }'
    )
    arm_old = ('gScanning = 1; gScanCursor = 0; gResultsShown = 24; uint64_t at; '
               'clock_interval_to_deadline(2000, kMillisecondScale, &at); thread_call_enter_delayed(gCachedScan, at); return 0; }')
    arm_new = (
        'reset_scan_walk();\n'
        '        gScanning = kScanDeferred; gResultsShown = 24;\n'
        '        uint64_t at; clock_interval_to_deadline(2000, kMillisecondScale, &at);\n'
        '        thread_call_enter1_delayed(gCachedScan, reinterpret_cast<thread_call_param_t>(++gCachedTicket), at);\n'
        '        lck_mtx_unlock(gLock); return 0; }'
    )
    require(src.count(delayed_old) == src.count(arm_old) == 1, "Tab S8 cached scan schedule drift")

    # The pinned module only validates and queues under boundary_lock. No callback
    # runs inline. Serialize queue admission with power and invalidate a delayed
    # reply only after success so rejection cannot steal an earlier request.
    scan_start_old = ('const bool merged = __atomic_load_n(&gScanning, __ATOMIC_ACQUIRE) != 0;\n'
                      '      gScanning = 1; gScanCursor = 0;')
    submit_old = 'int result = nw_wifi_scan_frequencies('
    submit_new = 'const unsigned admittedGeneration = scan_generation();\n      int result = nw_wifi_scan_request_v1(&gAirTicket, '
    scan_end_old = ('if (result) { __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE); return ENETDOWN; }\n'
                    '      if (!merged) sheng_wifi_air_mark(&gAir, mhz, frequencies, now);')
    scan_end_new = (
        'if (result < 0) { lck_mtx_unlock(gLock); return ENETDOWN; }\n'
        '      // Only the module knows if a previous request was still in flight.\n'
        '      if (!result) {\n'
        '        gLeaveTicket = 0;\n'
        '        // An idle reopen can precede the cancellation ACK. Do not inherit\n'
        '        // its speculative channels when saving the new rollback point.\n'
        '        if (gPowerTicket && gPowerTicket == gMarkedTicket && admittedGeneration == gMarkedGeneration) {\n'
        '          if (!gRetiredTicket) {\n'
        '            gRetiredTicket = gPowerTicket; gRetiredGeneration = admittedGeneration; gRetiredAir = gAir;\n'
        '          }\n'
        '          gAir = gAirBeforeRequest;\n'
        '        }\n'
        '        if (gRetiredTicket) {\n'
        '          gRetiredWithRequest = gRetiredAir;\n'
        '          sheng_wifi_air_mark(&gRetiredWithRequest, mhz, frequencies, now);\n'
        '        }\n'
        '        gAirBeforeRequest = gAir; gMarkedTicket = gAirTicket;\n'
        '        gExpiredRefreshMs = 0; gMarkedExpiredRetry = expiredRetry;\n'
        '        gMarkedGeneration = admittedGeneration;\n'
        '        sheng_wifi_air_mark(&gAir, mhz, frequencies, now);\n'
        '      }\n'
        '      if (!gScanning) reset_scan_walk();\n'
        '      gScanning = kScanAir;\n'
        '      lck_mtx_unlock(gLock);'
    )
    require(src.count(scan_start_old) == src.count(submit_old) == src.count(scan_end_old) == 1,
            "Tab S8 wifi-net scan submission drift")

    ev_log_old = '  if (code != kEvScanDone || error) log(6, "wifi-net: event %u bytes %u -> %d", code, static_cast<unsigned>(length), error);'
    ev_log_new = '  if ((code != kEvScanDone && code != kEvScanCacheUpdated) || error) log(6, "wifi-net: event %u bytes %u -> %d", code, static_cast<unsigned>(length), error);'
    require(src.count(ev_log_old) == 1, "Tab S8 wifi-net event log drift")

    clear_old = '    case kScanCacheClear: case kLocale: case kCountryCode: case kPowerSave: case kAuthType: case kCipherKey: return 0;'
    clear_new = (
        '    case kScanCacheClear:\n'
        '      lck_mtx_lock(gLock); reset_scan_walk(); gScanNotifiedGen = gScanCacheGen; lck_mtx_unlock(gLock); return 0;\n'
        '    case kLocale: case kCountryCode: case kPowerSave: case kAuthType: case kCipherKey: return 0;'
    )
    require(src.count(clear_old) == 1, "Tab S8 wifi-net kScanCacheClear drift")

    rx_old = (
        '  mbuf_pkthdr_setlen(m, length); mbuf_pkthdr_setrcvif(m, gIf);\n'
        '  mbuf_pkthdr_setheader(m, mbuf_data(m)); mbuf_adj(m, 14);   // the stack wants the Ethernet header apart from the payload'
    )
    rx_new = (
        '  mbuf_pkthdr_setlen(m, length); mbuf_pkthdr_setrcvif(m, gIf);\n'
        '  // Deliver inbound Ethernet frames to /dev/bpf before stripping the 14-byte header:\n'
        '  // ifnet_input() does not call bpf_tap_in(), and macOS IPConfiguration\'s arp_client_detect()\n'
        '  // reads router ARP replies via /dev/bpf (without this tap, RouterARP stalls IPv4/DNS\n'
        '  // publish for 60 s). Lock-free early return when no BPF listener is attached.\n'
        '  bpf_tap_in(gIf, DLT_EN10MB, m, nullptr, 0);\n'
        '  mbuf_pkthdr_setheader(m, mbuf_data(m)); mbuf_adj(m, 14);   // the stack wants the Ethernet header apart from the payload'
    )
    require(src.count(rx_old) == 1, "Tab S8 wifi-net rx bpf_tap_in drift")
    old = (
        '    case kPower: { uint32_t in[6]; if (copy_in(rq, in, sizeof in)) return EFAULT; '
        'gUserJoin = true; gPower = in[2] != 0; log(6, "wifi-net: power set %u", in[2]); '
        'if (!gPower) disconnect_user(); nw_wifi_power(gPower); sheng_wifi_wake(); '
        'post_event(kEvPowerChanged, nullptr, 0); return 0; }'
    )
    new = (
        '    case kPower: {\n'
        '      uint32_t in[6]; if (copy_in(rq, in, sizeof in)) return EFAULT;\n'
        '      return gaokun_wifi_set_power(in[2] != 0, false);\n'
        '    }'
    )
    require(src.count(old) == 1, "Tab S8 wifi-net kPower drift")

    phy_old = '  case kPhyMode: w[0] = 1; w[1] = 0x1 | 0x2 | 0x4 | 0x8 | 0x10 | 0x20 | 0x40; w[2] = st.state == NW_STA_UP ? 0x8 : 0; return copy_out(rq, w, 12);'
    phy_new = (
        '  case kPhyMode: {\n'
        '    // Match Ath12kWifi@61c3fac src/nw_sta.c negotiated PHY rules: HT requires\n'
        '    // a full 26-byte HT Capabilities IE; VHT requires HT + 5 GHz + full 12-byte\n'
        '    // VHT Capabilities IE. nw_sta.c does not negotiate HE (802.11ax) yet.\n'
        '    uint32_t active = 0;\n'
        '    if (st.state == NW_STA_UP) {\n'
        '      bool hasVht = false, hasHt = false;\n'
        '      nw_bss_info b{};\n'
        '      const int count = nw_wifi_bss_count();\n'
        '      for (int i = 0; i < count; ++i) {\n'
        '        if (!nw_wifi_bss_get(i, &b) && !memcmp(b.bssid, st.bssid, 6)) {\n'
        '          const size_t n = b.ie_len <= sizeof(b.ie) ? b.ie_len : sizeof(b.ie);\n'
        '          for (size_t pos = 0; pos + 2 <= n; ) {\n'
        '            const uint8_t id = b.ie[pos], len = b.ie[pos + 1];\n'
        '            if (pos + 2 + len > n) break;\n'
        '            if (id == 45 && len >= 26) hasHt = true;\n'
        '            else if (id == 191 && len >= 12) hasVht = true;\n'
        '            pos += 2 + len;\n'
        '          }\n'
        '          break;\n'
        '        }\n'
        '      }\n'
        '      if (hasHt && hasVht && st.freq_mhz >= 4900) active = 0x80u;\n'
        '      else if (hasHt) active = 0x10u;\n'
        '      else active = st.freq_mhz >= 4900 ? 0x2u : 0x8u;\n'
        '    }\n'
        '    w[0] = 1;\n'
        '    w[1] = 0x1u | 0x2u | 0x4u | 0x8u | 0x10u | 0x80u;\n'
        '    w[2] = active;\n'
        '    return copy_out(rq, w, 12);\n'
        '  }'
    )
    require(src.count(phy_old) == 1, "Tab S8 wifi-net kPhyMode drift")

    scan_old = (
        '  case kScanResult: {\n'
        '    // A held network that has not been heard for a minute is passed over (WifiScanPolicy.h).\n'
        '    nw_bss_info b; const int count = nw_wifi_bss_count();\n'
        '    do {\n'
        '      if (gScanCursor >= static_cast<unsigned>(count) || nw_wifi_bss_get(static_cast<int>(gScanCursor), &b)) { gScanCursor = 0; return EIO; }   // after the last record\n'
        '      gScanCursor++;\n'
        '    } while (sheng_wifi_held_stale(b.age_ms));\n'
        '    fill_result(out.res, b, rq.req_len);\n'
        '    if (gResultsShown < 24) { ++gResultsShown; log(6, "wifi-net: scan result %u: %u MHz, %d dBm, name of %u bytes", gScanCursor, b.freq_mhz, b.signal_dbm, b.ssid_len); }\n'
        '    return copy_out(rq, &out.res, sizeof out.res); }'
    )
    scan_new = (
        '  case kScanResult: {\n'
        '    lck_mtx_lock(gLock);\n'
        '    if (!gPower || st.state == NW_STA_OFF) { lck_mtx_unlock(gLock); return EIO; }\n'
        '    // A held network that has not been heard for a minute is passed over (WifiScanPolicy.h).\n'
        '    nw_bss_info b; const int count = nw_wifi_bss_count();\n'
        '    bool stale;\n'
        '    do {\n'
        '      if (gScanCursor >= static_cast<unsigned>(count)) {\n'
        '        // Rewind immediately. An empty or failed retry cannot retire the last eligible EOF.\n'
        '        bool notify = false;\n'
        '        if (!gScanCopyFailed && (gScanDelivered || gScanOutstanding)) {\n'
        '          gScanClosingWalk = gScanWalk; gScanClosing = gScanOutstanding;\n'
        '          if (!gScanClosing) notify = mark_scan_cache_update();\n'
        '        }\n'
        '        advance_scan_walk();\n'
        '        lck_mtx_unlock(gLock);\n'
        '        if (notify) post_event(kEvScanCacheUpdated, nullptr, 0);\n'
        '        return EIO;\n'
        '      }\n'
        '      if (nw_wifi_bss_get(static_cast<int>(gScanCursor), &b)) {\n'
        '        reset_scan_walk(); lck_mtx_unlock(gLock);\n'
        '        return EIO;\n'
        '      }\n'
        '      stale = sheng_wifi_held_stale(b.age_ms);\n'
        '      if (!stale && (!rq.req_len || !rq.req_data)) { lck_mtx_unlock(gLock); return EINVAL; }\n'
        '      gScanCursor++;\n'
        '    } while (stale);\n'
        '    const uint64_t walk = gScanWalk;\n'
        '    const unsigned cursor = gScanCursor;\n'
        '    ++gScanOutstanding;\n'
        '    const bool show = gResultsShown < 24;\n'
        '    if (show) ++gResultsShown;\n'
        '    lck_mtx_unlock(gLock);\n'
        '    fill_result(out.res, b, rq.req_len);\n'
        '    if (show) log(6, "wifi-net: scan result %u: %u MHz, %d dBm, name of %u bytes", cursor, b.freq_mhz, b.signal_dbm, b.ssid_len);\n'
        '    const int rc = copy_out(rq, &out.res, sizeof out.res);\n'
        '    lck_mtx_lock(gLock);\n'
        '    bool notify = false;\n'
        '    if (walk == gScanWalk) {\n'
        '      --gScanOutstanding;\n'
        '      if (rc) gScanCopyFailed = true; else gScanDelivered = true;\n'
        '    } else if (walk == gScanClosingWalk && gScanClosing) {\n'
        '      // A late copy may finish the preceding walk, never change the current cursor.\n'
        '      if (rc) gScanClosing = 0;\n'
        '      else if (!--gScanClosing) notify = mark_scan_cache_update();\n'
        '    }\n'
        '    lck_mtx_unlock(gLock);\n'
        '    if (notify) post_event(kEvScanCacheUpdated, nullptr, 0);\n'
        '    return rc; }'
    )
    require(src.count(scan_old) == 1, "Tab S8 wifi-net kScanResult drift")

    attach_old = (
        '  bool attached = false;\n'
        '  for (unsigned waited = 0; !(attached = sheng_ethernet_wifi_attach(ethernet_output, request, kernelRequest)) && waited < 30000; waited += 100) IOSleep(100);\n'
        '  if (!attached) { log(3, "wifi-net: no Ethernet controller (ethernet=1) to carry the module\'s frames"); return; }\n'
        '  gIf = sheng_ethernet_ifnet();'
    )
    attach_new = (
        '  auto applyPreReadyPower = []() {\n'
        '    const int pre = gaokun_wifi_consume_preready_power();\n'
        '    if (pre < 0) return;\n'
        '    gUserJoin = true;\n'
        '    const bool want = pre != 0;\n'
        '    nw_wifi_status raw{}; nw_wifi_status_get(&raw);\n'
        '    if (want && gPower && raw.state != NW_STA_OFF) return;\n'
        '    if (!want && !gPower && raw.state == NW_STA_OFF) return;\n'
        '    gPower = want; reset_power_scan();\n'
        '    nw_wifi_power(want); sheng_wifi_wake();\n'
        '    log(6, "wifi-net: applied deferred pre-ready power %u", unsigned(want));\n'
        '  };\n'
        '  lck_mtx_lock(gLock);\n'
        '  applyPreReadyPower();\n'
        '  lck_mtx_unlock(gLock);\n'
        '  bool attached = false;\n'
        '  for (unsigned waited = 0; !(attached = sheng_ethernet_wifi_attach(ethernet_output, request, kernelRequest)) && waited < 30000; waited += 100) IOSleep(100);\n'
        '  if (!attached) { log(3, "wifi-net: no Ethernet controller (ethernet=1) to carry the module\'s frames"); return; }\n'
        '  lck_mtx_lock(gLock);\n'
        '  if (!gLivePowerSet) applyPreReadyPower();\n'
        '  else (void)gaokun_wifi_consume_preready_power();\n'
        '  lck_mtx_unlock(gLock);\n'
        '  gIf = sheng_ethernet_ifnet();'
    )
    require(src.count(attach_old) == 1, "Tab S8 wifi-net attach handover drift")

    # Keep the station snapshot authoritative, including across a reentrant
    # disconnect. XNU serializes and coalesces the resulting metric in if_lqm_update.
    post_old = 'void post_event(uint32_t code, const void *payload, size_t length) {'
    require(src.count(post_old) == 1, "Tab S8 wifi-net event publisher drift")
    post_new = """void refresh_link_quality() {
  // A notification can reenter on another thread. Only the owner calls the KPI.
  constexpr unsigned running = 1, dirty = 2, detached = 4;
  static unsigned pending;
  // Only the elected publisher touches this pair. A failed KPI call must
  // remain retryable even if the station reports the same quality again.
  static decltype(gIf) lastIf;
  static int lastQuality;
  // A null interval can end before the publisher runs, even at the same address.
  if (__atomic_fetch_or(&pending, gIf ? dirty : detached, __ATOMIC_ACQ_REL)) return;
  // A dirty notification may retry a failure once per unchanged sample.
  // Never self-schedule retries or spin on a failing, reentrant KPI.
  decltype(gIf) attemptedIf{};
  int attemptedQuality = 0;
  unsigned failures = 0;
  for (;;) {
    const unsigned events = __atomic_exchange_n(&pending, running, __ATOMIC_ACQ_REL);
    if (events & detached) lastIf = {};
    const auto iface = gIf;
    nw_wifi_status st{};
    if (iface && gPower) nw_wifi_status_get(&st);
    const int rssi = st.signal_dbm;
    // No signal sample yet is UNKNOWN. Never report it as a good link.
    const int q = !gPower || st.state == NW_STA_OFF ? -2 :
                  gLinkSuppressed || st.state != NW_STA_UP || rssi >= 0 || rssi < -127 ? -1 :
                  rssi >= -67 ? 100 : rssi >= -80 ? 50 : 20;
    if (iface != attemptedIf || q != attemptedQuality) {
      attemptedIf = iface;
      attemptedQuality = q;
      failures = 0;
    }
    // Discard a snapshot spanning an observed handover. The queued refresh
    // will read the new station before publishing to the replacement interface.
    if (!iface || iface != gIf) {
      lastIf = {};
    } else if (failures < 2 && (iface != lastIf || q != lastQuality) &&
               !(__atomic_load_n(&pending, __ATOMIC_ACQUIRE) & detached)) {
      if (ifnet_set_link_quality(iface, q)) {
        // ENXIO can mean an attachment gap. Even the old value needs a refresh.
        lastIf = {};
        ++failures;
      } else {
        lastIf = iface;
        lastQuality = q;
      }
    }
    unsigned expected = running;
    if (__atomic_compare_exchange_n(&pending, &expected, 0u, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) return;
  }
}
""" + post_old
    # Do not call into the network family under gLock. Keep disconnect and
    # power requests serialized, even if link publication causes another SET.
    disconnect_head = 'void disconnect_user() {\n'
    disconnect_tail = '  post_link_down(false, 0);\n  if (pending) post_association_result();\n}'
    require(src.count(disconnect_head) == 1 and src.count(disconnect_tail) == 1,
            "Tab S8 wifi-net disconnect drift")
    first = src.index(disconnect_head)
    old_disconnect = src[first:src.index(disconnect_tail, first) + len(disconnect_tail)]
    mark = '  const bool pending = __atomic_exchange_n(&gJoinPending, false, __ATOMIC_ACQ_REL);'
    require(old_disconnect.count(mark) == 1 and old_disconnect.count('return;') == 1
            and old_disconnect.count('  sheng_wifi_wake();\n') == 1, "Tab S8 disconnect order drift")
    prepare, notify = old_disconnect[len(disconnect_head):].split('  sheng_wifi_wake();\n')
    prepare = prepare.replace('return;', 'return false;').replace(mark, mark.replace('const bool ', ''))
    notify = notify.replace('post_link_down(false, 0);', 'post_link_down(false, 0, generation);')
    notify = notify.replace('post_association_result();', 'post_association_result(generation);')
    new_disconnect = (
        'bool prepare_disconnect(bool &pending) {\n' + prepare + '  advance_join_generation();\n  return true;\n}\n'
        'void publish_disconnect(bool pending) {\n'
        '  const unsigned generation = join_generation();\n'
        '  if (!gLinkSuppressed) return;\n' + notify + '\n'
        'void disconnect_user(unsigned *draining = nullptr) {\n'
        '  lck_mtx_lock(gLock);\n'
        '  if (draining && *draining != join_generation()) { lck_mtx_unlock(gLock); return; }\n'
        '  bool pending = false;\n'
        '  const bool notify = prepare_disconnect(pending);\n'
        '  const unsigned generation = join_generation();\n'
        '  // A completed scan may have released its ticket before advancing the counter.\n'
        '  // Wait for the worker callback before deciding whether to undo admission.\n'
        '  if (notify && gScanning == kScanAir && !gLeaveTicket) gLeaveTicket = gAirTicket;\n'
        '  if (draining) *draining = generation;\n'
        '  lck_mtx_unlock(gLock);\n'
        '  if (!notify) return;\n'
        '  sheng_wifi_wake();\n'
        '  if (generation == join_generation()) publish_disconnect(pending);\n'
        '}\n')
    src = src.replace(old_disconnect, new_disconnect)
    if 'void on_connect_done(' in src or '    case kAssociate: {' in src:
        src = _guard_join_events(src)

    # A power-off posts link-down followed by power-changed. Refresh once.
    ev_log_new += '\n  if (code == kEvPowerChanged || (code == kEvLinkChanged && gPower)) refresh_link_quality();'

    # Use the same Apple80211 notification as Tab S8's power ioctl.
    # The poller already sees a powered, idle radio unless a pre-ready power-off ran.
    return (
        'extern "C" int gaokun_wifi_consume_preready_power(void);\n'
        + 'extern "C" int gaokun_wifi_set_power(bool want, bool replay);\n'
        + src.replace(ev_old, ev_new)
             .replace(cursor_old, cursor_new)
             .replace(scan_done_old, scan_done_new)
             .replace(scan_cached_old, scan_cached_new)
             .replace(history_old, history_new)
             .replace(callback_old, callback_new)
             .replace(delayed_old, delayed_new)
             .replace(arm_old, arm_new)
             .replace(scan_start_old, '')
             .replace(submit_old, submit_new)
             .replace(scan_end_old, scan_end_new)
             .replace(post_old, post_new)
             .replace(ev_log_old, ev_log_new)
             .replace(clear_old, clear_new)
             .replace(rx_old, rx_new)
             .replace(old, new)
             .replace(phy_old, phy_new)
             .replace(scan_old, scan_new)
             .replace(attach_old, attach_new)
        + '\nextern "C" void gaokun_wifi_power_ready(void);\n'
        + 'extern "C" void gaokun_wifi_power_ready(void) {\n'
        + '  if (gIf) post_event(kEvPowerChanged, nullptr, 0);\n}\n'
        + '\nextern "C" int gaokun_wifi_set_power(bool want, bool replay) {\n'
        '  // Give a completed live SET priority over an older pre-attach request.\n'
        '  lck_mtx_lock(gLock);\n'
        '  if (replay && gLivePowerSet) { lck_mtx_unlock(gLock); return 0; }\n'
        '  gUserJoin = true; if (!replay) gLivePowerSet = true;\n'
        '  nw_wifi_status raw{}; nw_wifi_status_get(&raw);\n'
        '  if (want && gPower && raw.state != NW_STA_OFF) {\n'
        '    lck_mtx_unlock(gLock);\n'
        '    log(6, "wifi-net: power set 1 (already on, state=%u)", unsigned(raw.state));\n'
        '    post_event(kEvPowerChanged, nullptr, 0);\n'
        '    return 0;\n'
        '  }\n'
        '  // OFF is visible even after a failed apply. Preserve retries, but do not\n'
        '  // disconnect, wake for disconnect or announce the same link loss again.\n'
        '  const bool disconnect = !want && (gPower || raw.state != NW_STA_OFF);\n'
        '  // Admission marks the channels before the worker runs. A short OFF/ON can\n'
        '  // outlive link settling but still be inside the previous rescan window.\n'
        '  // An ACK-only reopen after leave changes gAirTicket before the worker runs.\n'
        '  if (!want && gScanning == kScanAir && gMarkedTicket &&\n'
        '      (gMarkedTicket == gAirTicket || gMarkedTicket == gLeaveTicket) &&\n'
        '      scan_generation() == gMarkedGeneration) gPowerTicket = gMarkedTicket;\n'
        '  gPower = want; reset_power_scan();\n'
        '  bool pending = false;\n'
        '  const bool notify = disconnect && prepare_disconnect(pending);\n'
        '  const unsigned generation = join_generation();\n'
        '  nw_wifi_power(gPower); sheng_wifi_wake();\n'
        '  lck_mtx_unlock(gLock);\n'
        '  if (notify && generation == join_generation()) publish_disconnect(pending);\n'
        '  log(6, "wifi-net: power set %u", unsigned(want));\n'
        '  post_event(kEvPowerChanged, nullptr, 0); return 0;\n'
        '}\n'
    )


def checked_core():
    report = json.loads((OUT / "ath11k.json").read_text())
    require(report.get("gts8wifi") == GTS_REV and report.get("module") == MODULE_REV and
            report.get("target") == TARGET and report.get("generator") == GENERATOR_SHA256 and
            report.get("scan_abi") == SCAN_ABI and report.get("tx_rev") == TX_REV and
            report.get("objects") == 110 and report.get("unresolved") == [] and
            report.get("collisions") == [], "Rebuild ath11k-core")
    data = (OUT / "libAth11kCore.a").read_bytes()
    require(report.get("sha256") == hashlib.sha256(data).hexdigest(), "Rebuild ath11k-core")
    return report, data


def objects(tree, out, cc, includes):
    report, data = checked_core()
    joined = out / "GaokunAthCore.o"
    # ld -r -all_load drops arm64e.kernel archive members on Xcode 27.
    # Pass every object explicitly, as in the upstream relocatable link.
    with TemporaryDirectory(dir=out) as unpack:
        # A concurrent build can replace the shared archive after validation.
        archive = Path(unpack).resolve() / "libAth11kCore.a"
        archive.write_bytes(data)
        del data
        sp.run(["xcrun", "ar", "-x", archive], cwd=unpack, check=True)
        objects = sorted(Path(unpack).glob("*.o"))
        require(len(objects) == report["objects"], "Incomplete core")
        sp.run(["xcrun", "ld", "-arch", "arm64e", "-r", "-platform_version", "ios",
                "27.0", "27.0",
                # XNU links __DATA,__const into read-only __DATA_CONST.
                "-rename_section", "__TEXT", "__const", "__DATA", "__const",
                "-rename_section", "__TEXT", "__cstring", "__DATA", "__const",
                "-o", joined, *objects], check=True)
        require("_nw_wifi_start" in sp.check_output(["xcrun", "nm", "-gj", "-U", joined],
                text=True).splitlines(), "Core dropped by linker")
    result = [joined]
    with TemporaryDirectory(dir=out) as td:
        tmp = Path(td)
        export(GTS, GTS_REV, tmp / "tab", *("package/" + f for f in
               ("Gts8WifiNet.cpp", "Gts8WifiStack.cpp", "WifiScan.h", "WifiScanResult.h", "WifiScanPolicy.h")))
        export(MODULE, MODULE_REV, tmp / "linux", "include")
        header = tmp / "linux/include/nw_abi.h"
        header.write_text(scan_api(header.read_text()))
        pkg = tmp / "tab/package"
        stack = pkg / "Gts8WifiStack.cpp"
        stack.write_text(adapt(stack.read_text()))
        net = pkg / "Gts8WifiNet.cpp"
        scan = pkg / "WifiScan.h"
        scan.write_text(scan_header(scan.read_text()))
        net.write_text(adapt_net(scan_storage(net.read_text())))
        for src in [stack, net]:
            obj = out / (src.stem + ".o")
            cc(tree, src, obj, [*includes, f"-I{tmp}/linux/include", f"-ffile-prefix-map={tmp}=.",
                                "-Wno-sign-conversion", "-Wno-shadow"])
            result.append(obj)
    return result
