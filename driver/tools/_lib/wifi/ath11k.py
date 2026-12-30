"""Build only the pinned Galaxy Tab S8 ath11k core for Gaokun3. No kext or device writes.

Upstream: Jakjjeong/UniXNU-gts8wifi, scripts/build-gts8-wifi.py and drivers/Ath11kWifi
(BSD-2-Clause-Patent). Linux and the other upstream components retain their licenses.
All exported sources, dependency checkouts and artifacts stay in the ignored build tree.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess as sp
import sys
from tempfile import TemporaryDirectory

if __package__:
    from .upstream import GTS, GTS_REV, ROOT, export
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from upstream import GTS, GTS_REV, ROOT, export

OUT = ROOT / ".build/wifi"
MODULE = OUT / "Ath12kWifi"
MODULE_REV = "61c3fac122ccfdc54c4adc70eae93c545918928c"
RECIPE_HASH = "ae0eea910e60a9d0feddf1b8c78fc090021592b2b9063182b9f2ba9ca620bbb0"
TARGET = "arm64e-apple-ios27.0"
SCAN_ABI = 2
SCAN_FREQUENCIES = 64
TX_REV = 1
# The pinned module and wire ABI can remain identical after changes to the
# generated worker. Tie the cached core to this local build recipe as well.
GENERATOR_SHA256 = hashlib.sha256(Path(__file__).read_text(encoding="utf-8").encode()).hexdigest()


def require(ok, reason):
    if not ok:
        raise SystemExit(reason)


def output(*cmd):
    return sp.check_output(cmd, text=True).strip()


def publish_scan_counter(source):
    """Pair the platform observer's atomic generation read with its sole writer."""
    old = "nw_wifi_stats.scans++; if (nw_events.scan_done) nw_events.scan_done();"
    require(source.count(old) == 1 and source.count("nw_wifi_stats.scans") == 1,
            "Wi-Fi mainline scan completion drift")
    return source.replace(old, "__atomic_add_fetch(&nw_wifi_stats.scans, 1u, __ATOMIC_RELEASE); "
                          "if (nw_events.scan_done) nw_events.scan_done();")


def scan_api(header):
    """Add declarations to both private exports. Keep the event table and wire ABI intact."""
    # The menu filters out unsupported bands before creating a request.
    # A 384 byte control buffer fits one SSID and all 64 u32 frequencies.
    limit = "#define NW_WIFI_SCAN_FREQUENCIES_MAX 32\n"
    require(header.count(limit) == 1, "Wi-Fi scan frequency capacity drift")
    header = header.replace(limit, f"#define NW_WIFI_SCAN_FREQUENCIES_MAX {SCAN_FREQUENCIES}\n")
    marker = "int nw_wifi_scan_frequencies("
    require(header.count(marker) == 1 and "nw_wifi_scan_request_v1" not in header and
            "nw_wifi_scan_completion_v1" not in header, "Wi-Fi scan API drift")
    return header.replace(marker, """/* Return <0 on rejection, 0 on new work, 1 on coalescing or ack only.
 * The ticket is written only on success. Read completion only in scan_done on the worker. */
int nw_wifi_scan_request_v1(uint64_t *ticket, const uint8_t *ssid, size_t len, const uint32_t *mhz, size_t count);
uint64_t nw_wifi_scan_completion_v1(void);
""" + marker)


# Both snapshots run on the wireless worker under bss_lock. Keep the selected
# pointers off the kernel stack. heard_at() adds only nondecreasing wake offsets
# to the raw stamps, so the same stable order works for UI and GET_BSS.
BSS_PICK = """static void pick_bss(struct cfg80211_internal_bss **picked, unsigned limit,
                     unsigned *count, unsigned *connected,
                     struct cfg80211_internal_bss *entry, bool joined) {
  unsigned lo = joined ? 0 : *connected, hi = joined ? *connected : *count;
  while (lo < hi) {
    unsigned mid = lo + (hi - lo) / 2;
    if (time_after(entry->ts, picked[mid]->ts)) hi = mid;
    else lo = mid + 1;
  }
  if (lo == limit) return;
  if (*count < limit) (*count)++;
  if (joined && *connected < limit) (*connected)++;
  memmove(picked + lo + 1, picked + lo, (*count - lo - 1) * sizeof(*picked));
  picked[lo] = entry;
}
"""


def section(source, first, last, replacement):
    require(source.count(first) == 1 and source.count(last) == 1 and
            source.index(first) < source.index(last), "Wi-Fi core drift: " + first)
    return source[:source.index(first)] + replacement + source[source.index(last):]


def adapt_control(source):
    """Adapt the pinned worker only. Preserve the control protocol and generation."""
    def edit(old, new):
        nonlocal source
        require(source.count(old) == 1, "Wi-Fi control drift: " + old)
        source = source.replace(old, new)

    edit("  request->req.ssids = (void *)((u8 *)request + ssid_offset);\n"
         "  request->req.n_ssids = ssid_bytes / 33;",
         "  request->req.n_ssids = ssid_bytes / 33;\n"
         "  request->req.ssids = request->req.n_ssids ? (void *)((u8 *)request + ssid_offset) : NULL;")
    # A frequency within the menu API's range may be absent from this wiphy.
    # Keep the other channels. The existing flag and empty-list checks still apply.
    edit("    struct ieee80211_channel *channel = ieee80211_get_channel(wiphy, get_unaligned_le32(freqs + i * 4));",
         """    u32 mhz = get_unaligned_le32(freqs + i * 4);
    struct ieee80211_channel *channel = ieee80211_get_channel(wiphy, mhz);
    if (!channel && mhz >= 2400 && mhz <= 7125) continue;""")
    edit("if (freq_bytes) continue;", "if (freq_bytes || band == NL80211_BAND_6GHZ) continue;")
    edit("request->req.scan_start = jiffies;", "(void)lx_now_ms();\n  request->req.scan_start = jiffies;")
    # SCAN_DONE has no per-request id. Do not publish a replacement while
    # cfg80211 owns a request or its pending completion. The existing worker
    # keeps the UI slot, its original deadline and cancellation handling.
    marker = "int nw_cfg80211_event_send("
    edit(marker, "static bool scan_pending(void);\n" + marker)
    marker = "  if (observer.event) observer.event(view.header.operation,"
    edit(marker, "  if (view.header.operation == NW_CONTROL_SCAN_REQUEST && scan_pending()) return NW_CONTROL_BUSY;\n" + marker)
    marker = "static int snapshot_build("
    edit(marker, BSS_PICK + marker)
    source = section(source, "  rcu_read_lock(); spin_lock_bh(&rdev->bss_lock);",
                     "    struct bss_snapshot *item = kmalloc(", """  static struct cfg80211_internal_bss *picked[256];
  unsigned selected = 0, connected = 0;
  (void)lx_now_ms();
  rcu_read_lock(); spin_lock_bh(&rdev->bss_lock);
  cfg80211_bss_expire(rdev);
  const struct wireless_dev *wdev = primary ? primary->ieee80211_ptr : NULL;
  struct cfg80211_internal_bss *entry;
  list_for_each_entry(entry, &rdev->bss_list, list) {
    const struct cfg80211_bss_ies *ies = rcu_dereference(entry->pub.ies);
    if (!ies || !entry->pub.channel || ies->len > 7800) continue;
    bool joined = wdev && wdev->connected &&
      (wdev->links[0].client.current_bss == entry ||
       ether_addr_equal(entry->pub.bssid, wdev->u.client.connected_addr));
    pick_bss(picked, ARRAY_SIZE(picked), &selected, &connected, entry, joined);
  }
  for (; count < selected; count++) {
    entry = picked[count];
    const struct cfg80211_bss_ies *ies = rcu_dereference(entry->pub.ies);
    if (memory + sizeof(struct bss_snapshot) + ies->len + 192 > 512 * 1024) break;
""")
    edit("memory += sizeof(*item) + ies->len + 192; count++;\n  }",
         "memory += sizeof(*item) + ies->len + 192;\n  }\n  memset(picked, 0, selected * sizeof(*picked));")
    edit("static bool radio_enabled = true;", "static bool radio_enabled = true;\nstatic bool teardown_pending;")
    # native_request normally reopens a closed interface. It must not defeat
    # an unfinished disconnect between two worker passes.
    edit("  if (!radio_enabled && request->header.operation",
         "  if (teardown_pending) return NW_CONTROL_BUSY;\n  if (!radio_enabled && request->header.operation")
    edit("  owner = 0; generation++; snapshot_free();", "  owner = 0; generation++; teardown_pending = false; snapshot_free();")
    edit("  radio_enabled = true; sa_query_registered = false;",
         "  radio_enabled = true; teardown_pending = false; sa_query_registered = false;")
    return section(source, "int nw_cfg80211_begin_attempt(void) {", "static void ready(struct work_struct *work)", """static bool scan_pending(void) {
  if (!primary || !primary->ieee80211_ptr || !primary->ieee80211_ptr->wiphy) return false;
  struct cfg80211_registered_device *rdev = wiphy_to_rdev(primary->ieee80211_ptr->wiphy);
  return rdev->scan_req || rdev->scan_msg;
}
static int change_interface(bool enable, bool attempt) {
  if (attempt && (!owner || !primary)) return -ENOTCONN;
  if (attempt && !radio_enabled) return -ERFKILL;
  if (!primary) return -ENODEV;
  bool pending = teardown_pending || scan_pending();
  if (!attempt && !pending && radio_enabled == enable && (!enable || netif_running(primary))) return 0;
  struct net_device *dev = primary;
  u64 session = owner, previous = generation;
  teardown_pending = true;
  if (attempt || !enable) {
    rtnl_lock();
    if (!enable) radio_enabled = false;
    dev_close(dev); netif_carrier_off(dev); snapshot_free();
    rtnl_unlock();
  }
  /* An aborted scan must reach the supplicant on its original generation.
   * Never pump callbacks under RTNL. A late message can span worker passes. */
  if (attempt || !enable || pending) {
    for (unsigned i = 0; i < 64; i++) {
      if (lx_pump()) continue;
      if (!scan_pending()) break;
      lx_idle(1);
    }
    rcu_barrier();
  }
  rtnl_lock();
  if (dev != primary || session != owner || previous != generation) {
    teardown_pending = false;
    rtnl_unlock(); return attempt ? -ENOTCONN : -EBUSY;
  }
  if (scan_pending()) { rtnl_unlock(); return -EBUSY; }
  generation++; snapshot_free();
  int result = enable ? dev_open(dev, NULL) : 0;
  if (!attempt) radio_enabled = enable && !result;
  teardown_pending = false;
  rtnl_unlock(); return result;
}
int nw_cfg80211_begin_attempt(void) { return change_interface(true, true); }
int nw_cfg80211_set_power(int enabled) { return change_interface(!!enabled, false); }
""")


def mainline_scans(source):
    """Carry request identity across boundary_lock release, including a dequeued cancel."""
    source = publish_scan_counter(source)

    def edit(old, new, count=1):
        nonlocal source
        require(source.count(old) == count, "Wi-Fi scan ownership drift: " + old)
        source = source.replace(old, new)

    marker = "static void scan_snapshot("
    edit(marker, """/* Under boundary_lock. A cancel/replacement can arrive between the
 * observer's initial check and acquisition of bss_lock. */
static bool scan_blocked(void) {
  return ui.operation || radio.pending || !radio.enabled;
}
""" + BSS_PICK + marker)
    edit("  bss_count = 0;\n  u64 now =", """  static struct cfg80211_internal_bss *picked[UI_BSS_MAX];
  unsigned selected = 0, connected = 0;
  if (scan_blocked()) {
    lx_shared_spin_unlock(&boundary_lock); spin_unlock_bh(&rdev->bss_lock); rcu_read_unlock();
    return;
  }
  bss_count = 0;
  u64 now =""")
    source = section(source, "    /* The joined network always has a place:", "    memcpy(out->bssid,", """    bool joined = status.state >= NW_STA_AUTH && ether_addr_equal(entry->pub.bssid, status.bssid);
    u64 heard = heard_at(entry->ts);
    if (!joined && now > heard && now - heard > HELD_MS) continue;
    pick_bss(picked, UI_BSS_MAX, &selected, &connected, entry, joined);
  }
  for (; bss_count < selected; bss_count++) {
    entry = picked[bss_count];
    const struct cfg80211_bss_ies *ies = rcu_dereference(entry->pub.ies);
    bss_heard[bss_count] = heard_at(entry->ts);
    struct nw_bss_info *out = &bsses[bss_count]; memset(out, 0, sizeof(*out));
""")
    edit("  nw_wifi_stats.bss_seen = bss_count;", """  memset(picked, 0, selected * sizeof(*picked));
  nw_wifi_stats.bss_seen = bss_count;""")
    edit("struct ui_request {", "struct ui_request { u64 scan_id;")
    edit("static bool scan_waiting;", "static u64 scan_waiting, scan_serial, scan_menu;")
    edit("static bool scan_ack_pending;", """static u64 scan_ack_pending;
static u64 scan_completion;
static void scan_cancel(void) {
  if (!scan_ack_pending || scan_ack_pending != scan_menu) scan_ack_pending = scan_waiting;
  scan_waiting = 0;
}
/* Only the wireless worker dispatches events. Preserve the calling frame if nested. */
uint64_t nw_wifi_scan_completion_v1(void) { return scan_completion; }
static void scan_notify(u64 ticket) {
  u64 outer = scan_completion;
  scan_completion = ticket;
  if (nw_events.scan_done) nw_events.scan_done();
  scan_completion = outer;
}""")
    edit("int nw_wifi_scan_frequencies(const u8 *ssid, size_t length, const u32 *mhz, size_t count) {",
         """int nw_wifi_scan_frequencies(const u8 *ssid, size_t length, const u32 *mhz, size_t count) {
  return nw_wifi_scan_request_v1(NULL, ssid, length, mhz, count);
}
int nw_wifi_scan_request_v1(uint64_t *ticket, const u8 *ssid, size_t length, const u32 *mhz, size_t count) {""")
    edit("if (scan_waiting) { lx_shared_spin_unlock(&boundary_lock); return 0; } /* Coalesce duplicate UI scan requests. */",
         """if (scan_waiting) {
    if (ticket) *ticket = scan_menu = scan_waiting;
    lx_shared_spin_unlock(&boundary_lock); return ticket ? 1 : 0;
  }
  if (!++scan_serial) ++scan_serial; /* zero means no request */
  if (ticket) *ticket = scan_menu = scan_serial;""")
    # The existing memcmp of ui and pending must also distinguish identical
    # requests separated by OFF/ON while the worker was sending the first one.
    edit("scan_waiting = true;", "ui.scan_id = scan_waiting = scan_serial;")
    edit("} else scan_ack_pending = true;", """} else {
    if (ticket || !scan_ack_pending) scan_ack_pending = scan_serial;
    lx_shared_spin_unlock(&boundary_lock); return ticket ? 1 : 0;
  }""")
    # A legacy discovery request must not displace the menu's pending cancellation.
    edit("scan_waiting = false; scan_ack_pending = true;", "scan_cancel();", 4)
    # A cancellation callback can reenter the menu or wait behind a power
    # cycle. Snapshot the UI and power state only after the callback.
    edit("""bool scan_ack = scan_ack_pending; scan_ack_pending = false;
  pending = ui; bool power_changing = radio.pending; lx_shared_spin_unlock(&boundary_lock);
  if (scan_ack && nw_events.scan_done) nw_events.scan_done();
  if (power_changing)""",
         """u64 scan_ack = scan_ack_pending; scan_ack_pending = 0;
  if (scan_ack) {
    lx_shared_spin_unlock(&boundary_lock);
    scan_notify(scan_ack);
    lx_shared_spin_lock(&boundary_lock);
  }
  unsigned pending_epoch = epoch;
  pending = ui;
  /* A failed enable leaves a queued scan for the existing retry or timeout. */
  bool defer_ui = radio.pending || (pending.operation == NW_CONTROL_SCAN_REQUEST && !radio.enabled);
  lx_shared_spin_unlock(&boundary_lock);
  if (defer_ui)""")
    # nw_wifi_control_publish only enqueues. Before a successful send retires
    # the UI slot, neither an observed scan nor a command failure is its reply.
    queued = "if (ui.operation == NW_CONTROL_SCAN_REQUEST) { lx_shared_spin_unlock(&boundary_lock); return; }"
    edit("if (dev) scan_snapshot(dev);\n    lx_shared_spin_lock(&boundary_lock); scan_waiting = false;",
         """lx_shared_spin_lock(&boundary_lock);
    if (scan_blocked()) { lx_shared_spin_unlock(&boundary_lock); return; }
    u64 ticket = scan_waiting; lx_shared_spin_unlock(&boundary_lock);
    if (dev && !result) scan_snapshot(dev);
    lx_shared_spin_lock(&boundary_lock);
    if (ticket != scan_waiting || scan_blocked()) { lx_shared_spin_unlock(&boundary_lock); return; }
    scan_waiting = 0;""")
    edit("scan_waiting = false; if (status.state == NW_STA_SCANNING)",
         queued + "\n      u64 ticket = scan_waiting; scan_waiting = 0; if (status.state == NW_STA_SCANNING)")
    edit("if (nw_events.scan_done) nw_events.scan_done(); return;", "if (ticket) scan_notify(ticket); return;", 2)
    edit("__atomic_add_fetch(&nw_wifi_stats.scans, 1u, __ATOMIC_RELEASE); if (ticket) scan_notify(ticket);",
         """if (!result) __atomic_add_fetch(&nw_wifi_stats.scans, 1u, __ATOMIC_RELEASE);
    if (ticket || !result) scan_notify(ticket);""")
    # Join timeout replaces the UI slot and starts a new generation. Retire
    # both queued and published scan tickets before reporting the timeout.
    edit("join_waiting = false; timed_out = true;",
         "join_waiting = false; timed_out = true;\n    if (scan_waiting) scan_cancel();")
    # Defer cleanup to the worker. Neither a second disconnect nor a failed
    # association may overwrite a queued UI request from the callback.
    marker = "static void event(unsigned operation,"
    edit(marker, """static void queue_disconnect(void) {
  if (ui.operation) return;
  if (scan_waiting) scan_cancel();
  memzero_explicit(&ui, sizeof(ui)); ui.operation = NW_CONTROL_DISCONNECT_REQUEST;
}
""" + marker)
    edit("join_waiting = false;\n      clear_connection(NW_STA_IDLE); status.result =",
         "join_waiting = false; queue_disconnect();\n      clear_connection(NW_STA_IDLE); status.result =", 2)
    edit("bool failed_join = join_waiting; join_waiting = false;", """bool failed_join = join_waiting; join_waiting = false;
    if (failed_join || status.state >= NW_STA_AUTH) queue_disconnect();""")
    edit("    } else {\n      nw_wifi_stats.last_err = result;",
         "    } else if (result != -EBUSY) {\n      nw_wifi_stats.last_err = result;")
    # A join accepted while ON is pending cannot run after a failed open.
    # Retire it with that power revision, before a retry or its timeout.
    edit("""      lx_shared_spin_lock(&boundary_lock); if (radio.revision == power_revision) { radio.pending = false; radio.enabled = false; clear_connection(NW_STA_OFF); }
      lx_shared_spin_unlock(&boundary_lock); lx_log(4, "wifi: radio request failed: %d", result);""",
         """      bool failed_join = false;
      lx_shared_spin_lock(&boundary_lock);
      if (radio.revision == power_revision) {
        radio.pending = false; radio.enabled = false; clear_connection(NW_STA_OFF);
        if (power_enabled && join_waiting && ui.operation == NW_CONTROL_JOIN_REQUEST) {
          memzero_explicit(&ui, sizeof(ui)); join_waiting = false;
          status.result = NW_RES_FAILED; failed_join = true;
        }
      }
      lx_shared_spin_unlock(&boundary_lock);
      if (failed_join && nw_events.connect_done) nw_events.connect_done(NW_RES_FAILED);
      lx_log(4, "wifi: radio request failed: %d", result);""")
    # Only this worker dispatches UI events. A nested pump or a callback can
    # supersede the command while begin_attempt() is draining the old scan.
    edit("void nw_mainline_run(void) {", """void nw_mainline_run(void) {
  static bool dispatching;
  if (dispatching) return;
  dispatching = true;""")
    edit("memzero_explicit(&pending, sizeof(pending)); nw_mainline_poll();",
         "memzero_explicit(&pending, sizeof(pending)); nw_mainline_poll(); dispatching = false;", 2)
    edit("""    if (!result) result = nw_cfg80211_event_send(&b);
    if (!result) {
      lx_shared_spin_lock(&boundary_lock);""", """    if (!result && pending.operation != NW_CONTROL_SCAN_REQUEST) {
      lx_shared_spin_lock(&boundary_lock);
      if (radio.pending || pending_epoch != epoch || memcmp(&ui, &pending, sizeof(ui))) result = -EBUSY;
      lx_shared_spin_unlock(&boundary_lock);
    }
    if (!result) result = nw_cfg80211_event_send(&b);
    if (!result || (pending.operation == NW_CONTROL_DISCONNECT_REQUEST &&
                    (result == -ENOTCONN || result == -ERFKILL))) {
      lx_shared_spin_lock(&boundary_lock);""")
    # Publishing drops boundary_lock. A second join to the same network
    # can have identical bytes but must still start its own control generation.
    # Scans have their own ticket and survive unrelated station epoch changes.
    edit("if (!memcmp(&ui, &pending, sizeof(ui))) {",
         """if ((pending.operation == NW_CONTROL_SCAN_REQUEST || pending_epoch == epoch) &&
          !memcmp(&ui, &pending, sizeof(ui))) {""")
    return source


def preserve_tx_cursor(source):
    """The readiness check must not consume a round-robin turn at a budget boundary."""
    probe = "  if (dev->carrier && tx_next_queue(dev) >= 0) lx_netdev_tx_kick(dev);"
    require(source.count(probe) == 1 and source.count("tx_next_queue(dev)") == 2,
            "Wi-Fi TX queue dispatch drift")
    return source.replace(probe, "  /* The kick already checks eligibility without advancing the cursor. */\n"
                          "  lx_netdev_tx_kick(dev);")


def adapt_netdev(source):
    source = preserve_tx_cursor(source)
    for marker in ("  dev->running = true;", "  dev->flags &= ~IFF_UP; notify_device(dev, NETDEV_DOWN);"):
        require(source.count(marker) == 1, "Wi-Fi queue reset drift: " + marker)
        source = source.replace(marker, "  dev->stopped_queues = 0;\n" + marker)
    return source


def adapt_irq_poll(source):
    # A first MSI can request a handoff sweep in the same millisecond
    # as a cold poll. Keep vector routing exact and let lx_pump perform
    # one sweep after the platform has forwarded the entire batch.
    issue = "void lx_irq_raise(unsigned int irq) {"
    poll = "  lx_plat->poll();"
    due = "if (g_irq_polling && t != last_raise)"
    require(all(source.count(token) == 1 for token in (issue, poll, due)),
            "Wi-Fi IRQ poll drift")
    source = source.replace(issue, "static int g_irq_poll_raised;\n" + issue +
                            "\n  if (g_irq_polling) g_irq_poll_raised = 1;\n ")
    source = source.replace(poll, "  g_irq_poll_raised = 0;\n" + poll)
    return source.replace(due, "if (g_irq_polling && (t != last_raise || g_irq_poll_raised))")


def adapt_core(mod):
    for rel, adapt in (("shim/src/lx_rt.c", adapt_irq_poll),
                       ("include/nw_abi.h", scan_api), ("src/nw_netdev.c", adapt_netdev),
                       ("src/nw_cfg80211_control.c", adapt_control), ("src/nw_mainline.c", mainline_scans)):
        path = mod / rel
        path.write_text(adapt(path.read_text()))


def recipe(gts, temp):
    # Use the exact upstream object list, per-source flags and symbol namespacing.
    # Leave out the SM8450 PCIe, MMIO, MSI, firmware and en0 implementations.
    src = gts / "scripts/build-gts8-wifi.py"
    require(hashlib.sha256(src.read_bytes()).hexdigest() == RECIPE_HASH, "Review upstream build recipe first")
    text = src.read_text()
    imports = text[text.index("import hashlib"):text.index("from kernel_target")]
    build = text[text.index("clang = subprocess.check_output"):text.index("for name in ('Gts8WifiStack'")]
    # Remove this run's private scratch path from the driver's __FILE__ strings.
    build = build.replace("jobs = []", "flags.append('-ffile-prefix-map=' + str(OUT) + '=.')\njobs = []", 1)
    script = temp / "compile.py"
    script.write_text(imports + f"""
TRIPLE = {TARGET!r}
OUT = Path(__file__).parent
module = OUT / 'module'
objects = []
def require(ok, reason):
    if not ok:
        raise SystemExit(reason)
""" + build)
    sp.run([sys.executable, "-B", script], check=True)


def check(temp):
    native = ROOT / ".build/native"
    cand = native / "candidate"
    objects = sorted((temp / "driver").glob("*.o"))
    require(len(objects) == 110, "Unexpected number of upstream objects")
    joined = temp / "core.o"
    sp.run(["xcrun", "ld", "-arch", "arm64e", "-r", "-platform_version", "ios",
            "27.0", "27.0", "-o", joined, *objects], check=True)
    nm = Path(output("brew", "--prefix", "llvm")) / "bin/llvm-nm"
    def defined(path):
        return set(output(nm, "-gj", "--defined-only", path).splitlines())
    core = defined(joined)
    needed = set(output(nm, "-uj", joined).splitlines()) - core
    if cand.is_file():
        sha = cand.read_text().strip()
        kernel = native / sha / "kernel.macho"
        require(hashlib.sha256(kernel.read_bytes()).hexdigest() == sha, "Native candidate digest mismatch")
        have = defined(kernel)
        require(not needed - have, f"Missing imports: {sorted(needed - have)}")
        require(not core & have or "_gaokun_ath_report" in have, "Unexpected core symbols in kernel")
    else:
        sha = "bootstrap"
    for api in ("start", "step", "scan", "scan_request_v1", "scan_completion_v1", "connect", "tx_packet", "poll", "stop"):
        require("_nw_wifi_" + api in core, f"Missing upstream API {api}")
    archive = temp / "libAth11kCore.a"
    sp.run(["xcrun", "ar", "rcs", archive, *objects], check=True, env=dict(os.environ, ZERO_AR_DATE="1"))
    identity = json.loads((temp / "module/out/source-identity.json").read_text())
    report = dict(scope="host-only, no board owner or final link", target=TARGET, kernel=sha,
                  gts8wifi=GTS_REV, module=MODULE_REV, scan_abi=SCAN_ABI, tx_rev=TX_REV,
                  generator=GENERATOR_SHA256, source_lock=identity["source_lock_sha256"],
                  sha256=hashlib.sha256(archive.read_bytes()).hexdigest(), objects=len(objects),
                  imports=sorted(needed), unresolved=[], collisions=[])
    result = temp / "ath11k.json"
    result.write_text(json.dumps(report, indent=2) + "\n")
    for file in (archive, result):
        file.replace(OUT / file.name)
    print(f"ath11k core: {len(objects)} objects, {len(needed)} imports, 0 unresolved, 0 collisions. Host only.")


def main():
    # Menu generation imports the Wi-Fi definitions on non-POSIX hosts.
    # Only a build needs to acquire the exclusive output lock.
    import fcntl

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--fetch", action="store_true", help="only prepare the pinned source cache")
    args = ap.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    lock = (OUT / "build.lock").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    with TemporaryDirectory(dir=OUT) as directory:
        temp = Path(directory)
        gts = temp / "gts"
        export(GTS, GTS_REV, gts, "drivers/Ath11kWifi", "scripts/build-gts8-wifi.py")
        overlay = gts / "drivers/Ath11kWifi"
        if MODULE.exists():
            require(output("git", "-C", MODULE, "rev-parse", "HEAD") == MODULE_REV and
                    not output("git", "-C", MODULE, "status", "--porcelain"), "Preserve modified source cache")
        if args.fetch:
            sp.run([sys.executable, "-B", overlay / "fetch.py", MODULE], check=True)
            return
        require(MODULE.is_dir(), "Run make ath11k-fetch first")
        mod = temp / "module"
        export(MODULE, MODULE_REV, mod)
        (mod / "deps").symlink_to(MODULE / "deps", target_is_directory=True)
        sp.run([sys.executable, "-B", "tools/fetch-sources.py", "--check"], cwd=mod, check=True)
        sp.run(["bash", "tools/prepare.sh"], cwd=mod, check=True)
        sp.run([sys.executable, "-B", overlay / "setup.py", mod, "--prepare"], check=True)
        # Modify only the temporary build copy after verifying the source pins.
        adapt_core(mod)
        recipe(gts, temp)
        check(temp)


if __name__ == "__main__":
    main()
