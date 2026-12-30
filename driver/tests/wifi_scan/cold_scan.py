# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the generated worker, Apple80211 menu and sheng result reader.
Run with -B. Only the supplied local sources are used, with no fetch or export.
"""
import argparse
import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent


def worker_sources(harness, src, worker, c, cpp):
    """Keep the board loop, wait latch, module step and menu in one replay."""
    read, cut, replace = harness.read, harness.cut, harness.replace
    wifi = read(src / "nw_wifi.c")
    extra = harness.fill(read(HERE / "worker_scan.c.in"), {
        "PENDING": cut(worker, "int nw_mainline_pending(void) {", "unsigned nw_rx_backlog("),
        "WAIT": cut(wifi, "unsigned nw_wifi_wait_ms(", "void nw_wifi_set_platform("),
        "STEP": cut(wifi, "int nw_wifi_step(void) {", "void nw_wifi_stop("),
    })
    # Nested teardown pumps still use the reconnect fixture. Inject RX only on
    # the outer step, as the board would when first entering the dispatcher.
    extra = replace(extra, "nw_wifi_control_poll(); lx_pump();",
                    "nw_wifi_control_poll(); worker_pump(); lx_pump();")
    # Fail allocation before enqueueing, like nw_wifi_control_publish in
    # nw_control.c. A full queue would also detach the session.
    c = replace(c, "static int nw_wifi_control_publish(", "static int reject_scan(void);\n"
                "static int nw_wifi_control_publish(")
    marker = "case NW_CONTROL_SCAN_REQUEST: assert(len<=sizeof scan_bytes);"
    c = replace(c, marker, "case NW_CONTROL_SCAN_REQUEST:\n"
                "      if (reject_scan()) return NW_CONTROL_NO_MEMORY;\n"
                "      assert(len<=sizeof scan_bytes);")
    c = replace(c, "int main(int argc, char **argv) {", extra + "\nint main(int argc, char **argv) {")
    c = replace(c, "  if (argc==2) return cold(", "  if (argc==3) return worker_case(atoi(argv[1]),atoi(argv[2]));\n"
                "  if (argc==2) return cold(")
    cpp = replace(cpp, "static void thread_block(int) { assert(false); }",
                  "static void thread_block(int);")
    cpp = replace(cpp, cut(cpp, "static int assert_wait_timeout(", "void gaokun_wifi_wake_irq()"),
                  "static int assert_wait_timeout(event_t,int,unsigned,int);\n")
    return c, cpp + "\n" + read(HERE / "worker_scan.cpp.in")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream", type=Path, default=HERE.parents[1])
    parser.add_argument("--gts", type=Path, required=True)
    parser.add_argument("--module", type=Path, required=True)
    parser.add_argument("--work", type=Path, required=True)
    parser.add_argument("--check-faults", action="store_true",
                        help="also verify deliberately broken, temporary scan variants")
    args = parser.parse_args()
    tests = args.upstream.resolve() / "tests/wifi_scan"
    mod = args.module.resolve()
    pkg = args.gts.resolve() / "package"
    sys.dont_write_bytecode = True
    spec = importlib.util.spec_from_file_location("wifi_scan_fixture", tests / "run.py")
    harness = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(harness)
    read, cut, fill = harness.read, harness.cut, harness.fill
    core = harness.ath11k
    net = harness.port.adapt_net(harness.port.scan_storage(read(pkg / "Gts8WifiNet.cpp")))
    src = mod / "src"
    worker = core.mainline_scans(read(src / "nw_mainline.c"))
    cfg = core.adapt_control(read(src / "nw_cfg80211_control.c"))
    with tempfile.TemporaryDirectory(dir=args.work.resolve()) as work:
        tmp = Path(work)
        env = dict(os.environ, TMP=work, TEMP=work, TMPDIR=work)
        (tmp / "src").mkdir()
        (tmp / "src/nw_netdev.c").write_bytes(core.adapt_netdev(read(src / "nw_netdev.c")).encode())
        (tmp / "WifiScan.h").write_bytes(harness.port.scan_header(read(pkg / "WifiScan.h")).encode())
        (tmp / "nw_abi.h").write_bytes(core.scan_api(read(mod / "include/nw_abi.h")).encode())
        # Capture only the in-memory sources from the existing reconnect fixture.
        pair = []
        harness.linked = lambda folder, name, c, cpp: pair.append((c, cpp))
        harness.reconnect(tmp, worker, cfg, net)
        [(c, cpp)] = pair
        # Preempt after scan_waiting is released, before the success counter advances.
        publish = "if (!result) __atomic_add_fetch(&nw_wifi_stats.scans,"
        c = "static void (*before_generation)(void);\n" + harness.replace(
            c, publish, "interleave(&before_generation);\n    " + publish)
        # Copy the published bytes before the worker clears its temporary buffer.
        c = harness.replace(c, "static int nw_wifi_control_publish(",
                            "static u8 scan_bytes[384]; static size_t scan_size;\n"
                            "static int nw_wifi_control_publish(")
        c = harness.replace(c, "case NW_CONTROL_SCAN_REQUEST: ++scans;",
                            "case NW_CONTROL_SCAN_REQUEST: assert(len<=sizeof scan_bytes);\n"
                            "      memcpy(scan_bytes,bytes,len); scan_size=len; ++scans;")
        userspace = mod / "userspace"
        driver = read(userspace / "driver_sheng.c")
        cold = fill(read(tests / "cold_scan.c.in"), {
            "RESULT_FIELDS": cut(driver, "static const u8 *sheng_span(", "static int sheng_u32("),
            "SHENG_RESULTS": cut(driver, "static struct wpa_scan_results *sheng_scan_results(",
                                 "static int sheng_authenticate("),
            "FREQUENCIES": cut(read(userspace / "nw_supplicant_frontend.c"),
                               "    size_t bytes; const u8 *frequencies = nw_control_get(event,",
                               "    break;"),
            "SHENG_SCAN": cut(driver, "static int sheng_scan(",
                              "static struct wpa_scan_results *sheng_scan_results("),
        })
        c = harness.replace(c, 'int main(int argc, char **argv) {',
                            cold + '\nint main(int argc, char **argv) {')
        c = harness.replace(c, '  snapshots(); teardown();',
                            '  if (argc==2) return cold(atoi(argv[1]));\n  snapshots(); teardown();')
        cpp = harness.replace(cpp, 'static void post_event(unsigned code,const void *data,size_t length) {',
                              'static unsigned completions, changes;\n'
                              'static void post_event(unsigned code,const void *data,size_t length) {\n'
                              '  completions += code == kEvScanDone; changes += code == kEvScanCacheUpdated;')
        menu = fill(read(tests / "cold_scan.cpp.in"), {
            "ABI": cut(net, "struct apple80211req {", "// request types")
                   + cut(net, "using channel =", "struct assoc_parameters {"),
            "WIRE": cut(net, "void fill_channel(", "// A get that gives no buffer")
                    + cut(net, "int copy_in(", "int copy_association("),
            "BEGIN": cut(net, "    case kScanReq: case kScanReqMultiple: {", "    case kAssociate:"),
            "CLEAR": cut(net, "    case kScanCacheClear:", "    case kLocale: case kCountryCode:"),
            "RESULT": cut(net, "  case kScanResult: {", "  case kCurrentNetwork:"),
            "SUPPORTED": cut(net, "  case kSupportedChannels: case kHwSupportedChannels: {", "  case kScanResult: {"),
        })
        (tmp / "cold.c").write_bytes(c.encode())
        flags = ["-O1", "-Wall", "-Wextra", "-Werror", "-I.", f"-I{src}", f"-I{mod/'include'}", f"-I{pkg}"]

        def run(*command):
            subprocess.run(command, cwd=tmp, env=env, check=True, timeout=30)

        objects = []
        for unit in (tmp / "cold.c", src / "nw_events.c", src / "nw_control_wire.c"):
            obj = unit.stem + ".o"
            run(env.get("CC", "clang"), "-std=gnu11", *flags, "-c", unit, "-o", obj)
            objects.append(obj)

        def build(body, prefix=cpp):
            (tmp / "menu.cpp").write_bytes((prefix + body).encode())
            run(env.get("CXX", "clang++"), "-std=c++17", *flags, "-fno-exceptions", "-fno-rtti",
                "menu.cpp", *objects, "-o", "cold.exe")

        build(menu)
        for scenario in range(43):
            run(tmp / "cold.exe", str(scenario))

        native = tests.parents[1] / "board/gaokun3/native"
        wc, wcpp = worker_sources(harness, src, worker, c, cpp + menu)

        def build_worker(unit, host):
            (tmp / "worker.c").write_bytes(unit.encode())
            (tmp / "worker.cpp").write_bytes(host.encode())
            run(env.get("CC", "clang"), "-std=gnu11", *flags, "-c", "worker.c", "-o", "worker.o")
            run(env.get("CXX", "clang++"), "-std=c++17", *flags, "-fno-exceptions", "-fno-rtti",
                "-I", native, "worker.cpp", "worker.o", *objects[1:], "-o", "worker.exe")

        build_worker(wc, wcpp)
        for state in range(3):
            for traffic in range(3):
                run(tmp / "worker.exe", str(state), str(traffic))
        # Also request during the disconnect pass, before its slot is free.
        run(tmp / "worker.exe", "3", "2")
        # Reject the first publication without another wake or timer.
        for traffic in range(3):
            run(tmp / "worker.exe", "4", str(traffic))
        if not args.check_faults:
            return

        def worker_fault(unit, host, traffic, code, reason, state=0):
            build_worker(unit, host)
            fail = subprocess.run([tmp / "worker.exe", str(state), str(traffic)], cwd=tmp, env=env,
                                  capture_output=True, text=True, timeout=30)
            if fail.returncode != code or fail.stderr.strip() != reason:
                raise AssertionError((fail.returncode, fail.stdout, fail.stderr))
            print(f"expected worker failure state={state} traffic={traffic} exit={code} {reason}", flush=True)

        worker_fault(wc, harness.replace(wcpp, "static void sheng_wifi_wake() { gaokun_wifi_wake_irq(); }",
                                         "static void sheng_wifi_wake() {}"),
                     0, 71, "scan slept through menu wake")
        worker_fault(harness.replace(wc, "nw_mainline_run(); wmi_stuck();",
                                     "if (!nw_wifi_stats.frames) nw_mainline_run(); wmi_stuck();"),
                     wcpp, 2, 72, "scan missed next worker pass")
        worker_fault(wc, harness.replace(wcpp, "      gScanCursor++;",
                                         "      if (!gScanCursor) { lck_mtx_unlock(gLock); return EIO; }\n"
                                         "      gScanCursor++;"),
                     2, 73, "missing first BSS after worker completion")
        worker_fault(harness.replace(wc, "if (!ui.operation || ui.operation == NW_CONTROL_SCAN_REQUEST) {",
                                     "if (!ui.operation || ui.operation == NW_CONTROL_SCAN_REQUEST || "
                                     "ui.operation == NW_CONTROL_DISCONNECT_REQUEST) {"),
                     wcpp, 2, 74, "scan displaced disconnect", state=3)
        worker_fault(wc, harness.replace(wcpp, "thread_wakeup(event_t(&gMsiWake));",
                                         "if (gMsiWake!=1) thread_wakeup(event_t(&gMsiWake));"),
                     0, 75, "wake latch set without waking blocked worker")
        worker_fault(harness.replace(wc, "if (!result || (pending.operation == NW_CONTROL_DISCONNECT_REQUEST &&",
                                     "if (!result || result == NW_CONTROL_NO_MEMORY || "
                                     "(pending.operation == NW_CONTROL_DISCONNECT_REQUEST &&"),
                     wcpp, 0, 76, "unpublished scan lost its ticket", state=4)

        def expect_failure(scenario, code, reason):
            result = subprocess.run([tmp / "cold.exe", str(scenario)], cwd=tmp, env=env,
                                    capture_output=True, text=True, timeout=30)
            if result.returncode != code or result.stderr.strip() != reason:
                raise AssertionError((scenario, result.returncode, result.stdout, result.stderr))
            print(f"expected failure case={scenario} exit={code} {reason}", flush=True)

        # Leave can precede either the success counter or the menu callback.
        undo = "if (gLeaveTicket && gLeaveTicket == gMarkedTicket && gen == gMarkedGeneration) gAir = gAirBeforeRequest;"
        build(menu, harness.replace(cpp, undo, ""))
        for scenario in (22, 23, 27):
            expect_failure(scenario, 77, "cancelled scan suppressed settled rejoin refresh")
        build(menu, harness.replace(cpp, undo, undo.replace(" && gen == gMarkedGeneration", "")))
        for scenario in (25, 26, 29):
            expect_failure(scenario, 78, "successful scan lost its channel mark")
        build(menu, harness.replace(cpp, " && ticket != gMarkedTicket", ""))
        expect_failure(29, 78, "successful scan lost its channel mark")
        build(menu, harness.replace(cpp, undo, undo.replace("gAirBeforeRequest;", "{};")))
        expect_failure(27, 79, "leave erased an earlier successful channel")
        expect_failure(28, 79, "leave erased an earlier successful channel")
        # A second leave and an ACK-only reopen precede OFF/ON. Preserve a
        # counted success, but undo the mark if the scan was cancelled.
        build(menu, harness.replace(cpp, " || gMarkedTicket == gLeaveTicket", ""))
        expect_failure(30, 81, "power cycle kept cancelled scan after ACK replacement")
        build(menu, harness.replace(cpp, "scan_generation() == gMarkedGeneration) gPowerTicket = gMarkedTicket;",
                                    "true) gPowerTicket = gMarkedTicket;"))
        expect_failure(32, 83, "power cycle erased a completed scan")
        power_stale = "if (gScanning != kScanAir || ticket != gAirTicket) {"
        build(menu, harness.replace(cpp, power_stale, "if (published == gMarkedGeneration) {"))
        expect_failure(33, 84, "retired success published into next power cycle")
        build(menu, harness.replace(cpp, "gScanNotifiedGen = gScanCacheGen = published;", ""))
        expect_failure(34, 85, "retired success masked first post-power timeout")
        build(menu, harness.replace(cpp, power_stale, "if (ticket == retired) {"))
        expect_failure(35, 86, "older success crossed replacement power cycle")
        build(menu, harness.replace(cpp, "gPowerTicket && gPowerTicket == gMarkedTicket && admittedGeneration",
                                    "false && gPowerTicket && gPowerTicket == gMarkedTicket && admittedGeneration"))
        expect_failure(36, 81, "power cycle kept cancelled scan after ACK replacement")

        # Original unscoped inputs cannot distinguish this fault from success.
        print("fault: omitted frequency list, replaying original cases 0-7", flush=True)
        build(harness.replace(menu, "frequencies ? mhz : nullptr, frequencies);", "nullptr, 0);"))
        for scenario in range(8):
            run(tmp / "cold.exe", str(scenario))
        for scenario in (8, 9):
            expect_failure(scenario, 41, "missing or incorrect scan frequencies")
        # Return a premature end only after the caller's buffer is validated.
        build(harness.replace(menu, "      gScanCursor++;",
                              "      if (!b.ssid_len) { lck_mtx_unlock(gLock); return EIO; }\n"
                              "      gScanCursor++;"))
        expect_failure(0, 42, "scan result failed at row 0")
        # A lost notification on unsolicited discovery and a no-op clear
        # both leave normal single-pass scans apparently unaffected.
        build(harness.replace(menu, "reset_scan_walk(); gScanNotifiedGen = gScanCacheGen;",
                              "gScanNotifiedGen = gScanCacheGen;"))
        expect_failure(10, 50, "clear failed to rewind scan walk")
        build(menu, harness.replace(cpp, "if (notify) post_event(kEvScanDone, nullptr, 0);",
                                    "if (notify && pending) post_event(kEvScanDone, nullptr, 0);"))
        expect_failure(10, 49, "wrong scan completion count")

        # A young hidden BSS can outlive the last readable name.
        build(harness.replace(menu, "if (needName &&", "if (false && needName &&"))
        expect_failure(14, 52, "idle cache reused with no live named result")

        # A duplicate callback must preserve the update waiting for the last copyout.
        build(menu, harness.replace(cpp, "  if (pending || changed) reset_scan_walk();",
                                    "  if (!pending && !changed) gScanClosing = 0;\n"
                                    "  if (pending || changed) reset_scan_walk();"))
        expect_failure(14, 55, "duplicate callback lost pending cache update")

        # A successful snapshot throttles hidden-only reopens. A timeout does not.
        build(harness.replace(menu, " && !sheng_wifi_air_recent(gScanSnapshotMs, continuous_ms())", ""))
        expect_failure(15, 53, "hidden cache: 33 air scans after 32 reopens")
        build(menu, harness.replace(cpp, "if (notify && changed) {", "if (notify) {"))
        expect_failure(15, 54, "hidden cache: timeout delayed retry")

        # A superseded success can precede or follow the next request.
        missed = "superseded hidden snapshot: no retry 20000 ms after last success"
        build(menu, harness.replace(cpp, "gSupersededMs && gen == gSupersededGen ?", "false ?"))
        expect_failure(39, 89, missed)
        expect_failure(40, 89, missed)
        build(menu, harness.replace(cpp, "(!gSupersededMs || observed != gSupersededGen)", "true"))
        expect_failure(40, 89, missed)

        # Distinguish missing the first refresh from looping after its success.
        build(harness.replace(menu, "if (sheng_wifi_held_stale(b.age_ms)) continue;", ""))
        expect_failure(16, 56, "expired cache: no refresh at 60001 ms")
        build(harness.replace(menu, "!memcmp(b.ssid, hidden, b.ssid_len)", "!b.ssid_len"))
        expect_failure(37, 87, "zero-filled SSIDs suppressed refresh after last name expired")
        # A string-style limit that reserves one byte for NUL loses a valid last octet.
        build(harness.replace(menu, "memcmp(b.ssid, hidden, b.ssid_len)",
                              "memcmp(b.ssid, hidden, b.ssid_len > 31 ? 31 : b.ssid_len)"))
        run(tmp / "cold.exe", "37")
        expect_failure(38, 88, "binary SSID mistaken for hidden after refresh")
        build(harness.replace(menu, "if (expiredRetry && gExpiredRefreshMs)",
                              "if (false && expiredRetry && gExpiredRefreshMs)"))
        expect_failure(16, 57, "expired cache: 34 air scans after 32 reopens")
        build(harness.replace(menu, "youngest - SHENG_WIFI_HELD_MS > checked - gExpiredRefreshMs",
                              "true"))
        expect_failure(16, 58, "expired cache: retry masked newly expired name")
        # Publication can precede the callback, or even the admission of a replacement.
        build(menu, harness.replace(cpp, "refreshed ? gAir.every_ms : 0", "refreshed ? gScanSnapshotMs : 0"))
        expect_failure(18, 59, "expired cache: delayed callback masked expiry")
        build(menu, harness.replace(cpp, " && gen != gMarkedGeneration", ""))
        expect_failure(19, 60, "expired cache: old success masked timeout")
        build(harness.replace(menu, "gExpiredRefreshMs = 0; gMarkedExpiredRetry = expiredRetry;",
                              "gMarkedExpiredRetry = expiredRetry;"))
        expect_failure(20, 61, "expired cache: timeout inherited earlier throttle")
        build(menu, harness.replace(cpp, "if (observed != gMarkedGeneration) {",
                                    "if (false && observed != gMarkedGeneration) {"))
        expect_failure(21, 62, "expired cache: pre-publication replacement masked timeout")
        expect_failure(28, 80, "old success masked replacement cancellation")
        build(menu, harness.replace(cpp, "if (observed != gMarkedGeneration) {",
                                    "if (observed != gMarkedGeneration) { gMarkedExpiredRetry = false;"))
        expect_failure(31, 82, "old success cleared replacement retry window")

        # Rebuilding at the second GET mixes two equal-sized snapshots.
        # The single-row and empty dumps above cannot distinguish this fault.
        broken = harness.replace(c, "if (!index) { int result = snapshot_build(rdev);",
                                 "if (index <= 1) { int result = snapshot_build(rdev);")
        (tmp / "cold.c").write_bytes(broken.encode())
        run(env.get("CC", "clang"), "-std=gnu11", *flags, "-c", "cold.c", "-o", "cold.o")
        build(menu)
        for scenario in range(13):
            subprocess.run([tmp / "cold.exe", str(scenario)], cwd=tmp, env=env,
                           stdout=subprocess.DEVNULL, check=True, timeout=30)
        expect_failure(13, 51, "helper row 1 expected 2 got 4")


if __name__ == "__main__":
    main()
