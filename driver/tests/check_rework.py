# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline checks for the published rework source tree. No device required."""
from pathlib import Path
import os
import re
import subprocess as sp
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def host_flags():
    return ["-O1", "-g", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
            "-fno-sanitize-recover=all", "-I", ROOT / "board/gaokun3/native"]


def bluetooth_session(work, common):
    """Exercise the real power callbacks and the same startup conditions as the board."""
    native = ROOT / "board/gaokun3/native"
    inc = (native / "GaokunBtSession.inc").read_text(encoding="utf-8")
    session = (native / "GaokunSession.cpp").read_text(encoding="utf-8")

    def part(start, stop):
        off = session.index(start)
        return session[off:session.index(stop, off)]

    # Substitute IOKit, firmware and MMIO only. Stop before any real device I/O.
    (work / "lifecycle.inc").write_text(inc[inc.index("using BtPower="):], encoding="utf-8")
    gates = (part("    unsigned btSurveyMode", "    const bool usbcSurvey") +
             part("        if(btResident) audioConflicts", "#endif\n") +
             part("        if(btSurvey) audioConflicts", "        static const char *const usbKeys") +
             part("        if(desktop && !launched)", "            if(se6)") +
             part("            if(btResident) publishBtResident();", "#endif\n") + "        }\n")
    (work / "gates.inc").write_text(gates, encoding="utf-8")
    for test, flags in (("session", []), ("fifo", ["-DGK3_TEST_FIFO"])):
        exe = work / ("bt_" + test)
        sp.run(["clang++", "-std=c++17", *common, "-fno-rtti", "-fno-exceptions",
                "-DGK3_BT_TTY=1", *flags, "-I", work,
                ROOT / "tests/bt_tty/session_host.cpp", "-o", exe], check=True)
        sp.run([exe], check=True)
        print("PASS bt_" + test, flush=True)


def bluetooth_bridge(work, common, objects, private, fixture):
    """Link the production C transport and C++ UART worker across the TTY boundary."""
    session = (ROOT / "board/gaokun3/native/GaokunBtSession.inc").read_text(encoding="utf-8")
    uart = (ROOT / "tests/gaokun_bt_uart.cpp").read_text(encoding="utf-8")
    # Reuse the FIFO bus and the actual callback initializer. Only the worker's
    # board bring-up and kernel services are supplied by the host.
    bridge = (uart[uart.index("struct Bus {"):uart.index("struct LevelBus")] +
              session[session.index("void ttyWake("):session.index("int powerOpen(")] +
              session[session.index("void publishBtResident()"):])
    (private / "bridge.inc").write_text(bridge, encoding="utf-8")
    obj, exe = work / "bridge.o", work / "bt_bridge"
    sp.run(["clang", "-std=c11", *common, "-I", private, "-I", ROOT / "tests/bt_tty",
            "-c", fixture / "bridge_tty.c", "-o", obj], check=True)
    sp.run(["clang++", "-std=c++17", *common, "-fno-rtti", "-fno-exceptions",
            "-DGK3_BT_TTY=1", "-I", private,
            fixture / "bridge_host.cpp", obj, *objects, "-o", exe], check=True)
    for case in ("drained", "unread", "rx-handoff", "wrap", "clock-back", "repeated",
                 "short-pair", "two-idles", "silent"):
        sp.run([exe, case], check=True, timeout=15)
        print("PASS bt_bridge", case, flush=True)


def bluetooth(work):
    sp.run([sys.executable, "-B", ROOT / "tests/bt_standby/test_adapter.py"], check=True)
    flags = host_flags()
    board = ROOT / "board/gaokun3"
    qbt = board / "native/qbt"
    common = [*flags, "-I", qbt / "include", "-Wno-unused-parameter", "-Wno-sign-compare"]
    objects = []
    for unit in ("gk_runtime", "qbt_core"):
        obj = work / (unit + ".o")
        sp.run(["clang", "-std=gnu11", *common, "-c", qbt / "src" / (unit + ".c"),
                "-o", obj], check=True)
        objects.append(obj)
    for name in ("gaokun_bt_uart", "gaokun_bt_core", "gaokun_bt_power",
                 "gaokun_bt_rate", "gaokun_bt_resident", "gaokun_bt_saturation",
                 "gaokun_bt_idle", "gaokun_bt_audio_idle", "gaokun_bt_ibs_wake"):
        sp.run(["clang++", "-std=c++17", *common, ROOT / "tests" / (name + ".cpp"),
                *objects, "-o", work / name], check=True)
        sp.run([work / name], check=True)
        print('PASS', name, flush=True)
    sp.run(["clang", "-std=gnu11", *common, ROOT / "tests/gaokun_bt_h4_rx.c",
            *objects, "-o", work / "gaokun_bt_h4_rx"], check=True)
    sp.run([work / "gaokun_bt_h4_rx"], check=True)
    print("PASS gaokun_bt_h4_rx", flush=True)
    sp.run(["clang", "-std=gnu11", *flags, ROOT / "tests/bt_standby/test.c",
            "-o", work / "bt_standby"], check=True)
    sp.run([work / "bt_standby"], check=True)
    sp.run(["clang", "-std=gnu11", *flags, ROOT / "tests/bt_standby/device.c",
            "-o", work / "bt_device"], check=True)
    sp.run([work / "bt_device"], check=True)
    # Compile the same TTY source against deterministic I/O callbacks.
    # Keep stand-ins out of every other translation unit.
    private = work / "xnu_fixture"
    private.mkdir()
    # Empty sys/*.h stubs would also shadow headers pulled in by the host
    # libc. Strip only the XNU imports from this copy of the driver.
    tty, replaced = re.subn(r"^#include <(?:sys|kern|miscfs/devfs)/\w+\.h>$", "",
                            (qbt / "src/qbt_tty.c").read_text(encoding="utf-8"), flags=re.MULTILINE)
    if replaced != 14:
        raise RuntimeError("check qbt_tty.c kernel imports against the host fixture")
    (private / "qbt_tty.c").write_text(tty, encoding="utf-8")
    sp.run(["clang", "-std=c11", *flags, "-I", private, "-I", qbt / "include",
            ROOT / "tests/bt_tty/tty_host.c", *objects, "-o", work / "bt_tty"], check=True)
    sp.run([work / "bt_tty"], check=True)
    print("PASS bt_tty", flush=True)
    bluetooth_bridge(work, common, objects, private, ROOT / "tests/bt_tty")
    bluetooth_session(work, common)
    # Replace every device interaction for the H4 user client test.
    sp.run(["clang", "-std=c11", *flags, ROOT / "tests/hbt_host.c",
            "-o", work / "hbt_host"], check=True)
    sp.run([work / "hbt_host"], check=True, timeout=30)


def pen_platform(work):
    """Offline transport, IF1, HID lift and reconnect checks. No board access."""
    tests = ROOT / "tests"
    sp.run(["clang++", "-std=c++17", *host_flags(), tests / "pen_short_boundaries_host.cpp",
            "-o", work / "pen_short"], check=True)
    sp.run([work / "pen_short"], check=True, timeout=30)
    for name in ("events", "lease", "recovery"):
        exe = work / ("pen_" + name)
        sp.run(["clang++", "-std=c++17", *host_flags(), "-fno-exceptions", "-fno-rtti",
                "-I", tests, tests / "pen_platform" / (name + ".cpp"), "-o", exe], check=True)
        sp.run([exe], check=True, timeout=30)
        print("PASS pen_platform/" + name, flush=True)


def compute(work):
    # No DSP, firmware or external source dependency. Both paths execute on CPU.
    src = ROOT / "tests"
    flags = ["clang++", "-std=c++17", *host_flags()]
    sp.run([*flags, "-ffreestanding", "-I", ROOT / "board/gaokun3/native/Cdsp",
            src / "gaokun_fastrpc_example.cpp", src / "gaokun_fastrpc_lifecycle.cpp",
            "-o", work / "rpc_life"], check=True)
    sp.run([work / "rpc_life"], check=True)
    sp.run([*flags, "-DDNK_HOST_TEST", ROOT / "tools/npu/DnkDot4.cpp",
            src / "test_dnk_dot4.cpp", "-o", work / "dot4"], check=True)
    sp.run([work / "dot4"], check=True)
    sp.run([*flags, "-I", ROOT / "tools/npu", "-I", ROOT / "board/gaokun3/native/Cdsp",
            src / "npu_dot_session.cpp", "-o", work / "npu_dot_session"], check=True)
    sp.run([work / "npu_dot_session"], check=True)
    sp.run([*flags, "-I", ROOT / "tools/npu", "-I", ROOT / "board/gaokun3/native/Cdsp",
            src / "hcdsp_replay.cpp", "-o", work / "hcdsp_replay"], check=True)
    sp.run([work / "hcdsp_replay"], check=True, timeout=30)
    for name in ("npu_checked_dot_host", "npu_checked_dot_dnk"):
        args = ["-DDNK_HOST_TEST", ROOT / "tools/npu/DnkDot4.cpp"] if name.endswith("_dnk") else []
        sp.run([*flags, *args, src / (name + ".cpp"), "-o", work / name], check=True)
        sp.run([work / name], check=True)


def cameras(work):
    for name in ("CameraSensor_test", "campower_host", "camera_nv12_edges", "camera_nv12_host",
                 "camisp_host", "CameraIspHistory_test", "CameraIspHistory_sequence",
                 "camera_raw_host", "camera_slots_host", "camera_slots_counterexamples",
                 "camera_raw_pipeline", "camera_raw_sequence", "camera_raw_timing", "camera_surface_host",
                 "jisp_raw_lowlight", "jisp_raw_holdout",
                 "hisp_raw_route", "camera_rdi_buffer", "cammac_native",
                 "camera_slot_owner_host", "camera_slot_owner_interleavings",
                 "cammac_host", "camera_pipeline_host", "camera_grid_host",
                 "GaokunCciAdapter_test", "GaokunCciAdversarial_test", "GaokunCciIntegration_test"):
        exe = work / name
        extra = []
        if name in ("cammac_native", "camera_surface_host"):
            extra.append(ROOT / "tools/camera/CameraNative.cpp")
        if name == "camera_surface_host":
            extra.append(ROOT / "tests/cammac_sensor.cpp")
        if name == "GaokunCciIntegration_test":
            extra.append(ROOT / "board/gaokun3/native/Camera/GaokunCciIntegration.cpp")
        sp.run(["clang++", "-std=c++17", *host_flags(), ROOT / "tests" / (name + ".cpp"),
                *extra, "-o", exe], check=True)
        sp.run([exe], check=True)
    sp.run([sys.executable, "-B", ROOT / "tests/cammac_static.py"], check=True)
    if sys.platform == "darwin":
        sp.run(["bash", ROOT / "tools/camera/build-mac.sh", work / "camera"], check=True)


def hosts(work):
    compute(work)
    cameras(work)
    pen_platform(work)
    # Exercise both storage providers before an APFS image has been built.
    (work / "GaokunImages.h").write_text(
        "#pragma once\nnamespace GkImages { constexpr uint64_t storeSectors = (36ULL << 30) / 512;\n"
        "constexpr uint8_t storeGuid[16]={1}, storeId[16]={2}; }\n"
    )
    (work / "hx-algo.h").write_text(
        "#pragma once\n#include <stdbool.h>\n#include <stdint.h>\n#include <string.h>\n"
        "#define HX_PIXELS 2400\n#define HIMAX_MAX_TOUCH 10\n"
        "typedef uint8_t u8; typedef uint16_t u16; typedef int16_t s16; typedef int32_t s32;\n"
        "struct input_mt_pos { s16 x, y; };\n"
        "struct hx_track { bool active, palm, anchored; u8 debounce, age, missed; s32 x, y; };\n"
        "struct hx_algo { s32 filter_rate_hz; bool fw_finger, touch_active;\n"
        "  u8 zone_count, touch_start_frames, track_start_debounce, track_fw_lost_frames; u16 gk_split_gaps; struct hx_track tracks[HIMAX_MAX_TOUCH];\n"
        "  bool palm_seen; uint32_t palm_seen_seq, frame_seq; struct { s16 x, y; u8 id; } gk_cancel; };\n"
        "static inline s32 clamp_val(s32 v, s32 lo, s32 hi) { return v < lo ? lo : v > hi ? hi : v; }\n"
        "#ifdef __cplusplus\nextern \"C\" {\n#endif\n"
        "void hx_algo_init_defaults(struct hx_algo *);\n"
        "void hx_preprocess_frame(struct hx_algo *, const u16 *);\n"
        "void hx_detect_macro_zones(struct hx_algo *);\n"
        "void hx_reject_palms(struct hx_algo *);\n"
        "void hx_hand_update(struct hx_algo *);\n"
        "void hx_detect_peaks(struct hx_algo *);\n"
        "void hx_hand_filter(struct hx_algo *);\n"
        "void hx_expand_and_resolve(struct hx_algo *, struct input_mt_pos *, int *);\n"
        "void hx_track_contacts(struct hx_algo *, struct input_mt_pos *, int);\n"
        "int hx_count_stable_tracks(struct hx_algo *);\n"
        "void hx_track_report_pos(const struct hx_algo *, const struct hx_track *, s32 *, s32 *);\n"
        "#ifdef __cplusplus\n}\n#endif\n"
    )
    flags = host_flags()
    sp.run(["clang", "-std=c11", *flags, "-I", ROOT / "efi/usb",
            ROOT / "tests/gaokun_usb_efi_host.c", "-o", work / "usb_efi"], check=True)
    sp.run([work / "usb_efi"], check=True)
    sp.run(["clang", "-std=c11", "-c", *flags, "-I", work,
            ROOT / "board/gaokun3/native/Himax/HimaxFrame.c", "-o", work / "HimaxFrame.o"], check=True)
    sp.run(["clang++", "-std=c++17", *flags, "-I", work,
            ROOT / "tests/gaokun_touch_latency_host.cpp", work / "HimaxFrame.o",
            "-o", work / "gaokun_touch_latency_host"], check=True)
    sp.run([work / "gaokun_touch_latency_host"], check=True)
    print("PASS gaokun_touch_latency_host", flush=True)
    sp.run(["clang++", "-std=c++17", *flags, "-I", work,
            ROOT / "tests/touch_spi_host.cpp", work / "HimaxFrame.o",
            "-o", work / "touch_spi_host"], check=True)
    sp.run([work / "touch_spi_host"], check=True)
    print("PASS touch_spi_host", flush=True)
    bluetooth(work)
    for name in ("gaokun_isa_emu_host", "gaokun_trackpad_host", "gaokun_usb_store_host", "gaokun_usb_media_host",
                 "dcvs_host", "gaokun_dcvs_host", "gaokun_gpu_perf_stats_host", "gaokun_gpu_appusage_host",
                 "gaokun_parallel_host",
                 "gaokun_bo_import_unlock_host",
                 "gaokun_gpu_ifpc_host", "gaokun_scan_fence_host", "gaokun_present_proof_host", "gaokun_perproc_pace_host",
                 "gaokun_wifi_msi_host", "wifi_mhi_transport_host", "gaokun_reference_set_host", "gaokun_wc_frame_host", "gaokun_ro_cache_skip_host",
                 "gaokun_vm_fastpath_host", "gaokun_presenter_publish_host", "gaokun_alias_isolation_host",
                 "gaokun_lid_standby_host", "gaokun_ec_bus_host", "gaokun_ec_smart_charge_host", "gaokun_epss_host",
                 "gaokun_nvme_probe_host", "gaokun_nvme_smart_host", "slbounce_host", "gaokun_apple_smc_host",
                 "gaokun_pm_policy_host", "gaokun_thermal_map_host", "gaokun_dpu_pcc_host", "gaokun_hid_sensors_host",
                 "gaokun_ipcc_host", "gaokun_slpi_codec_host", "gaokun_slpi_als_host", "gaokun_touch_irq_host",
                 "audio_tune_host", "bt_hci_wire_host", "bt_hci_host", "qca_uart_host", "usb_tune_host",
                 "rbt_uart_host", "rbt_recovery_host", "rbt_ibs_host", "kbtlink_host", "lhci_host",
                 "wifi_worker_idle_host", "wifi_installed_fw_host", "touch_window_host",
                 "touch_deadline_host", "touch_idle_deadline_host",
                 "pen_probe_host", "pen_input_host", "panel_tune_host", "nvme_tune_host",
                 "gaokun_interaction_host", "ecocpu_host", "ecopanel_host", "eradio_worker_host",
                 "tcad_host", "tdrag_host", "tdrag_taps", "tpair_host", "tpad_motion_host", "tprec_filter_host", "tspi_fifo_host",
                 "pframe_host", "pfuse_host", "phid_host", "phid_fusion_host", "ppeak_host",
                 "pspitx_host", "pstream_host", "pen_pipeline_host", "ecorr_host", "epalm_host"):
        c = name in ("slbounce_host", "bt_hci_wire_host")
        source = ROOT / "tests" / (name + (".c" if c else ".cpp"))
        compiler = ["clang", "-std=c11"] if c else ["clang++", "-std=c++17"]
        fixture = []
        if name in ("gaokun_nvme_probe_host", "gaokun_nvme_smart_host", "gaokun_usb_media_host", "nvme_tune_host"):
            fixture.extend(["-I", work])
        if name == "gaokun_gpu_appusage_host":
            fixture.extend(["-I", ROOT / "gpu/native"])
        if name == "eradio_worker_host":
            fixture.append("-pthread")
        sp.run([*compiler, *flags, *fixture, source, "-o", work/name], check=True)
        sp.run([work/name], check=True)
        print("PASS", name, flush=True)


def cached_transport_tests():
    """Test exact source revisions when the local build cache is populated."""
    sys.path.insert(0, str(ROOT / "tools/_lib"))
    try:
        from paths import upstream_repo
    finally:
        sys.path.pop(0)
    def cached(path):
        return (path / ".git").exists() or (path / "HEAD").is_file()

    def run(script, *args):
        sp.run([sys.executable, "-B", ROOT / "tests" / script, *args], check=True,
               env=dict(os.environ, GIT_NO_LAZY_FETCH="1"))

    if cached(upstream_repo("QcomIris")):
        run("iris_queue_load.py", "--sanitize")
        sheng = upstream_repo("UniXNU-sheng-latest")
        if not cached(sheng):
            sheng = ROOT / ".build/src/UniXNU-sheng"
        if cached(sheng):
            run("iris_teardown.py", "--sheng", sheng, "--sanitize")
        else:
            print("SKIP iris_teardown without the UniXNU-sheng cache", flush=True)
    else:
        print("SKIP Iris queue and teardown tests without the QcomIris cache", flush=True)

    for root in (ROOT / ".build/src", upstream_repo("Adreno740").parent):
        if (root / "Adreno740/NativeAdrenoVmAlias.h").is_file():
            run("gaokun_physical_index_host.py", "--adreno", root / "Adreno740", "--sanitize")
            if (root / "Adreno650/NativeAdrenoVm.cpp").is_file():
                run("gaokun_map_preflight_host.py", "--src", root, "--sanitize")
                run("gaokun_cache_slice_host.py", "--src", root, "--sanitize")
            else:
                print("SKIP map preflight and cache slices without Adreno650 sources", flush=True)
            break
    else:
        print("SKIP physical index and map preflight without Adreno740 sources", flush=True)

    gts = upstream_repo("UniXNU-gts8wifi")
    module = upstream_repo("Ath12kWifi")
    if not cached(module):
        module = ROOT / ".build/wifi/Ath12kWifi"
    if cached(gts) and cached(module):
        run("wifi_scan/run.py", "--gts", gts, "--module", module)
    else:
        print("SKIP wifi_scan without both Wi-Fi caches", flush=True)


def integration():
    failures = []
    count = 0
    for script, *args in (("usb_c_recovery",), ("usb_store_pressure", "--sanitize"),
                          ("cover_input",), ("pen_input_completion",),
                          ("pen_input_stop",), ("gpu_dispatch_host",), ("gpu_submit_gap",),
                          ("fence_idle_host",), ("perf_loop_host", "--sanitize"),
                          ("present_tune_host", "--sanitize"), ("tloop",), ("tdrag_peer",), ("eadsp_host",),
                          ("ordered_display_host", "--sanitize"), ("gaokun_live_resume_host", "--ubsan"),
                          ("panel_lease_resume", "--ubsan"), ("ubwc_visible", "--ubsan"),
                          ("single_loss_replay", "--asan"),
                          ("ubwc_reblank_host", "--ubsan"), ("ubwc_resume_cycle", "--ubsan"),
                          ("epss_peak_tail_host", "--sanitize"), ("epss_frame_window_host", "--sanitize"),
                          ("epss_dual_tsens_host", "--sanitize"),
                          ("cpu8_wake_host", "--require-peak", "--sanitize"),
                          ("test_gaokun_dp_bringup", "--sanitize"),
                          ("gaokun_present_frames_host", "--sanitize"), ("ecogpu_host",),
                          ("gaokun_gpu_registry_host",), ("gaokun_frame_trace_host", "--sanitize"),
                          ("thermal_pair_host", "--sanitize"), ("ecowake_host", "--sanitize"), ("egate_host", "--sanitize"),
                          ("evm_source_host", "--sanitize"), ("eswap_dispatch",), ("wifi_link_host",),
                          ("gaokun_flush_accounting_host",), ("wifi_worker_wake_host",)):
        print("RUN integration", script, *args, flush=True)
        count += 1
        try:
            sp.run([sys.executable, "-B", ROOT / "tests" / (script + ".py"), *args], check=True)
        except sp.CalledProcessError as exc:
            failures.append((script, exc.returncode))
            print("FAIL integration", script, exc.returncode, file=sys.stderr, flush=True)
    if failures:
        raise SystemExit(f"{len(failures)} of {count} independent integration checks failed: {failures}")
    print("PASS integration", count, flush=True)


if __name__ == "__main__":
    if sys.argv[1:] == ["--compute"]:
        sp.run([sys.executable, "-B", "-m", "unittest", "discover", "-s", ROOT / "tests",
                "-p", "test_npu*.py"], check=True)
        with tempfile.TemporaryDirectory() as tmp:
            compute(Path(tmp))
        sys.exit(0)
    if sys.argv[1:] == ["--camera"]:
        sp.run([sys.executable, "-B", "-m", "unittest", "discover", "-s", ROOT / "tests",
                "-p", "test_camera*.py"], check=True)
        with tempfile.TemporaryDirectory() as tmp:
            cameras(Path(tmp))
        sys.exit(0)
    if sys.argv[1:] == ["--pen"]:
        with tempfile.TemporaryDirectory() as tmp:
            pen_platform(Path(tmp))
        sys.exit(0)
    if sys.argv[1:] == ["--bluetooth"]:
        sp.run([sys.executable, "-B", ROOT / "tests/test_gaokun_bt_build.py"], check=True)
        sp.run([sys.executable, "-B", ROOT / "tests/test_gaokun_bt_adt.py"], check=True)
        with tempfile.TemporaryDirectory() as tmp:
            bluetooth(Path(tmp))
        sys.exit(0)
    sp.run([sys.executable, "-B", "-m", "unittest", "discover", "-s", ROOT / "tests", "-v"], check=True)
    integration()
    cached_transport_tests()
    # The offline harness stays self-contained. A device build also tests
    # the exact pinned solver, native HID descriptor and USB callbacks.
    for required, script in (
        (".build/src/Gaokun3-UniXNU/.git", "ec_tune.py"),
        (".build/src/Gaokun3-UniXNU/.git", "lid_power_replay.py"),
        (".build/src/Gaokun3-UniXNU/.git", "als_backlight_replay.py"),
        (".build/linux/himax/hx-algo.c", "himax_tracker_host.py"),
        (".build/linux/himax/hx-algo.c", "himax_drag_paths.py"),
        (".build/linux/himax/hx-algo.c", "himax_spi_interval.py"),
        (".build/touchref/package/PianoTouch/TouchNative.h", "thid_host.py"),
        (".build/touchref/package/PianoTouch/TouchNative.h", "tnative_spi.py"),
        (".build/src/UniXNU-sheng/.git", "hid_callbacks/run.py"),
        (".build/src/UniXNU-sheng/.git", "hid_callbacks/usb_keyboard.py"),
        (".build/src/UniXNU-sheng/.git", "hid_callbacks/slow_reconnect.py"),
        (".build/src/UniXNU-sheng/.git", "rpad_host.py"),
    ):
        if (ROOT / required).exists():
            sp.run([sys.executable, "-B", ROOT / "tests" / script], check=True)
    with tempfile.TemporaryDirectory() as tmp:
        hosts(Path(tmp))
