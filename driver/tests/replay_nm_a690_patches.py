#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay the A690 plugin source transformations from Git objects, optionally checking AIR on the host."""
import argparse
from contextlib import ExitStack, redirect_stdout
import importlib.util
import io
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import tomllib
from unittest.mock import patch

BUILDER = "tools/_lib/build_nm_a690_plugin.py"
MM = "objc/NativeAdrenoMetalV2/NativeAdrenoMetalV2.mm"
FFI = "rust/native-metal-v2-ffi/src/lib.rs"
AIR = "cpp/air-to-nir/src/"
PM4 = "cpp/pm4-a740/"
PATCHES = ["nm-" + s + ".patch" for s in (
    "air-weather", "objc-weather", "objc-gl-depth-range", "objc-bicubic-linear",
    "objc-resource-completion", "objc-a690-device-props", "objc-ws-async-ro-shadow",
    "objc-lockfree-contents", "ubwc-store", "air-singleflight", "post-submit", "filter-waves")]
RUN = subprocess.run
WRITE = Path.write_text


def git(repo, ref, rel):
    return subprocess.check_output(["git", "-C", repo, "show", f"{ref}:{rel}"])


def fixture(tmp, up, tree, native, pin):
    nm = tmp / "native"
    for repo, ref, dest, paths in [
        (native, pin, nm, [MM, FFI, "Cargo.toml", "objc/NativeAdrenoMetalV2/NativeMetalV2FFI.h",
                       "cpp/air-to-nir/include/air_to_nir/air_cache_cabi.h",
                       "cpp/air-to-nir/include/air_to_nir/air_to_nir_cabi.h",
                       "schema/rust/src/resource.rs", "rust/metal-plan/src/layout.rs",
                       "rust/metal-plan/src/batch_builder.rs", "cpp/air-to-nir/tools/nm_air_precompile.cpp",
                       *["rust/backend-xnu-adreno/src/" + f for f in ("lib.rs", "transport.rs", "abi.rs")],
                       *[AIR + f for f in ("air_to_nir.cpp", "air_to_nir_cabi.cpp", "ir3_pipeline.cpp", "air_cache.cpp")],
                       *[PM4 + f for f in ("src/ib_writer.cpp", "src/sysmem_3d.cpp", "src/gmem_a740.cpp",
                                           "src/emitter.cpp", "include/pm4_a740/ib_writer.hpp",
                                           "include/pm4_a740/gmem_a740.h",
                                           "third_party/mesa-registers/generated/a6xx-pack.xml.h")]]),
        (up, tree, tmp, [BUILDER, "tests/nm_air_singleflight.cpp", "pins/sources.lock.toml", "gpu/nativemetal_a690_fill.inc", "gpu/pm4_a690/a690_compat.hpp",
                         "gpu/pm4_a690/occlusion.inc",
                         *["tools/_lib/" + x for x in ("build_pm4_a690.py", "nm_air_a690.py", "paths.py")],
                         *["gpu/native/" + f for f in PATCHES + ["GaokunAirCache.h", "GaokunPresentProof.h",
                                                                 "GaokunPrivateTile.h"]]])]:
        for path in paths:
            f = dest / path
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_bytes(git(repo, ref, path))
    return nm


def load(tmp):
    sys.path.insert(0, str(tmp / "tools/_lib"))
    spec = importlib.util.spec_from_file_location("plugin", tmp / BUILDER)
    plugin = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(plugin)
    return plugin


def lf_write(self, data, *args, **kwargs):
    # Mirror macOS newline behavior before feeding the generated files to git apply.
    return WRITE(self, data, *args, newline="\n", **kwargs)


def find_object(repos, commit, rel):
    for repo in repos:
        bare = (repo / "HEAD").is_file() and (repo / "objects").is_dir()
        if (bare or (repo / ".git").exists()) and RUN(
                ["git", "-C", repo, "cat-file", "-e", commit + ":" + rel], capture_output=True).returncode == 0:
            return repo
    return None


def replay(p, work, flags, optional):
    events, offsets = [], []
    m9 = "--ws-gmem" in flags
    tiles = "--ws-tiles" in flags
    adaptive = "--ws-adaptive" in flags or m9 or tiles
    post = "--ws-post-submit" in flags or adaptive
    stages = ["stage_full_a690_tree", "stage_recycled_video_planes", "stage_ws_scanout",
              "stage_ws_post_submit", "stage_ws_adaptive", "stage_iosurface_views",
              "stage_ws_tiles", "stage_ws_capture_fix", "stage_ws_gmem", "report_ws_compute_blur"]
    tiers = ["test_recycled_planes", "test_private_memory", "test_air_cache", "test_air_singleflight",
             "run_tier_a_host_e2e",
             "test_heap_ubwc", "test_ws_tiles", "build_signed_arm64e_bundle", "run_tier_b_live_dlopen_probe"]

    def record(name, fn):
        def call(*args, **kwargs):
            events.append(name)
            if fn:
                return fn(*args, **kwargs)
        return call

    def run(cmd, **kw):
        if cmd[0] == "rustc":
            assert "--emit=obj" in cmd and "fill_width.rs" in str(cmd)
            events.append("width-object-skipped")
            return subprocess.CompletedProcess(cmd, 0)
        if cmd[:2] == ["git", "-C"] and cmd[3] == "show":
            name = cmd[4]
            assert name in optional
            events.append("read:" + name.split("/")[-1])
            return RUN(["git", "-C", optional[name], "show", name], **kw)
        assert kw["cwd"].resolve().is_relative_to(work) and kw["check"]
        target = cmd[-1]
        name = Path(target).name if target != "-" else "video-planes"
        events.append(name)
        if cmd[:3] == ["patch", "-p1", "-N"]:
            cmd = ["patch", "-F", "0", "-t", *cmd[1:]]
        elif cmd[:3] == ["git", "apply", "--no-index"]:
            cmd = [*cmd[:3], "--verbose", *cmd[3:]]
        else:
            raise AssertionError(cmd)
        try:
            r = RUN(cmd, capture_output=True, **kw)
        except subprocess.CalledProcessError as exc:
            raise RuntimeError(f"{flags} {name} failed: {(exc.stdout + exc.stderr).decode(errors='replace')}") from exc
        log = (r.stdout + r.stderr).decode(errors="replace")
        assert not re.search(r"with fuzz|skipped patch|reversed .*patch", log, re.I), log
        # A line offset is valid when the postimage is present in full. Check it
        # immediately, before a subsequent patch can legitimately edit the same area.
        RUN(["git", "apply", "--no-index", "--reverse", "--check", target],
            cwd=kw["cwd"], input=kw.get("input"), check=True)
        hits = re.findall(r"offset ([+-]?\d+) lines?", log)
        if hits:
            offsets.append((name, tuple(map(int, hits))))
        return r

    with ExitStack() as ctx:
        ctx.enter_context(patch.object(sys, "argv", [BUILDER, "--work-dir", str(work), *flags]))
        ctx.enter_context(patch.object(os, "umask"))
        ctx.enter_context(patch.object(Path, "write_text", lf_write))
        ctx.enter_context(patch.object(subprocess, "run", run))
        for name in ["check_pins", *stages, *tiers]:
            ctx.enter_context(patch.object(p, name, record(name, getattr(p, name) if name in stages else None)))
        with redirect_stdout(io.StringIO()):
            p.main()

    expected = ["check_pins", stages[0], PATCHES[0], "width-object-skipped", *PATCHES[1:-2]]
    if "--sync-video-planes" in flags:
        expected.extend([stages[1], "read:0008-refresh-recycled-video-surfaces.patch", "video-planes"])
    if "--ws-scanout" in flags:
        expected.extend([stages[2], "read:0042-objc-skip-ws-capture-sync-during-scanout.patch"])
    if post:
        expected.extend([stages[3], PATCHES[-2]])
    if adaptive:
        expected.append(stages[4])
    if tiles or m9:
        expected.append(stages[5])
    if tiles:
        expected.append(stages[6])
    if "--ws-capture-fix" in flags:
        expected.append(stages[7])
    if m9:
        expected.extend([stages[8], PATCHES[-1]])
    if "--ws-compute-blur" in flags:
        expected.append(stages[9])
    expected.extend(tiers if "--sync-video-planes" in flags else tiers[1:])
    if not tiles and not m9:
        expected.remove("test_ws_tiles")
    assert events == expected, (events, expected)
    src = work / "src"
    mm = (src / MM).read_text(encoding="utf-8")
    for mark in ["static std::atomic<uint32_t> gGkM9Flags{0u};", "static inline uint64_t nm_v2_a690_clamp_working_set_bytes("]:
        assert mm.count(mark) == 1
    assert mm.count("sAirStoreEpoch[256]") == 1
    assert mm.count("storeEpoch.fetch_add(") == 1
    counter = "gGkM9Counters[rp.render_mode == NM_RENDER_MODE_GMEM ? 1u : 2u]"
    for mark in ["if (nRoots != 0u)", counter, "nm_a690_configure_filter_waves((m9 & 1u)"]:
        assert mm.count(mark) == int(m9), mark
    if m9:
        assert mm.rindex("if (!sForceSysmem && a690Sysmem") < mm.index("rp.sample_count = passSampleCount") < mm.index(counter)
        assert mm.index("static void nm_v2_init_ca_pacing_from_bootargs(void) {") < mm.index("nm_a690_configure_filter_waves((m9 & 1u)")
    for f, mark in [("ir3_pipeline.cpp", "const bool single_filter ="), ("air_cache.cpp", '"a690-filter-waves-v1"')]:
        assert (src / AIR / f).read_text(encoding="utf-8").count(mark) == int(m9)
    for f, mark in [(FFI, 'pub extern "C" fn nm_v2_gk_present('),
                    ("objc/NativeAdrenoMetalV2/NativeMetalV2FFI.h", "uint32_t nm_v2_gk_present("),
                    (MM, "nm_v2_gk_present(st->_dev, capFence, gkPanelVa)")]:
        assert (src / f).read_text(encoding="utf-8").count(mark) == int(post), mark
    assert not list(work.rglob("*.rej"))
    print("PASS", " ".join(flags) or "base", "local patches", len(set(events) & set(PATCHES)), flush=True)
    return offsets


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--rev", default="HEAD")
    parser.add_argument("--cache-root", action="append", type=Path, default=[],
                        help="additional directory of local Git repositories, including bare caches")
    parser.add_argument("--require-all", action="store_true",
                        help="refuse missing optional scanout, video and SIMD inputs")
    parser.add_argument("--scratch", type=Path, help="existing parent for temporary sources")
    parser.add_argument("--host-air", action="store_true", help="exercise the staged AIR path with the host compiler")
    parser.add_argument("--check-drift", action="store_true", help="also require a bad IR3 context to fail")
    args = parser.parse_args()
    if not __debug__ or not sys.flags.utf8_mode:
        raise SystemExit("Use python -B -X utf8 without -O")
    up = args.repo.resolve()
    os.environ.update(GIT_NO_LAZY_FETCH="1", GIT_TERMINAL_PROMPT="0", LC_ALL="C")
    if os.name == "nt" and not shutil.which("patch"):
        os.environ["PATH"] += os.pathsep + r"C:\Program Files\Git\usr\bin"
    rev = subprocess.check_output(["git", "-C", up, "rev-parse", "--verify", args.rev + "^{tree}"], text=True).strip()
    pins = tomllib.loads(git(up, rev, "pins/sources.lock.toml").decode())
    pin = pins["upstream"]["UniXNU/NativeMetal"]["commit"]
    caches = [up / ".build/upstream", up / ".build/refs", up / ".local/refs"]
    if os.environ.get("GK3_UPSTREAM_DIR"):
        caches.insert(0, Path(os.environ["GK3_UPSTREAM_DIR"]).expanduser().resolve())

    caches[:0] = [path.expanduser().resolve() for path in args.cache_root]

    def cache(name):
        return [base / (name + suffix) for base in caches for suffix in ("-latest", "")]

    native = find_object(cache("NativeMetal"), pin, MM)
    if not native:
        raise SystemExit("Missing pinned NativeMetal object " + pin)
    patches = subprocess.check_output(["git", "-C", up, "ls-tree", "-r", "--name-only", rev,
                                       "gpu/native"], text=True).splitlines()
    assert sorted(PATCHES) == sorted(Path(f).name for f in patches if re.fullmatch(r"gpu/native/nm-.*\.patch", f))
    print("source", rev, "NativeMetal", pin)
    with TemporaryDirectory(dir=args.scratch.resolve() if args.scratch else None) as d:
        tmp = Path(d)
        os.environ.update(TMP=d, TEMP=d, TMPDIR=d, GIT_CEILING_DIRECTORIES=d)
        nm = fixture(tmp, up, rev, native, pin)
        p = load(tmp)
        assert p.PINS["NativeMetal-latest"] == pin
        p.pm4_a690.UPSTREAM_PM4 = nm / PM4
        p.air_a690.NM = nm
        p.air_a690.AIR = nm / "cpp/air-to-nir"
        simd = "crates/metal2vulkan/src/lower/simd/group.rs"
        metalpin = pins["upstream"]["UniXNU/metal2vulkan"]["commit"]
        assert p.PINS["metal2vulkan-latest"] == metalpin
        ref = find_object(cache("metal2vulkan"), metalpin, simd)
        p.air_a690.SIMD = tmp / "group.rs"
        if ref:
            p.air_a690.SIMD.write_bytes(git(ref, metalpin, simd))
        else:
            if args.require_all:
                raise SystemExit("Missing pinned metal2vulkan object " + metalpin)
            print("SKIP metal2vulkan", metalpin, "using inert extraction signature only")
            p.air_a690.SIMD.write_text("pub(super) fn constant_fill_width(m: u32) -> u32 {\n    m\n}\n", encoding="utf-8")
        profiles = [[], ["--ws-post-submit"], ["--ws-adaptive"], ["--ws-tiles"], ["--ws-tiles", "--ws-capture-fix"],
                    ["--ws-gmem"], ["--ws-gmem", "--ws-capture-fix"], ["--ws-gmem", "--ws-capture-fix", "--ws-compute-blur"]]
        video = pins["video_planes"]
        optional = {}
        for flag, sha, rel in [
            ("--ws-scanout", "70ff559de2c9111504cebe9fb01552f7ebe53dc3",
             "patches/native-metal/0042-objc-skip-ws-capture-sync-during-scanout.patch"),
            ("--sync-video-planes", video["commit"], video["patch"]),
        ]:
            repo = find_object(cache("UniXNU-tb710fu"), sha, rel)
            if not repo:
                if args.require_all:
                    raise SystemExit(f"Missing {flag} object {sha}")
                print("SKIP", flag, "missing pinned object", sha)
                continue
            optional[sha + ":" + rel] = repo
            if flag == "--ws-scanout":
                profiles.append([flag])
            else:
                (p.BUILD / "refs/UniXNU-tb710fu").mkdir(parents=True)
                profiles.extend([[*flags, flag] for flags in profiles if "--ws-gmem" in flags])
        offsets = set()
        for n, flags in enumerate(profiles):
            work = tmp / str(n)
            offsets.update(replay(p, work, flags, optional))
            if args.host_air and (not flags or "--ws-compute-blur" in flags):
                p.test_air_singleflight(work, work / "src")
        for name, hits in sorted(offsets):
            print(name, "offset hunks", len(hits), "range", min(hits), max(hits))
        if args.check_drift:
            # Change a context line only in this disposable copy of the patch.
            target = tmp / "gpu/native/nm-filter-waves.patch"
            data = target.read_bytes()
            anchor = b"     struct ir3_shader_options sh_opts{};"
            assert data.count(anchor) == 1
            target.write_bytes(data.replace(anchor, b"     struct ir3_shader_options missing_opts{};"))
            try:
                replay(p, tmp / "drift", ["--ws-gmem"], optional)
            except RuntimeError as err:
                assert "nm-filter-waves.patch failed" in str(err) and "ir3_pipeline.cpp" in str(err), err
                print("PASS injected IR3 context drift rejected at nm-filter-waves.patch")
            else:
                raise AssertionError("IR3 context drift accepted")
        print("PASS", len(profiles), "profiles,", len(PATCHES),
              "distinct local patches, reverse checks, zero fuzz,",
              "host AIR checks" if args.host_air else "source replay only")


if __name__ == "__main__":
    main()
