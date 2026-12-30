#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build and test the 26C62 speaker or microphone HAL. Never install or restart CoreAudio."""
from __future__ import annotations

import argparse
import hashlib
import json
import plistlib
from pathlib import Path
import subprocess as sp
import sys
import tempfile
import tomllib
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"tools/_lib"))
from paths import SOURCES_LOCK, upstream_root
from board_drivers import source

NAME = "GaokunAudio"
BUNDLE_ID = "org.gaokun3.audio"
TYPE = "443ABAB8-E7B3-491A-B985-BEB9187030DB"

PIN = tomllib.loads(SOURCES_LOCK.read_text())["audio_hal"]
REPO = upstream_root() / "UniXNU-pipa-macos27"


def pipa(name: str) -> bytes:
    if not REPO.is_dir():
        raise FileNotFoundError("run python3 tools/fetch.py --audio-hal first")
    return sp.check_output(["git", "-C", REPO, "show", PIN["commit"]+":"+name])


def stage(work: Path, mic=False) -> Path:
    prefix = "userland-shims/audio/macos/"
    src = work/"PipaAudioPlugIn.c"
    src.write_bytes(pipa(prefix+src.name))
    patch = ROOT/"board/gaokun3/patches/pipa/audio-hal.patch"
    sp.run(["git","apply","--no-index","--whitespace=error",patch],cwd=work,check=True)
    abi = pipa("package/ShengAudioAbi.h").decode()
    # R35 appends private diagnostic paths after the shared fields.
    r35 = source("ShengAudioAbi.h")
    start, end = "#define SHENG_AUDIO_MAGIC", "#define SHENG_AUDIO_TRACE_SLOTS"
    if abi[abi.index(start):abi.index(end)] != r35[r35.index(start):r35.index(end)]:
        raise ValueError("Pipa and R35 no longer share the control and sample ring layout")
    (work/"ShengAudioAbi.h").write_text(abi.replace('"ShengAudio"', '"GaokunAudio"'))
    if mic:
        import mic_hal
        mic_hal.stage(src)
    name = "GaokunMic" if mic else NAME
    bundle_id = "org.gaokun3.microphone" if mic else BUNDLE_ID
    uri = "https://github.com/gaokun3/macos/audio/" + ("input" if mic else "output")
    factory = str(uuid.uuid5(uuid.NAMESPACE_URL, uri)).upper()
    meta = plistlib.loads(pipa(prefix+"Info.plist"))
    meta.update(CFBundleExecutable=name, CFBundleName=name, CFBundleIdentifier=bundle_id,
                CFPlugInFactories={factory: name+"_Create"}, CFPlugInTypes={TYPE: [factory]})
    (work/"Info.plist").write_bytes(plistlib.dumps(meta))
    return src


def playback_test_sources(work: Path) -> list[Path]:
    """Exercise the pinned R35 PCM reader and GPR writer in the unit test only."""
    playback = source("GaokunAudio.cpp")
    begin = playback.index("      uint32_t at =", playback.index("} else if (g_outRing && !toneMode)"))
    end = playback.index("      // Track late periods",begin)
    reader = playback[begin:end]
    if reader.count("memcpy(") != 2 or reader.count("memset(") != 2:
        raise ValueError("review R35 submitPeriod layout")
    (work/"R35Period.inc").write_text(playback.splitlines()[0]+"\n"+reader)
    for name in ("QcomGpr.h","QcomGpr.c","QcomAudioReach.h","QcomAudioReach.c"):
        (work/name).write_text(source("qcom/"+name))
    return [work/"QcomGpr.c",work/"QcomAudioReach.c"]


def build(work: Path, mic=False) -> Path:
    src = stage(work, mic)
    meta = plistlib.loads((work/"Info.plist").read_bytes())
    name = meta["CFBundleExecutable"]
    flags = ["xcrun","clang","-Wall","-Wextra","-Werror","-I",work]
    if mic:
        flags.append("-DGK3_MIC_TEST=1")
    link = ["-framework","CoreFoundation","-framework","IOKit"]
    sdk = sp.check_output(["xcrun","--sdk","macosx","--show-sdk-path"],text=True).strip()
    bundle = work/(name+".driver")
    exe = bundle/"Contents/MacOS"/name
    exe.parent.mkdir(parents=True)
    (work/"Info.plist").replace(bundle/"Contents/Info.plist")
    sp.run([*flags,"-target","arm64e-apple-macos27.0","-isysroot",sdk,"-O2","-g0",
            "-bundle","-fvisibility=hidden",src,*link,"-o",exe], check=True)
    sp.run(["codesign","--force","--sign","-","--pagesize","4096",
            "--identifier",meta["CFBundleIdentifier"],bundle],check=True)
    sp.run(["codesign","--verify","--strict",bundle],check=True)
    sp.run(["xcrun","lipo",exe,"-verify_arch","arm64e"],check=True)
    test = work/"audio-test"
    sp.run([*flags,"-O1","-g","-fsanitize=address,undefined","-fno-sanitize-recover=all",
            ROOT/"tests/audio_hal_host.c",*playback_test_sources(work),*link,"-o",test],check=True)
    sp.run([test],check=True,timeout=20)
    probe = work/"audio-load"
    sp.run([*flags,"-target","arm64e-apple-macos27.0","-isysroot",sdk,
            "-DTEST_SIGNED_HAL=1",ROOT/"tests/audio_hal_host.c",*link,"-o",probe],check=True)
    sp.run([probe,exe],check=True,timeout=20)
    return exe


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mic-check", action="store_true", help="build only the two-second level meter app")
    parser.add_argument("--microphone",action="store_true",help="build the separate mono input HAL")
    args = parser.parse_args()
    if args.mic_check:
        if args.microphone:
            parser.error("use --mic-check separately from --microphone")
        import mic_hal
        base = ROOT / ".build/mic-check"
        base.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=base) as tmp:
            work = Path(tmp)
            exe = mic_hal.test_app(work)
            dest = base/hashlib.sha256(exe.read_bytes()).hexdigest()
            if not dest.exists():
                work.rename(dest)
            app = dest/"GK3 Mic Check.app"
            sp.run(["codesign", "--verify", "--strict", app], check=True)
            print("Validated", app)
        return
    mic = args.microphone
    out = ROOT/(".build/mic-hal" if mic else ".build/audio-hal")
    out.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out) as tmp:
        work = Path(tmp)
        exe = build(work, mic)
        name = exe.name
        digest = hashlib.sha256(exe.read_bytes()).hexdigest()
        dest = out/digest
        if dest.exists():
            if hashlib.sha256((dest/exe.relative_to(work)).read_bytes()).hexdigest()!=digest:
                raise ValueError("existing HAL bundle digest mismatch")
            sp.run(["codesign","--verify","--strict",dest/(name+".driver")],check=True)
        else:
            receipt = dict(sha256=digest,upstream=PIN["commit"],bundle_id=BUNDLE_ID,
                           channels=2,rate=48000,installed=False)
            if mic:
                import mic_hal
                receipt.update(bundle_id="org.gaokun3.microphone",channels=1,helper=mic_hal.PIN)
            (work/"receipt.json").write_text(json.dumps(receipt,indent=2)+"\n")
            work.rename(dest)
        print("Validated",dest/(name+".driver"))


if __name__ == "__main__":
    main()
