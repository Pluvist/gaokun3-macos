#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Check the full-Xcode XNU CI environment without building a kernel.

Run 'cd -P .' in the source root before exporting the workflow's XNU_EXTRA_CFLAGS,
then run this script with --ci.
Pass --expect-xcode and optionally --expect-build to enforce a known runner.
With no XNU_EXTRA_CFLAGS, only the reference warning profile is probed.
"""

import argparse
import json
import os
import platform
import re
import subprocess
import sys
import tempfile


# The two CI kernel workflows pass these explicitly. Never change the caller's flags.
WARNINGS = tuple("-Wno-" + name for name in (
    "reserved-identifier", "pre-c11-compat", "missing-designated-field-initializers",
    "suggest-override", "unnecessary-virtual-specifier", "suggest-destructor-override",
    "ms-bitfield-padding",
))
PROBE = """#ifndef __arm64e__
#error expected arm64e
#endif
extern int __gk3_probe;
"""
TREE = ".build/gaokun3/gaokun3/macos-27.3-26C62/gaokun3_macos/tree"
HOST_FLAGS = ("-O1", "-g", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
              "-fno-sanitize-recover=all")


def ci_flags(value, require_ci=False):
    if not value:
        if require_ci:
            raise ValueError("--ci requires the workflow's XNU_EXTRA_CFLAGS")
        return WARNINGS
    args = value.split()
    # Restrict inputs to the exact workflow profile. Do not forward arbitrary
    # driver options or echo workspace paths in the report.
    if tuple(args[:len(WARNINGS)]) != WARNINGS:
        raise ValueError("unexpected XNU_EXTRA_CFLAGS for the CI warning profile")
    maps = args[len(WARNINGS):]
    if maps or require_ci:
        # paths.ROOT is resolved. Clang matches __FILE__ prefixes textually,
        # so realpath-equivalent flags (symlinks, /./, /../) can still miss.
        root = os.getcwd()
        tree = f"{root}/{TREE}"
        if maps != [f"-fmacro-prefix-map={p}/=./" for p in (tree, root)]:
            raise ValueError("unexpected XNU macro prefix maps; run 'cd -P .' in the source "
                             "root before exporting XNU_EXTRA_CFLAGS")
    return tuple(args)


def command(*args, source=None):
    proc = subprocess.run(args, input=source, text=True, capture_output=True,
                          env=dict(os.environ, LANG="C", LC_ALL="C"), timeout=30)
    if proc.returncode:
        detail = proc.stderr.strip().splitlines()
        raise ValueError(f"{os.path.basename(args[0])} failed ({proc.returncode}): "
                         + (detail[0] if detail else "no diagnostic"))
    return proc.stdout.strip()


def syntax_probe(cc, sdk_path, sdk_version, lang, flags):
    command(cc, "-target", f"arm64e-apple-ios{sdk_version}", "-isysroot", sdk_path,
            "-mkernel", "-ffreestanding", "-Weverything", "-Werror", *flags,
            "-Werror=unknown-warning-option", "-x", lang, "-fsyntax-only", "-", source=PROBE)


def selected_xcode(paths):
    # Respect a per-process selection, including an application path with spaces.
    developer = (os.environ.get("DEVELOPER_DIR") or command("xcode-select", "-p")).rstrip("/")
    if developer.endswith(".app"):
        developer += "/Contents/Developer"
    if not developer.startswith("/") or not os.path.isdir(developer):
        raise ValueError("invalid selected developer directory")
    selected = os.path.realpath(developer)
    for label, path in paths.items():
        # Compare identified app bundles, without assuming every SDK or tool
        # lives inside an app (some Xcode components are installed separately).
        app, marker, _ = path.partition(".app/Contents/Developer/")
        if marker and os.path.realpath(app + marker.rstrip("/")) != selected:
            raise ValueError(f"{label} belongs to a different Xcode installation")


def ci_inputs():
    # Run after make fetch. The kernel generates xnu-work later, and several
    # local tests deliberately skip the patch replay when it is absent.
    launcher = ".build/src/UniXNU/unixnu"
    profile = ".build/src/UniXNU/profiles/os/macos-27.3-26C62/profile.toml"
    if not os.path.isfile(launcher) or not os.access(launcher, os.X_OK):
        raise ValueError("missing or non-executable UniXNU launcher after fetch")
    if not os.path.isfile(profile):
        raise ValueError("missing UniXNU 26C62 profile after fetch")
    work = TREE + "/.cache/xnu-work"
    return {"checkout_marker": os.path.exists(work + "/.git"),
            "board_header": os.path.isfile(work + "/pexpert/pexpert/arm64/BCM2837.h")}


def host_probes(sdk):
    # check_rework.py uses PATH compilers. These may be Homebrew LLVM even
    # when xcrun resolves Apple clang. Link small fixtures, never execute them.
    with tempfile.TemporaryDirectory() as tmp:
        for tool, lang, std, header in (("clang", "c", "c11", "stdint.h"),
                                        ("clang++", "c++", "c++17", "vector")):
            command(tool, "-std=" + std, *HOST_FLAGS, "-x", lang, "-", "-o",
                    os.path.join(tmp, tool + "-probe"),
                    source=f"#include <{header}>\nint main(void) {{ return 0; }}\n")
        command("xcrun", "--sdk", "macosx", "clang++", "-target", "arm64-apple-macos14.0",
                "-isysroot", sdk, "-std=c++17", "-x", "c++", "-fsyntax-only", "-",
                source="#include <vector>\n")
        command("xcrun", "--sdk", "macosx", "swiftc", "-parse-as-library", "-swift-version", "5",
                "-target", "arm64-apple-macos14.0", "-sdk", sdk, "-module-cache-path", tmp,
                "-typecheck", "-", source="import Foundation\nimport AVFoundation\nimport CoreMediaIO\n"
                                          "import CoreAudio\nimport CoreMedia\nimport CoreVideo\n")


def check(expect_xcode=None, expect_build=None, require_ci=False):
    if platform.system() != "Darwin" or platform.machine() != "arm64":
        raise ValueError("full Xcode on a native arm64 macOS runner required")
    if sys.version_info < (3, 11):
        raise ValueError("the build scripts require Python 3.11+ (tomllib)")
    for var in ("UNIXNU_LOCAL_SDK", "UNIXNU_LOCAL_TOOLS", "UNIXNU_KERNEL_SDK",
                "UNIXNU_KERNEL_TOOLS", "XNU_SDKROOT"):
        if os.environ.get(var):
            raise ValueError(f"{var} overrides the full-Xcode CI tool selection")
    # MakeInc.cmd checks $(origin ...) or ?=. An empty exported variable
    # suppresses the defaults just as a nonempty one does.
    for var in ("CC", "CXX", "MIG", "MIGCOM", "MIGCC", "IIG", "SDKROOT_RESOLVED",
                "HOST_SDKROOT_RESOLVED", "SDKVERSION"):
        if var in os.environ:
            raise ValueError(f"unset {var} so XNU Make can resolve the Xcode tools and SDKs")
    if os.environ.get("HOST_SDKROOT", "macosx") != "macosx":
        raise ValueError("HOST_SDKROOT must be macosx or unset")
    if os.environ.get("BUILD_WERROR", "1") != "1":
        raise ValueError("BUILD_WERROR must be 1 or unset")
    value = os.environ.get("XNU_EXTRA_CFLAGS")
    flags = ci_flags(value, require_ci)
    version = command("xcodebuild", "-version")
    match = re.fullmatch(r"Xcode ([0-9]+(?:\.[0-9]+)*)\nBuild version ([A-Za-z0-9]+)", version)
    if not match:
        raise ValueError("unrecognized xcodebuild -version output")
    xcode, build = match.groups()
    for name, actual, wanted in (("Xcode", xcode, expect_xcode), ("Xcode build", build, expect_build)):
        if wanted is not None and actual != wanted:
            raise ValueError(f"expected {name} {wanted}, found {actual}")

    sdks, paths = {}, {}
    for sdk in ("macosx", "iphoneos"):
        path = command("xcrun", "--sdk", sdk, "--show-sdk-path")
        sdk_version = command("xcrun", "--sdk", sdk, "--show-sdk-version")
        if not os.path.isdir(path) or not re.fullmatch(r"\d+(?:\.\d+)*", sdk_version):
            raise ValueError(f"invalid {sdk} SDK path or version")
        sdks[sdk] = sdk_version
        paths[sdk] = path

    tools = {}
    for tool in ("mig", "migcom", "iig", "clang", "clang++"):
        exe = command("xcrun", "--sdk", "iphoneos", "--find", tool)
        if not os.path.isfile(exe) or not os.access(exe, os.X_OK):
            raise ValueError(f"missing or non-executable {tool} for iphoneos")
        tools[tool] = exe
    extra = {}
    if require_ci:
        selected_xcode({**paths, **tools})
        extra["xnu_work"] = ci_inputs()
        host_probes(paths["macosx"])
        extra["host_probes"] = ["PATH clang C11 ASan+UBSan", "PATH clang++ C++17 ASan+UBSan",
                                "macosx clang++", "macosx swiftc camera imports"]
    compilers = {}
    for tool, lang in (("clang", "c"), ("clang++", "c++")):
        cc = tools[tool]
        compiler = command(cc, "--version").partition("\n")[0]
        if not compiler.startswith("Apple clang version "):
            raise ValueError(f"{tool} is not Apple clang")
        compilers[tool] = compiler
        syntax_probe(cc, paths["iphoneos"], sdks["iphoneos"], lang, flags)

    return {**extra, "macos": command("sw_vers", "-productVersion"), "arch": "arm64",
            "python": platform.python_version(), "xcode": xcode, "xcode_build": build,
            "sdk": sdks, "compiler": compilers, "locale": "C",
            "warnings": WARNINGS, "profile": "environment" if value else "reference-only",
            "macro_prefix_maps": len(flags) - len(WARNINGS)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expect-xcode", help="exact Xcode version, e.g. 27.2")
    parser.add_argument("--expect-build", help="exact Xcode build identifier")
    parser.add_argument("--ci", action="store_true", help="after make fetch, check workflow flags, "
                        "UniXNU inputs and host compilers for check-candidates")
    args = parser.parse_args()
    try:
        print(json.dumps(check(args.expect_xcode, args.expect_build, args.ci), sort_keys=True))
    except subprocess.TimeoutExpired:
        print("XNU preflight: tool timed out", file=sys.stderr)
        return 1
    except (OSError, ValueError) as exc:
        print(f"XNU preflight: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
