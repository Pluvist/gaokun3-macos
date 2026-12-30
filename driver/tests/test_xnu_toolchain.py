#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline full-Xcode command and environment checks. No Apple tools required."""

import os
import posixpath
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import check_xnu_toolchain as pre


FLAGS = " ".join(pre.WARNINGS)
TREE = "/tmp/g/.build/gaokun3/gaokun3/macos-27.3-26C62/gaokun3_macos/tree"
CI = f"{FLAGS} -fmacro-prefix-map={TREE}/=./ -fmacro-prefix-map=/tmp/g/=./"


class ToolchainTests(unittest.TestCase):
    def setUp(self):
        def physical(path):
            cwd = os.getcwd()
            resolved = posixpath.normpath(posixpath.join(cwd, path))
            if cwd == "/private/tmp/g" and resolved.startswith("/tmp/"):
                return "/private" + resolved
            return resolved

        for patcher in (
            patch.dict(os.environ, {"LANG": "zh_CN.UTF-8", "LC_ALL": "zh_CN.UTF-8"}, clear=True),
            patch.object(pre.platform, "system", return_value="Darwin"),
            patch.object(pre.platform, "machine", return_value="arm64"),
            patch.object(os.path, "isdir", return_value=True),
            patch.object(os.path, "isfile", return_value=True),
            patch.object(os, "access", return_value=True),
            patch.object(os, "getcwd", return_value="/tmp/g"),
            patch.object(os.path, "realpath", side_effect=physical),
            patch.object(os.path, "exists", return_value=False),
            patch.object(tempfile, "TemporaryDirectory"),
        ):
            self.enterContext(patcher)
        tempfile.TemporaryDirectory.return_value.__enter__.return_value = "/fixture/link tests"
        self.install = "/Applications/Xcode.app/Contents/Developer"
        self.other = None
        self.host_calls = []
        self.failed_host = None
        self.xcode = "Xcode 27.2\nBuild version 18C123"
        self.apple = "Apple clang version 22.0.0"
        self.probes = []
        self.failing_arg = None
        self.enterContext(patch.object(subprocess, "run", side_effect=self.invoke))

    def invoke(self, args, **kwargs):
        env = kwargs["env"]
        self.assertEqual((env["LANG"], env["LC_ALL"]), ("C", "C"))
        self.assertEqual(kwargs["timeout"], 30)
        if self.failing_arg and self.failing_arg in args:
            return subprocess.CompletedProcess(args, 1, "", "probe failed\n")
        if args == ("xcodebuild", "-version"):
            output = self.xcode
        elif args == ("xcode-select", "-p"):
            output = "/Applications/Xcode.app/Contents/Developer"
        elif args == ("sw_vers", "-productVersion"):
            output = "26.1"
        elif args[0] in ("clang", "clang++") or (args[:3] == ("xcrun", "--sdk", "macosx")
                                                 and args[3] in ("swiftc", "clang++")):
            self.host_calls.append((args, kwargs["input"]))
            if self.failed_host == len(self.host_calls):
                return subprocess.CompletedProcess(args, 1, "", "host probe failed")
            output = ""
        elif args[:2] == ("xcrun", "--sdk"):
            sdk = args[2]
            if args[3] == "--find":
                self.assertEqual(sdk, "iphoneos")
                output = self.install + "/tools/" + args[4]
            elif args[3] == "--show-sdk-path":
                output = (self.other if self.other and sdk == "iphoneos" else self.install) + "/sdk/" + sdk
            elif args[3] == "--show-sdk-version":
                output = {"macosx": "26.4", "iphoneos": "27.1"}[sdk]
            else:
                self.fail(f"unexpected command {args}")
        elif args[1] == "--version":
            output = self.apple
        else:
            self.assertEqual(kwargs["input"], pre.PROBE)
            self.probes.append(args)
            output = ""
        return subprocess.CompletedProcess(args, 0, output + "\n", "")

    def test_ci_passes_exact_xcode_and_checks_both_languages(self):
        os.environ["XNU_EXTRA_CFLAGS"] = CI
        report = pre.check("27.2", "18C123", True)
        self.assertEqual(report["profile"], "environment")
        self.assertEqual(report["macro_prefix_maps"], 2)
        self.assertEqual(report["sdk"], {"macosx": "26.4", "iphoneos": "27.1"})
        self.assertEqual(len(self.probes), 2)
        for args, (cc, lang) in zip(self.probes, (("clang", "c"), ("clang++", "c++"))):
            self.assertEqual(args[:5], (self.install + "/tools/" + cc, "-target", "arm64e-apple-ios27.1",
                                        "-isysroot", self.install + "/sdk/iphoneos"))
            self.assertEqual(args[-5:], ("-Werror=unknown-warning-option", "-x", lang,
                                         "-fsyntax-only", "-"))
            self.assertEqual(args[args.index("-Werror") + 1:-5], tuple(CI.split()))
        self.assertEqual(os.environ["LC_ALL"], "zh_CN.UTF-8")
        self.assertEqual(os.environ["XNU_EXTRA_CFLAGS"], CI)

    def test_ci_selected_apps_and_merged_host_commands(self):
        os.environ["XNU_EXTRA_CFLAGS"] = CI
        for app in ("/Applications/Xcode.app", "/Volumes/Dev Tools/Xcode 27.2.app"):
            self.install = app + "/Contents/Developer"
            for selected in (app, self.install + "/"):
                with self.subTest(selected=selected), patch.dict(os.environ, {"DEVELOPER_DIR": selected}):
                    self.host_calls.clear()
                    pre.check(require_ci=True)
                    self.assertEqual(len(self.host_calls), 4)
                    for index, std in enumerate(("c11", "c++17")):
                        argv, source = self.host_calls[index]
                        self.assertEqual(argv[:2], (("clang", "clang++")[index], "-std=" + std))
                        self.assertIn("-fsanitize=address,undefined", argv)
                        self.assertIn("-fno-sanitize-recover=all", argv)
                        self.assertIn("main(void)", source)
                    for index, tool in ((2, "clang++"), (3, "swiftc")):
                        argv, source = self.host_calls[index]
                        self.assertEqual(argv[:4], ("xcrun", "--sdk", "macosx", tool))
                        self.assertIn(self.install + "/sdk/macosx", argv)
                        self.assertIn("arm64-apple-macos14.0", argv)
                    self.assertIn("import CoreMediaIO", source)
                    self.assertIn("import AVFoundation", source)

    def test_ci_rejects_mixed_xcode_and_failing_host_probes(self):
        os.environ["XNU_EXTRA_CFLAGS"] = CI
        self.other = "/Applications/Xcode Other.app/Contents/Developer"
        with self.subTest(mixed="SDK"), self.assertRaisesRegex(ValueError, "different Xcode"):
            pre.check(require_ci=True)
        self.other = None
        with self.subTest(mixed="DEVELOPER_DIR"), patch.dict(os.environ, {
            "DEVELOPER_DIR": "/Applications/Xcode-old.app"
        }), self.assertRaisesRegex(ValueError, "different Xcode"):
            pre.check(require_ci=True)
        for index in range(1, 5):
            self.failed_host = index
            self.host_calls.clear()
            with self.subTest(probe=index), self.assertRaisesRegex(ValueError, "host probe failed"):
                pre.check(require_ci=True)

    def test_ci_distinguishes_missing_unixnu_from_unstaged_xnu(self):
        os.environ["XNU_EXTRA_CFLAGS"] = CI
        for suffix in ("/unixnu", "/profile.toml"):
            with self.subTest(missing=suffix), patch.object(
                os.path, "isfile", side_effect=lambda path: not path.endswith(suffix)
            ), self.assertRaisesRegex(ValueError, "UniXNU"):
                pre.check(require_ci=True)
        with self.subTest(missing="executable bit"), patch.object(
            os, "access", side_effect=lambda path, mode: not path.endswith("/unixnu")
        ):
            with self.assertRaisesRegex(ValueError, "non-executable UniXNU"):
                pre.check(require_ci=True)
        for marker, header in ((False, False), (False, True), (True, False), (True, True)):
            with self.subTest(marker=marker, header=header), patch.object(
                os.path, "exists", return_value=marker
            ), patch.object(os.path, "isfile", side_effect=lambda p: header or not p.endswith("/BCM2837.h")):
                report = pre.check(require_ci=True)
                self.assertIn("xnu_work", report)
                self.assertEqual(report["xnu_work"],
                                 {"checkout_marker": marker, "board_header": header})

    def test_reference_profile_is_explicit(self):
        self.assertEqual(pre.check()["profile"], "reference-only")
        with self.assertRaisesRegex(ValueError, "requires"):
            pre.check(require_ci=True)

    def test_xcode_rejects_wrong_patch_build_and_malformed_output(self):
        for version, build in (("27.2.1", None), (None, "18C124")):
            with self.assertRaisesRegex(ValueError, "expected Xcode"):
                pre.check(version, build)
        self.xcode = "Xcode 27.2"
        with self.assertRaisesRegex(ValueError, "unrecognized"):
            pre.check()
        self.assertFalse(self.probes)

    def test_rejects_drift_and_broad_suppression(self):
        for bad in (FLAGS, CI.replace("-Wno-pre-c11-compat", "-w"), CI + " -Wno-error",
                    CI.replace(TREE, "/elsewhere"), CI.replace("/tmp/g/=./", TREE + "/=./"),
                    CI + " -Wno-unknown-warning-option", CI.replace("-Wno-ms-bitfield-padding", "")):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                pre.ci_flags(bad, True)

    def test_maps_must_match_the_compiler_spelling(self):
        for wrong in ("/tmp/g/./", "/tmp/g/../g/", "/tmp//g/"):
            with self.subTest(wrong=wrong), self.assertRaisesRegex(ValueError, "prefix map"):
                pre.ci_flags(CI.replace("/tmp/g/", wrong), True)
        # $PWD can be a logical symlink while paths.ROOT uses a resolved path.
        with patch.object(os, "getcwd", return_value="/private/tmp/g"):
            self.assertEqual(os.path.realpath("/tmp/g"), os.getcwd())
            with self.assertRaisesRegex(ValueError, "prefix map"):
                pre.ci_flags(CI, True)
            physical = CI.replace("/tmp/g/", "/private/tmp/g/")
            self.assertEqual(pre.ci_flags(physical, True), tuple(physical.split()))

    def test_explicitly_empty_make_variables_are_overrides(self):
        with patch.dict(os.environ, {"HOST_SDKROOT": "macosx"}):
            self.assertEqual(pre.check()["sdk"]["macosx"], "26.4")
        for key in ("CC", "CXX", "MIG", "MIGCOM", "MIGCC", "IIG", "SDKROOT_RESOLVED",
                    "HOST_SDKROOT_RESOLVED", "HOST_SDKROOT", "SDKVERSION"):
            with self.subTest(key=key), patch.dict(os.environ, {key: ""}):
                with self.assertRaisesRegex(ValueError, key):
                    pre.check()

    def test_missing_sdk_tool_or_failed_compiler(self):
        for arg in ("macosx", "iphoneos", "mig", "migcom", "iig", "clang", "clang++", "c", "c++"):
            self.failing_arg = arg
            with self.subTest(arg=arg), self.assertRaisesRegex(ValueError, "probe failed"):
                pre.check()
        self.failing_arg = None
        self.apple = "clang version 23.1.8"
        with self.assertRaisesRegex(ValueError, "Apple clang"):
            pre.check()

    def test_host_and_environment_overrides(self):
        with patch.object(pre.platform, "machine", return_value="x86_64"), self.assertRaises(ValueError):
            pre.check()
        for key in ("BUILD_WERROR", "CC", "UNIXNU_KERNEL_SDK", "XNU_SDKROOT", "IIG"):
            with patch.dict(os.environ, {key: "0"}), self.assertRaisesRegex(ValueError, key):
                pre.check()


if __name__ == "__main__":
    unittest.main()
