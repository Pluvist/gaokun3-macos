#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Unit tests for tools/make_shared_apfs.py CLI, credentials, validation, and atomic publish."""

from __future__ import annotations

import builtins
import json
import os
import struct
import subprocess
import sys
import tempfile
import unittest
import uuid
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import make_shared_apfs as msa  # noqa: E402


class MakeSharedApfsTests(unittest.TestCase):
    def test_cli_flags_match_docs(self) -> None:
        ap = msa.build_arg_parser()
        args = ap.parse_args(
            [
                "--gib",
                "48",
                "--out",
                "/tmp/custom-shared.raw",
                "--layout",
                "/tmp/custom-layout.json",
                "--manifest",
                "/tmp/custom-manifest.json",
                "--fcs-key",
                "/tmp/custom-fcs.pem",
                "--no-user",
            ]
        )
        self.assertEqual(args.gib, 48)
        self.assertEqual(args.out, Path("/tmp/custom-shared.raw"))
        self.assertEqual(args.layout, Path("/tmp/custom-layout.json"))
        self.assertEqual(args.manifest, Path("/tmp/custom-manifest.json"))
        self.assertEqual(args.fcs_key_cache, Path("/tmp/custom-fcs.pem"))
        self.assertTrue(args.no_user)
        self.assertIsNone(args.password)
        self.assertIsNone(args.password_env)

    def test_no_hardcoded_default_password(self) -> None:
        with self.assertRaisesRegex(ValueError, "non-interactive"):
            msa.resolve_user_credentials(
                no_user=False,
                username="gaokun",
                password=None,
                password_env=None,
                interactive=False,
            )

    def test_password_env_and_no_user_and_interactive(self) -> None:
        with mock.patch.dict(os.environ, {"GK3_TEST_PASS": "secret-pass"}):
            u, p = msa.resolve_user_credentials(
                no_user=False,
                username="alice",
                password=None,
                password_env="GK3_TEST_PASS",
                interactive=False,
            )
            self.assertEqual((u, p), ("alice", "secret-pass"))

        u, p = msa.resolve_user_credentials(
            no_user=True,
            username="ignored",
            password=None,
            password_env=None,
            interactive=False,
        )
        self.assertEqual((u, p), (None, None))

        answers = iter(["pw123", "pw123"])
        u, p = msa.resolve_user_credentials(
            no_user=False,
            username="bob",
            password=None,
            password_env=None,
            interactive=True,
            prompt_fn=lambda _msg: next(answers),
        )
        self.assertEqual((u, p), ("bob", "pw123"))

        mismatch = iter(["pw123", "pw456"])
        with self.assertRaisesRegex(ValueError, "do not match"):
            msa.resolve_user_credentials(
                no_user=False,
                username="bob",
                password=None,
                password_env=None,
                interactive=True,
                prompt_fn=lambda _msg: next(mismatch),
            )

        with self.assertRaisesRegex(ValueError, "invalid --user"):
            msa.resolve_user_credentials(
                no_user=False,
                username="../root",
                password="pw",
                password_env=None,
                interactive=False,
            )

    def test_missing_cryptography_error_is_actionable(self) -> None:
        real_import = builtins.__import__

        def fake_import(name, *args, **kwargs):
            if name == "cryptography" or name.startswith("cryptography."):
                raise ModuleNotFoundError("No module named 'cryptography'")
            return real_import(name, *args, **kwargs)

        with mock.patch("builtins.__import__", side_effect=fake_import):
            with self.assertRaisesRegex(RuntimeError, "pip install cryptography"):
                msa.load_cryptography_primitives()

    @staticmethod
    def layout_fixture() -> dict:
        return {
            "os": "A1F403C5-3F35-493E-9265-223E2549ECF9",
            "data": "E7B1C4A2-8280-4A01-9D3E-6A0C00160001",
            "app": "4E693589-9F72-4F4B-92EA-6AEE5B251772",
            "systemos": "7EF127BB-9F66-47C0-9066-D76BF848E782",
            "container": "82E75A12-5A19-45DB-B198-4A3C5799D77B",
            "bytes": 36 << 30,
            "store_guid": msa.DEFAULT_STORE_GUID,
        }

    def test_layout_and_manifest_validation(self) -> None:
        layout = self.layout_fixture()
        msa.validate_layout_dict(
            layout,
            expected_bytes=36 << 30,
            expected_store_guid=msa.DEFAULT_STORE_GUID.lower(),
        )

        bad_layout = dict(layout, bytes=35 << 30)
        with self.assertRaisesRegex(ValueError, "layout bytes"):
            msa.validate_layout_dict(
                bad_layout,
                expected_bytes=36 << 30,
                expected_store_guid=msa.DEFAULT_STORE_GUID,
            )

        dup_layout = dict(layout, app=layout["os"])
        with self.assertRaisesRegex(ValueError, "distinct"):
            msa.validate_layout_dict(
                dup_layout,
                expected_bytes=36 << 30,
                expected_store_guid=msa.DEFAULT_STORE_GUID,
            )

        areas = {"os": [(0, 100)], "data": [(100, 10)], "app": [(110, 20)], "systemos": [(130, 50)]}
        manifest = msa.build_manifest_dict(Path("Shared.raw"), layout, areas)
        self.assertEqual(manifest["sectors"], (36 << 30) // 512)
        self.assertEqual(manifest["blocks_4k"]["os"], 100)

    def test_publish_requires_locks_before_creating_output(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            src = Path(td) / "staged"
            dst = Path(td) / "target" / "image"
            src.write_bytes(b"new")
            with mock.patch.dict(sys.modules, {"fcntl": None}):
                with self.assertRaisesRegex(RuntimeError, "directory locking"):
                    msa.publish_atomic_bundle([(src, dst)])
            self.assertEqual(src.read_bytes(), b"new")
            self.assertFalse(dst.parent.exists())

    @unittest.skipUnless(os.name == "posix", "requires POSIX directory locks")
    def test_atomic_publish(self) -> None:
        layout = self.layout_fixture()
        areas = {"os": [(0, 100)], "data": [(100, 10)], "app": [(110, 20)], "systemos": [(130, 50)]}
        manifest = msa.build_manifest_dict(Path("Shared.raw"), layout, areas)
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            dst_img = d / "Shared.raw"
            dst_lay = d / "layout.json"
            dst_man = d / "manifest.json"
            dst_img.write_bytes(b"OLD_IMG")
            dst_lay.write_text('{"old": true}\n')

            src_img = d / "Shared.raw.partial"
            src_lay = d / "layout.json.partial"
            src_man = d / "manifest.json.partial"
            src_img.write_bytes(b"NEW_IMG")
            src_lay.write_text(json.dumps(layout))

            # Missing staged manifest must abort BEFORE touching any existing output
            with self.assertRaises(FileNotFoundError):
                msa.publish_atomic_bundle([(src_img, dst_img), (src_lay, dst_lay), (src_man, dst_man)])
            self.assertEqual(dst_img.read_bytes(), b"OLD_IMG")
            self.assertEqual(dst_lay.read_text(), '{"old": true}\n')

            # Once all staged files exist, publish replaces atomically
            src_man.write_text(json.dumps(manifest))
            msa.publish_atomic_bundle([(src_img, dst_img), (src_lay, dst_lay), (src_man, dst_man)])
            self.assertEqual(dst_img.read_bytes(), b"NEW_IMG")
            self.assertEqual(json.loads(dst_lay.read_text())["store_guid"], msa.DEFAULT_STORE_GUID)
            self.assertEqual(json.loads(dst_man.read_text())["bytes"], 36 << 30)


    def test_reader_import_without_published_layout(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            missing = Path(td) / "layout.json"
            env = dict(os.environ, GK3_OS="26C62", GK3_APFS_LAYOUT=str(missing))
            subprocess.run([sys.executable, "-B", "-c",
                            "import sys;sys.path.insert(0,'tools/_lib');import shared_apfs;"
                            "assert 'release_apfs' not in sys.modules"],
                           cwd=ROOT, env=env, check=True)
            self.assertFalse(missing.exists())

    def test_inventory_uses_staged_size_and_group(self) -> None:
        with mock.patch.object(sys, "path", [str(ROOT / "tools/_lib"), *sys.path]):
            import shared_apfs

        layout = {k: str(uuid.uuid4()) for k in ("os", "data", "app", "systemos", "container")}
        layout["bytes"] = 48 << 30
        nx = bytearray(4096)
        struct.pack_into("<Q", nx, 40, layout["bytes"] // 4096)
        nx[72:88] = uuid.UUID(layout["container"]).bytes
        volumes = []
        for i, name in enumerate(("os", "data", "app", "systemos")):
            sb = bytearray(4096)
            sb[240:256] = uuid.UUID(layout[name]).bytes
            sb[1008:1024] = uuid.UUID(layout["data"]).bytes
            struct.pack_into("<H", sb, 964, i + 1)
            volumes.append((i, 0, i + 1, sb))
        lib = mock.Mock(APSB_ROLE=964, ROLES={"S": 1, "D": 2})
        lib.u64.side_effect = lambda b, at: struct.unpack_from("<Q", b, at)[0]
        lib.Transaction.return_value.sb = nx
        lib.Transaction.return_value.volumes.return_value = volumes

        def walk(_lib, blocks, start, sb, sealed, size):
            self.assertEqual(size, 48 << 18)
            return [(start, 1)]

        with mock.patch.object(shared_apfs, "runs", side_effect=walk):
            self.assertEqual(len(shared_apfs.inventory(None, lib, layout)), 4)
            with self.assertRaisesRegex(ValueError, "wrong physical store"):
                shared_apfs.inventory(None, lib, dict(layout, bytes=36 << 30))
            volumes[0][-1][1008:1024] = uuid.uuid4().bytes
            with self.assertRaisesRegex(ValueError, "volume group mismatch"):
                shared_apfs.inventory(None, lib, layout)

    @unittest.skipUnless(os.name == "posix", "requires POSIX directory locks")
    def test_publish_rolls_back_each_partial_failure(self) -> None:
        replace = os.replace
        for failed in (1, 2):
            for existing in (True, False):
                with self.subTest(failed=failed, existing=existing), tempfile.TemporaryDirectory() as td:
                    pairs = []
                    for i in range(3):
                        src, dst = Path(td) / f"new{i}", Path(td) / f"old{i}"
                        src.write_text(f"new {i}")
                        if existing or i:
                            dst.write_text(f"old {i}")
                        pairs.append((src, dst))

                    def interrupted(src, dst):
                        if src == pairs[failed][0]:
                            raise OSError("injected publish failure")
                        replace(src, dst)

                    with mock.patch.object(os, "replace", side_effect=interrupted):
                        with self.assertRaisesRegex(OSError, "injected"):
                            msa.publish_atomic_bundle(pairs)
                    for i, (_, dst) in enumerate(pairs):
                        if existing or i:
                            self.assertEqual(dst.read_text(), f"old {i}")
                        else:
                            self.assertFalse(dst.exists())
                    self.assertFalse(list(Path(td).glob(".gk3-previous-*")))

    def test_aliases_and_private_staging(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            out, layout = root / "Shared.raw", root / "layout.json"
            out.write_bytes(b"old image")
            conflicts = [out, root / "SHARED.RAW", root / "alias", root / "hardlink"]
            conflicts[2].symlink_to(out)
            os.link(out, conflicts[3])
            for path in conflicts:
                with self.assertRaises(ValueError):
                    msa.check_paths([out, path])
            with self.assertRaises(ValueError):
                msa.check_paths([out], [out])
            partial = root / "Shared.raw.partial"
            partial.write_bytes(b"other work")
            with mock.patch.object(msa.subprocess, "run", side_effect=OSError("interrupted")):
                with self.assertRaisesRegex(OSError, "interrupted"):
                    msa.build_shared_raw({"os": root / "source.dmg"}, root / "data.cdr",
                                         out, layout, None, size_bytes=36 << 30,
                                         data_uuid=msa.DEFAULT_DATA_UUID, store_guid=msa.DEFAULT_STORE_GUID)
            self.assertEqual(partial.read_bytes(), b"other work")
            self.assertEqual(out.read_bytes(), b"old image")
            self.assertFalse(list(root.glob(".gk3-build-*")))

    def test_fsck_zero_exit_with_warnings(self) -> None:
        with tempfile.TemporaryDirectory(prefix=".gk3-build-") as td:
            image = Path(td) / "Shared.raw"
            image.touch()
            good = "appears to be OK\n" * 5
            dirty = "warning: apfs_fs_alloc_count is not valid\n" + good
            with mock.patch.object(msa.subprocess, "run", return_value=mock.Mock(stdout=dirty)) as run:
                with self.assertRaisesRegex(RuntimeError, "not clean"):
                    msa.check_staged_container(image)
                self.assertEqual(run.call_count, 1)
            orphan = "warning: orphan omap mapping found for oid 8\n"
            returns = [mock.Mock(stdout=orphan), mock.Mock(), mock.Mock(stdout=good)]
            with mock.patch.object(msa.subprocess, "run", side_effect=returns) as run:
                msa.check_staged_container(image)
                self.assertEqual([c.args[0][1] for c in run.call_args_list], ["-n", "-y", "-n"])
            with mock.patch.object(msa.subprocess, "run", return_value=mock.Mock(stdout=orphan)):
                with self.assertRaisesRegex(RuntimeError, "not clean"):
                    msa.check_staged_container(image)
            with self.assertRaises(ValueError):
                msa.check_staged_container(ROOT / "tools/make_shared_apfs.py")

    def test_cleanup_failed_data_seed(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            ipsw = root / "input"
            ipsw.touch()
            prior = root / "Shared.raw.data.seed.cdr"
            prior.write_bytes(b"unrelated")
            args = [str(ROOT / "tools/make_shared_apfs.py"), "--no-user", "--ipsw", str(ipsw),
                    "--out", str(root / "Shared.raw"), "--layout", str(root / "layout.json")]

            def fail_seed(os_image, out_cdr, lib, **unused):
                out_cdr.write_bytes(b"unfinished")
                raise RuntimeError("injected seed failure")

            with (mock.patch.object(sys, "argv", args),
                  mock.patch.object(msa, "unpack_ipsw_26c62", return_value={"os": root / "os.dmg"}),
                  mock.patch.object(msa, "load_apfstools", return_value=None),
                  mock.patch.object(msa, "build_rootless_data_cdr", side_effect=fail_seed)):
                with self.assertRaisesRegex(SystemExit, "injected seed failure"):
                    msa.main()
            self.assertEqual(prior.read_bytes(), b"unrelated")
            self.assertFalse(list(root.glob(".gk3-seed-*")))


if __name__ == "__main__":
    unittest.main()
