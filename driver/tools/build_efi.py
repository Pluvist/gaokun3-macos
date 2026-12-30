#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build an opt-in, matched Gaokun3 runtime driver and UniXNU loader set."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess as sp
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent / "_lib"))
from fetch import GIT, fetch_repo
import efi_pair
from paths import BUILD, ROOT, upstream_root

EFI = BUILD / "efi"
DEPS = ("MdePkg/Library/BaseFdtLib/libfdt", "MdePkg/Library/MipiSysTLib/mipisyst",
        "BaseTools/Source/C/BrotliCompress/brotli")


def git(root, *args):
    return [*GIT, "-C", root, *args]


def source(name, pin, hints=()):
    # Never checkout or clean the kernel/NativeMetal trees. Only reuse the
    # exact pinned git objects, not edits or generated files beside them.
    for path in hints:
        if not (path / ".git").exists():
            continue
        if sp.check_output(git(path, "rev-parse", "HEAD"), text=True).strip() != pin["commit"]:
            continue
        if name == "mu_basecore" and not all((path / d / ".git").exists() for d in DEPS):
            continue
        return path
    path = EFI / "sources" / name
    fetch_repo(path, pin["url"], pin["commit"])
    if name == "mu_basecore":
        sp.run(git(path, "submodule", "update", "--init", "--depth=1", "--", *DEPS), check=True)
    return path


def archive(src, rev, dst, *parts):
    dst.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryFile() as data:
        sp.run(git(src, "archive", rev, *parts), stdout=data, check=True)
        data.seek(0)
        sp.run(["tar", "-xf", "-", "-C", dst], stdin=data, check=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--usb", action="store_true",
                    help="build a separate pair that reads only the USB menu filename")
    args = ap.parse_args()
    os.umask(0o077)
    pins = efi_pair.pins()
    ux, db, mu = (pins[k] for k in ("UniXNU/UniXNU", "LordCasser/DarwinBoot", "microsoft/mu_basecore"))
    unixnu = source("UniXNU", ux, [upstream_root() / "UniXNU-latest"])
    darwin = source("DarwinBoot", db)
    hints = list((BUILD / "gaokun3/feeds").glob("mu_basecore-*"))
    if os.getenv("UNIXNU_EDK2"):
        hints.insert(0, Path(os.environ["UNIXNU_EDK2"]))
    edk = source("mu_basecore", mu, hints)
    with tempfile.TemporaryDirectory(prefix="gk3-efi-") as work:
        root = Path(work)
        base = root / "package/Mu_Basecore"
        archive(unixnu, ux["commit"], root, "package", "scripts")
        if args.usb:
            # Override the upstream PCD in the disposable source tree only.
            dec = root / "package/UniXNUPkg/UniXNUPkg.dec"
            text = dec.read_text()
            old = r'PcdUniXNUConfigPath|L"\\EFI\\UniXNU\\unixnu.toml"'
            if text.count(old) != 1:
                raise RuntimeError("unexpected UniXNU config path")
            dec.write_text(text.replace(old, old.replace("unixnu.toml", efi_pair.USB_MENU)))
        archive(darwin, db["commit"], root / "drivers/DarwinBoot")
        if args.usb:
            usb = ROOT / "efi/usb"
            for name in ("UsbRead.h", "GaokunGop.h"):
                shutil.copyfile(usb / name, root / "drivers/DarwinBoot/DarwinBootPkg/Driver" / name)
            sp.run(["git", "apply", str(usb / "loader.patch")], cwd=root, check=True)
        archive(edk, mu["commit"], base)
        for dep in DEPS:
            rev = sp.check_output(git(edk, "rev-parse", mu["commit"] + ":" + dep), text=True).strip()
            archive(edk / dep, rev, base / dep)
        env = dict(os.environ, UNIXNU_EDK2=str(base), TARGET="DEBUG")
        for key in ("PYTHONPATH", "CONF_PATH", "UNIXNU_BUILD_DIR", "CLANG_BIN"):
            env.pop(key, None)
        sp.run(["./scripts/build-unixnu.sh", "-b", "RELEASE"], cwd=root, env=env, check=True)
        sp.run(["./scripts/build-darwinboot.sh"], cwd=root, env=env, check=True)
        sp.run(["make", "-C", ROOT / "efi/slbounce", "BUILD=" + str(root / "sl")], check=True)
        outputs = (root / "package/Build/Out/AARCH64-RELEASE/UniXNU.efi",
                   root / "build/DarwinBoot/DEBUG_CLANGPDB/AARCH64/DarwinBoot.efi",
                   root / "sl/Gaokun3SlBounce.efi")
        receipt = efi_pair.receipt(tuple(p.read_bytes() for p in outputs))
        if efi_pair.usb_loader(outputs[0].read_bytes()) != args.usb:
            raise RuntimeError("UniXNU config path does not match the selected target")
        out = EFI / ("usb-pair" if args.usb else "pair")
        out.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=EFI) as tmp:
            stage = Path(tmp)
            for name, path in zip(efi_pair.NAMES, outputs):
                shutil.copyfile(path, stage / name)
            (stage / efi_pair.RECEIPT).write_text(json.dumps(receipt, indent=2) + "\n")
            # Install the receipt last. Mixed sets fail validation on export.
            for name in (*efi_pair.NAMES, efi_pair.RECEIPT):
                (stage / name).replace(out / name)
        efi_pair.read_set(tuple(out / n for n in efi_pair.NAMES), paired=True)
        print("Verified paired EFI outputs in", out)


if __name__ == "__main__":
    main()
