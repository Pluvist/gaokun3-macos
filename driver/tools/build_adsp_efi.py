#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Build the isolated ADSP and/or SLPI preload entry. Does not change an ESP, menu or EFI pair."""
from __future__ import annotations

import argparse
from hashlib import sha256
import os
from pathlib import Path
import shutil
import struct
import subprocess as sp
import tempfile
import tomllib

from build_efi import archive, efi_pair, git, source
from paths import BUILD, ROOT, SOURCES_LOCK, firmware_file, upstream_root

ADSP_FW_BYTES = 12950508
SLPI_FW_BYTES = 6270976


def stage(root, qeb):
    pins = efi_pair.pins()
    adsp = tomllib.loads(SOURCES_LOCK.read_text())["adsp"]
    pin = adsp["stephan-gh/qebspil"]
    repo = source("qebspil", pin, [qeb])
    archive(repo, pin["commit"], root, "src", "COPYING")
    gnu = adsp["ncroxon/gnu-efi"]
    gitlink = sp.check_output(git(repo, "rev-parse", pin["commit"]+":external/gnu-efi"), text=True).strip()
    if gnu["commit"] != gitlink:
        raise ValueError("gnu-efi does not match qebspil")
    headers = source("gnu-efi", gnu, [repo/"external/gnu-efi"])
    archive(headers, gnu["commit"], root, "inc")
    ux = pins["UniXNU/UniXNU"]
    unixnu = source("UniXNU", ux, [upstream_root()/"UniXNU-latest"])
    protocol = "package/UniXNUPkg/Include/Protocol/UniXNULoader.h"
    archive(unixnu, ux["commit"], root, protocol)
    (root/protocol).rename(root/"UniXNULoader.h")
    (root/"Uefi.h").write_text("#include <efi.h>\n")
    mu = pins["microsoft/mu_basecore"]
    edk = source("mu_basecore", mu, (BUILD/"gaokun3/feeds").glob("mu_basecore-*"))
    for suffix in ("elf_common.h", "elf32.h"):
        rel = "BaseTools/Source/C/GenFw/"+suffix
        archive(edk, mu["commit"], root, rel)
        (root/rel).rename(root/suffix)
    (root/"elf.h").write_text('#include "elf_common.h"\n#include "elf32.h"\n')
    (root/"string.h").write_text('#include <stddef.h>\nint strcmp(const char *, const char *);\n')
    # The authenticated firmware is already present in the selected EFI
    # image. Exclude only filesystem helpers and freeing of embedded data.
    fw = root/"src/fw.c"
    text = fw.read_text()
    fw.write_text(text[:text.index("static EFI_STATUS fw_read_file")] +
                  text[text.index("/* Used to upgrade"):text.index("void fw_free(")])
    pil = root/"src/pil.c"
    text = pil.read_text()
    pil.write_text(text[:text.index("void pil_free(")])


def read_verified(path: Path, lock_key: str, expected_bytes: int, label: str, hint_name: str) -> bytes:
    expected = tomllib.loads(SOURCES_LOCK.read_text())[lock_key]["firmware"]
    if not path.is_file():
        raise SystemExit(f"Supply {hint_name} from {expected['source']}")
    blob = path.read_bytes()
    if len(blob) != expected_bytes or sha256(blob).hexdigest() != expected["sha256"]:
        raise ValueError(f"unexpected SC8280XP {label} firmware")
    return blob


def build(adsp_firmware: Path | None, slpi_firmware: Path | None, qeb: Path, output: Path | None = None) -> Path:
    if adsp_firmware is None and slpi_firmware is None:
        raise ValueError("at least one of ADSP or SLPI firmware must be selected")
    adsp_blob = (read_verified(adsp_firmware, "adsp", ADSP_FW_BYTES, "ADSP", "--firmware qcadsp8280.mbn")
                 if adsp_firmware is not None else None)
    slpi_blob = (read_verified(slpi_firmware, "slpi", SLPI_FW_BYTES, "SLPI", "--slpi-firmware qcslpi8280.mbn")
                 if slpi_firmware is not None else None)
    has_adsp = adsp_blob is not None
    has_slpi = slpi_blob is not None
    llvm = Path("/opt/homebrew/opt/llvm/bin/clang")
    cc = os.getenv("CLANG", str(llvm) if llvm.is_file() else "clang")
    ld = os.getenv("LLD_LINK", "lld-link")
    default_name = "AdspTrial.efi" if has_adsp else "SlpiTrial.efi"
    dest_path = (output.expanduser().resolve() if output is not None else (BUILD/"efi/adsp"/default_name))
    dest_path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest_path.parent) as tmp:
        obj = Path(tmp)
        stage(obj, qeb)
        asm = ['.section .rdata,"dr"\n']
        if adsp_blob is not None:
            (obj/"adsp.mbn").write_bytes(adsp_blob)
            asm.append(
                '.p2align 12\n.globl gAdspFirmware\ngAdspFirmware:\n'
                '.incbin "adsp.mbn"\n.globl gAdspFirmwareEnd\ngAdspFirmwareEnd:\n'
            )
        if slpi_blob is not None:
            (obj/"slpi.mbn").write_bytes(slpi_blob)
            asm.append(
                '.p2align 12\n.globl gSlpiFirmware\ngSlpiFirmware:\n'
                '.incbin "slpi.mbn"\n.globl gSlpiFirmwareEnd\ngSlpiFirmwareEnd:\n'
            )
        (obj/"firmware.S").write_text("".join(asm))
        target = "--target=aarch64-unknown-windows"
        flags = [target, "-ffreestanding", "-fno-stack-protector", "-fno-stack-check",
                 "-mno-stack-arg-probe", "-fshort-wchar", "-fno-builtin", "-O2", "-std=gnu11",
                 "-ffunction-sections", "-fdata-sections", "-I.", "-Iinc", "-Iinc/aarch64",
                 "-Iinc/protocol", "-Isrc", f"-I{ROOT/'efi/adsp'}",
                 f"-DGK_HAS_ADSP={1 if has_adsp else 0}",
                 f"-DGK_HAS_SLPI={1 if has_slpi else 0}",
                 "-Wall", "-Wextra", "-Werror", "-Wno-gnu-alignof-expression"]
        objects = []
        for name in ("scm", "external/cache", "event", "pil-types", "pil", "fw", "app"):
            src = ROOT/"efi/adsp/AdspTrial.c" if name == "app" else obj/f"src/{name}.c"
            objects.append(src.stem+".o")
            sp.run([cc, *flags, "-c", src, "-o", objects[-1]], check=True, cwd=obj)
        sp.run([cc, target, "-c", "firmware.S", "-o", "firmware.o"], check=True, cwd=obj)
        out = obj/dest_path.name
        sp.run([ld, "/subsystem:efi_application", "/nodefaultlib", "/entry:AdspEntry",
                "/filealign:512", "/base:0", "/opt:ref", "/timestamp:0", "/out:"+out.name,
                *objects, "firmware.o"], check=True, cwd=obj)
        image = out.read_bytes()
        pe = struct.unpack_from("<I", image, 0x3c)[0]
        rva, size = struct.unpack_from("<II", image, pe+24+112+5*8)
        adsp_marker = "gk-adsp-pre=".encode("utf-16-le")
        slpi_marker = "gk-slpi-pre=".encode("utf-16-le")
        ok = (efi_pair.subsystem(image) == 10 and bool(rva) and bool(size)
              and (image.count(adsp_blob) == 1 if adsp_blob is not None else True)
              and (image.count(slpi_blob) == 1 if slpi_blob is not None else True)
              and ((adsp_marker in image) == has_adsp)
              and ((slpi_marker in image) == has_slpi))
        if not ok:
            raise ValueError("invalid ARM64 EFI application, relocation table or DSP payload")
        out.replace(dest_path)
        shutil.copyfile(obj/"COPYING", dest_path.parent/"COPYING")
        print(sha256(image).hexdigest(), dest_path)
        return dest_path


if __name__ == "__main__":
    os.umask(0o077)
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--firmware", type=Path, default=None,
                     help="SC8280XP ADSP firmware (qcadsp8280.mbn); default unless --slpi-only")
    cli.add_argument("--slpi-firmware", type=Path, default=None,
                     help="optional SC8280XP SLPI firmware (qcslpi8280.mbn) to preload alongside ADSP or with --slpi-only")
    cli.add_argument("--slpi-only", action="store_true",
                     help="build a standalone SLPI-only preload app (SlpiTrial.efi) without ADSP")
    cli.add_argument("--output", type=Path, default=None,
                     help="optional output EFI application path")
    cli.add_argument("--qebspil", type=Path, default=upstream_root()/"qebspil")
    args = cli.parse_args()
    if args.slpi_only and args.firmware is not None:
        cli.error("--slpi-only cannot be combined with --firmware")
    adsp_fw = None if args.slpi_only else (args.firmware or firmware_file("qcadsp8280.mbn"))
    slpi_fw = args.slpi_firmware or (firmware_file("qcslpi8280.mbn") if args.slpi_only else None)
    build(adsp_fw, slpi_fw, args.qebspil, args.output)
