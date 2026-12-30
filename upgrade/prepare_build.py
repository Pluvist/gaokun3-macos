#!/usr/bin/env python3
"""Pin the installed input agent and verify local 26C62 build inputs."""
import argparse
import os
import re
import shutil
from pathlib import Path
import subprocess
import tempfile
import tomllib

if __package__:
    from . import stage
else:
    import stage


ZST = "a0d99dce439eb172a301137c8d21eb6e5d21a9f2ebe45e726d722a2eb27a0760"
RAW = "4da8f205b1f7d483409568b71870d1c78655ed2263da9e367107049a02f05820"
RESTORE = "4a7db30fe135832b8955753c21722894324640f6cf772a5cb7522cda31d9cb87"
BUNDLE = "UniversalMac_27.3_26C62_Restore.ipsw"


def verify_inputs(source, backup, folder):
    kernel = stage.check_backup(backup)
    stage.check_build(source, backup / "layout.json", kernel)
    _, files = stage.reference()
    stage.require(stage.digest(backup / "ESP/tcblaunch.exe") == files["tcblaunch.exe"],
                  "incorrect 256 GiB boot utility")
    ipsw = restore_spec(source)
    agent, plist, _ = stage.osk_compat._inspect(kernel)
    import osk
    from wifi import backup as wifi_backup, services
    programs = wifi_backup.programs(kernel)
    cache = stage.payload._read(kernel.with_name(kernel.name + ".trustcache"), 16)
    stage.require(programs[osk.EXE] == agent and
                  stage.sha(stage.payload._trustcache(cache)[-1]) == services.REUSE_TRUST,
                  "incompatible 26C62 service set")
    stage.require(stage.sha(agent) == osk.REUSE_SHA256 and
                  stage.sha(plist) == osk.REUSE_PLIST and
                  (osk.SOURCE / osk.PLIST).read_bytes() == plist, "OSK reuse pin mismatch")
    write_inputs(source, backup, folder, programs, ipsw)


def restore_spec(source):
    ipsw = tomllib.loads((source / "pins/apple.lock.toml").read_text(encoding="utf8"))["ipsw"]
    stage.require(ipsw["build"] == "26C62" and ipsw["sha256"] == RESTORE
                  and ipsw["filename"] == BUNDLE and ipsw["bytes"] == 25967679363
                  and ipsw["url"].startswith("https://updates.cdn-apple.com/")
                  and ipsw["url"].endswith("/" + BUNDLE), "unexpected restore build")
    return ipsw


def write_inputs(source, backup, folder, programs, ipsw):
    stage.require(not folder.exists() and not folder.is_symlink()
                  and not folder.resolve().is_relative_to(backup.resolve()), "unsafe input staging")
    with tempfile.TemporaryDirectory(dir=folder.parent) as tmp:
        out = Path(tmp) / "inputs"
        out.mkdir()
        for name, data in (*programs.items(), ("restore.url", ipsw["url"].encode("ascii")),
                           ("flags", stage.build_flags(source).encode("ascii"))):
            (out / name).write_bytes(data)
        out.rename(folder)


def restore_store(source, backup):
    packed = backup / "Shared.raw.zst"
    path = source / ".build/26C62/Shared.raw"
    stage.require(not path.resolve().is_relative_to(backup.resolve()) and
                  not any(p.is_symlink() for p in (path, path.parent, path.parent.parent)),
                  "unsafe store path")
    stage.require(not path.exists(), "use a fresh 26C62 build directory")
    stage.require(packed.stat().st_size == 13276693754 and stage.digest(packed) == ZST,
                  "original Shared.raw.zst does not match the 256 GiB installation")
    path.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        work = Path(tmp) / "unpacked"
        subprocess.run(["zstd", "--sparse", "-d", str(packed), "-o", str(work)], check=True)
        stage.require(work.stat().st_size == 256 << 30 and stage.digest(work) == RAW,
                      "original 256 GiB APFS hash mismatch")
        stage.require(not path.exists() and not path.is_symlink(), "store appeared during verification")
        work.rename(path)


def excluded_inputs(folder, names):
    # Rebuild all generated files in the new tree. A checked-in link would
    # otherwise let build outputs escape that tree on a later tool invocation.
    ignore = shutil.ignore_patterns(".build", ".git", "__pycache__", "*.pyc", ".cache",
                                   ".local", ".venv", "*.ipsw", "*.raw", "*.raw.zst",
                                   ".DS_Store", "._*")
    skip = set(ignore(folder, names))
    if (Path(folder) / "tools/build_kernel.py").is_file():
        skip.add("out")
    for name in set(names) - skip:
        item = Path(folder) / name
        stage.require(not item.is_symlink() and not getattr(item, "is_junction", lambda: False)()
                      and (item.is_dir() or item.is_file()), "unsupported build input " + str(item))
    return skip


def copy_tree(source, backup, out, *, compact=False):
    source, backup = source.resolve(strict=True), backup.resolve(strict=True)
    stage.require(not source.is_relative_to(backup) and not backup.is_relative_to(source),
                  "build and backup directories must be independent")
    stage.require((source / "tools/build_kernel.py").is_file()
                  and (source / "pins/apple.lock.toml").is_file(), "missing Gaokun source")
    stage.require((backup / ("Installed.vroot" if compact else "Shared.raw.zst")).is_file()
                  and stage.digest(backup / "layout.json") == stage.LAYOUT_SUM,
                  "missing original 256 GiB backup")
    stage.require(not out.is_symlink() and not out.exists(), "use a fresh output directory")
    out = out.parent.resolve(strict=True) / out.name
    stage.require(not out.is_relative_to(source) and not out.is_relative_to(backup),
                  "output must be outside source and backup")
    stage.require(re.fullmatch(r"(?:[A-Za-z]:)?[A-Za-z0-9._/-]+", out.as_posix()),
                  "use a short output path without spaces or special characters")
    with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
        work = Path(tmp) / "source"
        work.mkdir(mode=0o700)
        shutil.copytree(source, work / "g", symlinks=True, ignore=excluded_inputs)
        stage.require(not out.exists() and not out.is_symlink(), "output appeared during copy")
        work.rename(out)
    return out


def verify_ipsw(path):
    stage.require(path.is_absolute() and path.is_file() and not path.is_symlink()
                  and path.stat().st_size == 25967679363 and stage.digest(path) == RESTORE,
                  "expected the original Apple 26C62 restore file")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("action", choices=("inputs", "store", "copy", "ipsw"))
    ap.add_argument("source", type=Path)
    ap.add_argument("backup", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--compact", action="store_true", help="verified inputs for private Mac builds")
    args = ap.parse_args()
    stage.require(not args.compact or args.action in ("copy", "inputs"), "invalid compact action")
    source, backup = args.source.resolve(), args.backup.resolve()
    stage.require(not source.is_relative_to(backup) and not backup.is_relative_to(source),
                  "build and backup directories must be independent")
    if args.action == "copy":
        stage.require(args.out is not None, "copy requires --out")
        print(copy_tree(source, backup, args.out, compact=args.compact))
    elif args.action == "ipsw":
        verify_ipsw(Path(os.environ.get("UNIXNU_IPSW", "")))
    elif args.action == "inputs":
        build = source / ".build"
        stage.require(not build.is_symlink() and not getattr(build, "is_junction", lambda: False)()
                      and build.resolve().parent == source, "unsafe .build path")
        build.mkdir(exist_ok=True)
        if args.compact:
            from cloud_inputs import install
            install(source, backup)
        else:
            verify_inputs(source, backup, source / ".build/installed")
    else:
        restore_store(source, backup)


if __name__ == "__main__":
    main()
