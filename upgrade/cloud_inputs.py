#!/usr/bin/env python3
"""Export only pinned, non-personal build inputs from the original 26C62 kit."""
import argparse
import os
from pathlib import Path
import tempfile

if __package__:
    from . import prepare_build, stage
else:
    import prepare_build
    import stage


# The signed binaries are the project's public service code only. No live
# network settings, sessions, ESP, account files, or Data volume are inputs.
PROGRAMS = {
    "gaokun-osk": "c5aa6e7d300d50959d382f4255ba6f822d54d23ad4d496f524d43e13687e36e0",
    "unixnu-absentd": "1e2a8ad62bd959dbb9b54bebf4b3b02818cab29188163b8213d945facb74a99d",
    "unixnu-wpa_supplicant": "46f3a0f3c1b9ae0a001c094e33c181fe5d440edbc08103e3b160e665bde9b2f0",
}
POLICY = "Installed.vroot"
LAYOUT = "layout.json"


def verified(folder):
    pins = {**PROGRAMS, LAYOUT: stage.LAYOUT_SUM,
            POLICY: stage.reference()[1][stage.DIR + stage.OLD + ".vroot"]}
    stage.require(not folder.is_symlink() and folder.is_dir() and
                  not getattr(folder, "is_junction", lambda: False)() and
                  {p.name for p in folder.iterdir()} == set(pins), "unexpected compact inputs")
    files = {}
    for name, pin in pins.items():
        path = folder / name
        limit = 10067560 if name == POLICY else 1 << 20
        stage.require(path.is_file() and not path.is_symlink() and path.stat().st_size <= limit,
                      "invalid compact path " + name)
        data = path.read_bytes()
        stage.require(stage.sha(data) == pin, "compact input mismatch " + name)
        files[name] = data
    stage.payload._vroot(files[POLICY])
    return files


def export(source, backup, out):
    source, backup = source.resolve(strict=True), backup.resolve(strict=True)
    stage.require(not out.is_symlink() and not out.exists(), "use a new compact directory")
    out = out.parent.resolve(strict=True) / out.name
    stage.require(not out.is_relative_to(backup) and not out.is_relative_to(source),
                  "export outside source and backup")
    with tempfile.TemporaryDirectory(dir=out.parent) as temp:
        work = Path(temp)
        services = work / "services"
        prepare_build.verify_inputs(source, backup, services)
        package = work / "compact"
        package.mkdir(mode=0o700)
        for name in PROGRAMS:
            (services / name).rename(package / name)
        (package / LAYOUT).write_bytes((backup / LAYOUT).read_bytes())
        root = backup / "ESP" / stage.DIR / (stage.OLD + ".vroot")
        (package / POLICY).write_bytes(root.read_bytes())
        verified(package)
        stage.require(not out.is_symlink() and not out.exists(), "export path appeared")
        package.rename(out)


def install(source, folder):
    files = verified(folder)
    build = source / ".build"
    store = build / "26C62"
    stage.require(not store.exists() and not store.is_symlink(), "use a clean compact build")
    restore = prepare_build.restore_spec(source)
    with tempfile.TemporaryDirectory(dir=build) as tmp:
        work = Path(tmp) / "store"
        work.mkdir()
        (work / POLICY).write_bytes(files[POLICY])
        prepare_build.write_inputs(source, folder, build / "installed",
                                   {name: files[name] for name in PROGRAMS}, restore)
        work.rename(store)


if __name__ == "__main__":
    os.umask(0o077)
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("source", "backup", "out"):
        parser.add_argument("--" + key, required=True, type=Path)
    args = parser.parse_args()
    export(args.source, args.backup, args.out)
    for name, data in verified(args.out).items():
        print(stage.sha(data), len(data), name)
