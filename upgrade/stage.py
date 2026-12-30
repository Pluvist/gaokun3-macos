#!/usr/bin/env python3
"""Build a reversible delta for the known 256 GiB NVMe installation's option 5.

Never opens a physical drive for writing. The original kernel and EFI files
stay in place. Even the new entries use the tested pair of USB GOP loaders.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile
import tomllib

if __package__:
    from . import osk_compat, payload
else:
    import osk_compat
    import payload

HERE = Path(__file__).resolve().parent
REFERENCE = HERE / "reference"
BASE_SUM = "712993794ffacd1f83a020e65228bc2a16e8ff22eeff26dec67c5e14f19b46f1"
LAYOUT_SUM = "0e2a6e63fdb792c3c451a752240fd2aefbe882223faa5a642a2c867fd07e9b1a"
CONFIG = "EFI/UniXNU/GK3USB.CFG"
DIR = "EFI/UniXNU/Payloads/"
OLD = "kernel-d31.macho"
SIDE = ("", ".adt", ".vroot", ".gpuaddon", ".trustcache")
GUARDS = ("gaokun-usb-wc", "gaokun-usb-gfsr", "gaokun-usb-check", "gaokun-usb-cb", "gaokun-usb-s2")
MP = ("gaokun-cover", "gk-live-cover", *GUARDS)
OSK = ("gaokun-osk", "gaokun-osk-login", "gaokun-osk-lock")
LIVE = {"gaokun-nvme": "9", "gaokun-esp-rw": "0", "gk3": "1", "gaokun-wifi": "5",
        "gk-pair": "9", "gkh": "8", "gkl": "1", "gk8": "2", "vsync": "60",
        "gk-ubwc-scan": "1", "gpu-ttbr": "2", "gk-dpu-rot": "1", "gw": "1"}
MARKERS = (
    "cover isolated=1 stage=4 host=0", "MPAUDIT active=", "MPTEST db=", "MPGATE host=",
    "MPCBA cb=", "MPCBPOST cb=", "MPCBLIVE enabled=", "MPS2LINK index=",
    "MPS2ATTR valid=", "MPS2 valid=", "MPS2POST stable=", "MPS2LIVE enabled=",
    "gk-dpu-rot\0", "gk-ubwc-scan\0", "gpu-ttbr\0", "gaokun-usb-32bit\0",
    *(key + "\0" for key in GUARDS),
)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def digest(path):
    require(path.is_file() and not path.is_symlink(), "missing or linked file " + str(path))
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def reference():
    sums = REFERENCE / "SHA256SUMS"
    require(digest(sums) == BASE_SUM, "wrong reference manifest")
    entries = {file: value for value, file in
               (line.split("  ", 1) for line in sums.read_text(encoding="ascii").splitlines())}
    cfg = (REFERENCE / "GK3USB.CFG").read_bytes()
    require(len(entries) == 17 and sha(cfg) == entries[CONFIG], "wrong reference menu")
    return cfg, entries


def arguments(text):
    parts = text.split()
    values = dict(t.partition("=")[::2] for t in parts)
    require(len(text.encode("ascii")) < 1024 and len(parts) == len(values)
            and all(c not in text for c in '"\\\r\n\0'), "invalid boot arguments")
    require(not {"gaokun-usb-store", "rd", "rootdev", "boot-uuid"}.intersection(values),
            "unexpected root device")
    require(all(values.get(k) == v for k, v in LIVE.items()), "unexpected display, Wi-Fi or storage profile")
    return values


def make_menu(original, candidate=None):
    cfg = tomllib.loads(original.decode("ascii"))
    old = cfg["entry"]
    require([e["id"] for e in old] == ["macos-27-osk", "macos-27-d31"]
            and cfg["boot"]["default"] == old[0]["id"] and cfg["boot"]["timeout"] == 5,
            "wrong fallback profiles")
    base = old[0]["args"]
    values = arguments(base)
    require(all(values.get(k) == "1" for k in OSK) and not set(MP).intersection(values),
            "bad OSK fallback")
    combo = base + " " + " ".join(k + "=1" for k in MP)
    require(all(arguments(combo).get(k) == "1" for k in MP), "incomplete cover profile")
    rows = [("macos-27-input", "macOS 27.3 - Touch + Cover", OLD, combo)]
    if candidate:
        require(re.fullmatch(r"kernel-[a-f0-9]{12}\.macho", candidate), "unsafe candidate name")
        rows.extend([("macos-27-tuned", "macOS 27.3 - M9 Test / Touch", candidate, base),
                     ("macos-27-tuned-kb", "macOS 27.3 - M9 Test / Touch + Cover", candidate, combo)])
    text = original + "".join(
        f'\n[[entry]]\nid = "{name}"\ntitle = "{title}"\ntype = "xnu"\n'
        f'path = "Payloads/{kernel}"\nargs = "{args}"\n'
        for name, title, kernel, args in rows).encode("ascii")
    parsed = tomllib.loads(text.decode("ascii"))
    require(parsed["entry"][:2] == old and len(parsed["entry"]) == 2 + len(rows)
            and parsed["boot"] == cfg["boot"] and parsed["driver"] == cfg["driver"],
            "menu changed recovery entries")
    for entry in parsed["entry"]:
        arguments(entry["args"])
    return text


def manifest(files):
    return "".join(f"{v}  {k}\n" for k, v in sorted(files.items())).encode("ascii")


def verify_host(kernel):
    image = kernel.read_bytes()
    for marker in MARKERS:
        require(marker.encode() in image, "missing M9/MP host guard " + marker.rstrip("\0"))


def check_backup(backup):
    _, files = reference()
    require(digest(backup / "layout.json") == LAYOUT_SUM, "wrong 256 GiB layout")
    kernel = backup / "ESP" / DIR / OLD
    for ext in SIDE:
        if ext != ".adt":
            require(digest(kernel.with_name(OLD + ext)) == files[DIR + OLD + ext],
                    "wrong 256 GiB baseline payload " + OLD + ext)
    require(sha(payload.verify(kernel)) == files[DIR + OLD + ".adt"], "wrong baseline ADT")
    verify_host(kernel)
    osk_compat.compare(kernel, kernel)
    return kernel


def build_flags(source):
    daily = (source / "board/gaokun3/configs/rework-daily.args").read_text(encoding="ascii").split()
    require(daily.count("gkh=7") == 1, "unrecognized daily configuration")
    daily[daily.index("gkh=7")] = "gkh=8"
    daily += ["gk-dpu-rot=1", "gaokun-esp-rw=0", *(k + "=1" for k in OSK + GUARDS)]
    return " ".join(daily)


def check_build(source, layout, kernel):
    # Use the same option validator as the kernel tree. The original
    # reference menu is immutable. Compare tokens independently of ordering.
    os.environ["GK3_APFS_LAYOUT"] = str(layout.resolve())
    os.environ["GK3_OS"] = "26C62"
    sys.path.insert(0, str(source.resolve() / "tools/_lib"))
    import device_package as package
    require(Path(package.__file__).resolve().parents[2] == source.resolve(), "wrong builder")
    require(tuple(package.MP_HOST_GUARDS) == GUARDS, "MP guards changed")
    daily = build_flags(source).split()
    cfg = tomllib.loads(make_menu(reference()[0]).decode("ascii"))
    for i in (0, 2):
        flags = " ".join(t for t in daily if i or t.partition("=")[0] not in MP)
        selected = package.effective(flags)
        # The compact gk3=1 menu omits touch defaults. Preserve the option 5
        # GENI timing path even if the build tree changes its profile.
        require(selected.get("gaokun-touch-sync") == "1",
                "option 5 requires synchronized GENI touch")
        package.validate_mp_update(selected)
        package.validate_gpu_options(selected, kernel)
        package.validate_usb_options(selected, kernel)
        package.validate_video_options(selected, kernel)
        entry = tomllib.loads(package.menu(single=True, flags=flags).decode())["entry"][0]
        require(arguments(entry["args"]) == arguments(cfg["entry"][i]["args"]),
                "builder profile differs from option 5")
    return package.OUT


def verify_desktop(native, name, files, *, marker_name="candidate"):
    """Compare staged digests with the same validated native build used by esp_export."""
    key, exported = DIR + OLD, DIR + name
    build = files[exported]
    require(re.fullmatch("[0-9a-f]{64}", build), "invalid staged kernel digest")
    slot, package = native / build, native / "packages" / build
    require(slot.resolve() == slot and package.resolve() == package, "redirected native build")
    require(marker_name in ("candidate", "candidate-bt"), "unknown build slot")
    marker = payload._read(native / marker_name, 1)
    require(marker == (build + "\n").encode("ascii"), "ESP does not match the active native build")
    # device_package.package records the desktop-only cache, before service_trust
    # selects Wifi.trustcache for option 5. Check both against the actual slot.
    pins = json.loads(payload._read(package / "sha256.json", 1))
    require(isinstance(pins, dict) and pins.get(key) == build == digest(slot / "kernel.macho"),
            "wrong native kernel")
    require(pins.get(key + ".gpuaddon") == files[exported + ".gpuaddon"]
            == digest(slot / "Desktop.gpuaddon"), "GPU addon differs from native build")
    desktop = payload._read(slot / "Desktop.trustcache", 16)
    require(pins.get(key + ".trustcache") == sha(desktop), "wrong native desktop trustcache")
    selected = payload._read(slot / "Wifi.trustcache", 16)
    require(sha(selected) == files[exported + ".trustcache"], "ESP trustcache differs from native build")
    require(payload._trustcache(desktop) == payload._trustcache(selected)[:4],
            "desktop trust modules differ from native package")
    # device.build can promote another slot while the large kernel is hashed.
    require(payload._read(native / marker_name, 1) == marker, "native candidate changed during validation")


def upgrade_trust(base, kernel, files):
    """Preserve the installed release, keyboard and Wi-Fi trust modules."""
    suffix = ".trustcache"

    def read(path):
        return payload._read(path.with_name(path.name + suffix), 16)

    old = read(base)
    require(sha(old) == files[DIR + OLD + suffix], "wrong installed trustcache")
    new = read(kernel)
    before, after = payload._trustcache(old), payload._trustcache(new)
    # release_apfs.trustcache + desktop_addon.stage + osk.build_cache +
    # wifi.services.stage. Only the signed plugin and boot helper can change.
    require(len(before) == len(after) == 6 and before[:3] == after[:3],
            "changed 26C62 trust modules or missing service module")
    require(before[4:] == after[4:], "changed installed keyboard or Wi-Fi trust module")
    desktop = after[3]
    require(len(desktop) == 24 + 2 * 24 and
            all(desktop[i + 20:i + 24] == b"\x02\0\0\0" for i in range(24, len(desktop), 24)),
            "expected two desktop trust entries")
    return sha(new)


def candidate_files(esp, base, folder, files):
    kernel = esp / DIR / OLD
    kernel_digest = digest(kernel)
    name = "kernel-" + kernel_digest[:12] + ".macho"
    require(kernel_digest != files[DIR + OLD], "refusing to relabel the original kernel as tuned")
    require(b"HID class initialization failed after" in kernel.read_bytes(), "missing tuned HID driver")
    verify_host(kernel)
    for path, expected in files.items():
        if path.startswith("WIFI_FW/"):
            require(digest(esp / path) == expected, "Wi-Fi firmware differs from tested USB set " + path)
    norm = payload.verify(kernel)
    osk_compat.compare(base, kernel)
    trusted = upgrade_trust(base, kernel, files)
    require(digest(kernel.with_name(OLD + ".vroot")) == files[DIR + OLD + ".vroot"],
            "volume root policy changed")
    target = folder / DIR / name
    target.parent.mkdir(parents=True)
    for ext in SIDE:
        dest = target.with_name(name + ext)
        if ext == ".adt":
            dest.write_bytes(norm)
        else:
            src = kernel.with_name(OLD + ext)
            shutil.copyfile(src, dest)
            require(digest(src) == digest(dest), "payload changed during staging")
        files[DIR + name + ext] = digest(dest)
    require(files[DIR + name] == kernel_digest, "candidate changed during staging")
    require(files[DIR + name + ".trustcache"] == trusted, "trustcache changed during staging")
    require(files[DIR + name + ".vroot"] == files[DIR + OLD + ".vroot"], "volume root changed during staging")
    return name


def save_config(folder, menu, entries):
    path = folder / CONFIG
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(menu)
    entries[CONFIG] = sha(menu)
    (folder / "SHA256SUMS").write_bytes(manifest(entries))


def previous_profile(folder, expected, current):
    """Reconstruct a single pinned prior menu. Never import scripts or payloads."""
    require(isinstance(expected, str) and re.fullmatch(r"[0-9a-f]{64}", expected),
            "previous profile needs an independent manifest pin")
    sums = folder / "SHA256SUMS"
    require(not folder.is_symlink() and sums.is_file() and not sums.is_symlink()
            and sums.stat().st_size <= 8192, "invalid previous manifest")
    data = sums.read_bytes()
    require(sha(data) == expected, "previous manifest pin mismatch")
    original, base = reference()
    rows = data.decode("ascii").splitlines()
    files = {path: value for value, path in (row.split("  ", 1) for row in rows)}
    require(len(files) == len(base) + len(SIDE) and manifest(files) == data and
            all(re.fullmatch(r"[0-9a-f]{64}", value) for value in files.values()),
            "noncanonical previous manifest")
    names = [path[len(DIR):] for path in files if path.startswith(DIR)
             and path.endswith(".macho") and path not in base]
    require(len(names) == 1, "expected one previous candidate")
    name = names[0]
    require(name != current and name == "kernel-" + files[DIR + name][:12] + ".macho"
            and files[DIR + name] != base[DIR + OLD], "ambiguous previous candidate")
    require(set(files) - set(base) == {DIR + name + ext for ext in SIDE} and
            all(files[k] == value for k, value in base.items() if k != CONFIG) and
            files[DIR + name + ".vroot"] == base[DIR + OLD + ".vroot"],
            "previous files do not match this installation")
    menu = make_menu(original, name)
    require(sha(menu) == files[CONFIG], "previous boot profile changed")
    return menu, files


def write_updater(root, *, media=False):
    script = (HERE / "apply.ps1.in").read_text(encoding="ascii")
    for key in ("original", "input", "tuned", "previous"):
        path = root / key / "SHA256SUMS"
        script = script.replace("@@" + key + "@@", digest(path) if path.exists() else "")
    if media:
        require(script.count("# OPTIONAL MEDIA") == 1, "missing media slot")
        script = script.replace("# OPTIONAL MEDIA",
                                "$known['media']='" + digest(root / "media/SHA256SUMS") + "'")
    require("@@" not in script, "unresolved updater tokens")
    (root / "apply.ps1").write_bytes(script.encode("ascii"))


def stage(backup, source, output, esp=None, *, previous=None, previous_sha256=None):
    require((previous is None) == (previous_sha256 is None) and (previous is None or esp),
            "previous requires a pin and a new candidate")
    require(not output.exists() and not output.is_symlink(), "use a fresh output directory")
    require(not output.resolve().is_relative_to(backup.resolve()), "output must be outside backup")
    require(not output.resolve().is_relative_to(source.resolve()), "output must be outside source")
    if esp:
        require(not output.resolve().is_relative_to(esp.resolve()), "output must be outside EFI export")
    base = check_backup(backup)
    check_build(source, backup / "layout.json", base)
    original, files = reference()
    require(sha(manifest(files)) == BASE_SUM, "manifest ordering drift")
    output.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        root = Path(tmp) / "delta"
        save_config(root / "original", original, files.copy())
        save_config(root / "input", make_menu(original), files.copy())
        folder = root / "input"
        if esp:
            folder = root / "tuned"
            name = candidate_files(esp, base, folder, files)
            save_config(folder, make_menu(original, name), files)
            final = folder / DIR / name
            native = check_build(source, backup / "layout.json", final)
            require(payload.verify(final) == final.with_name(name + ".adt").read_bytes(), "staged ADT")
            osk_compat.compare(base, final)
            verify_desktop(native, name, files)
            if previous is not None:
                save_config(root / "previous", *previous_profile(previous, previous_sha256, name))
        write_updater(root)
        require(not output.exists() and not output.is_symlink(), "output appeared during staging")
        root.rename(output)
    return folder.name


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    for name in ("source", "backup", "out"):
        ap.add_argument("--" + name, type=Path, required=True)
    ap.add_argument("--esp", type=Path, help="newly exported internal M9 ESP from build.sh")
    ap.add_argument("--previous", type=Path, help="previous validated Delta/tuned directory")
    ap.add_argument("--previous-sha256", help="independent SHA-256 of the previous tuned/SHA256SUMS")
    args = ap.parse_args()
    mode = stage(args.backup, args.source, args.out, args.esp,
                 previous=args.previous, previous_sha256=args.previous_sha256)
    print(f"Validated {mode} delta in {args.out}. No device was modified.")


if __name__ == "__main__":
    main()
