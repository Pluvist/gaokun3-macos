#!/bin/bash
# Build the separate 26C62 candidate for the existing 256 GiB installation.
# All outputs, including temporary images, stay away from the original backup.
set -euo pipefail
umask 077
die() { echo "build: $*" >&2; exit 1; }
if [ "$#" -lt 2 ] || [ "$#" -gt 3 ]; then
    die "usage: bash build.sh /path/to/upstream /path/to/GK3256 [new-output-directory]"
fi
[ "$(uname -s)" = Darwin ] && [ "$(uname -m)" = arm64 ] || die "Apple Silicon macOS with Xcode is required"
unset CDPATH SDKROOT PYTHON
tools="$(cd -P "$(dirname "$0")" && pwd)"
src="$(cd -P "$1" && pwd)"
backup="$(cd -P "$2" && pwd)"
[ -f "$src/tools/_lib/wifi/backup.py" ] ||
    die "use the matching upgrade source with tools/_lib/wifi/backup.py"
[ "${GK3_PIN_SERVICES:-}" != 1 ] ||
    die "GK3_PIN_SERVICES=1 selects #15211 services and conflicts with the installed 26C62 pair"
case "${GK3_BT_TTY:-0}" in
    0) ;;
    *) die "GK3_BT_TTY is for a separate development slot. Unset it for the USB upgrade" ;;
esac
# Compact builds use the same Mac path up to esp_export. Only the local
# machine with the original backup is allowed to produce a Delta.
unset GK3_VERIFIED_POLICY
compact=""
tcb="$backup/ESP/tcblaunch.exe"
case "${GK3_COMPACT_BUILD:-0}" in
    0) ;;
    1) compact=--compact
       [[ "${GK3_SOURCE_REV:-}" =~ ^[0-9a-f]{40}$ ]] || die "missing compact source revision"
       ;;
    *) die "invalid GK3_COMPACT_BUILD" ;;
esac
# These switches select wrapper behavior. Even the daily build rejects any
# unrelated exported GK3_* = 1 as a mixed device profile.
bt_sidecar=0
case "${GK3_BUILD_BT_SIDECAR:-0}" in
    0) ;;
    1) [ -n "$compact" ] || die "GK3_BUILD_BT_SIDECAR requires a compact export"
       bt_sidecar=1 ;;
    *) die "invalid GK3_BUILD_BT_SIDECAR" ;;
esac
case "${GK3_BUILD_VT:-0}" in
    0) build_vt=0 ;;
    1) build_vt=1 ;;
    *) die "invalid GK3_BUILD_VT" ;;
esac
unset GK3_COMPACT_BUILD GK3_BUILD_BT_SIDECAR GK3_BUILD_VT
py="$(command -v python3.12)" || die "install Python 3.12 first"
case "$py" in /*) ;; */*) py="$PWD/$py" ;; esac
for cmd in brew rustup git xcodebuild xcrun aea compression_tool; do
    command -v "$cmd" >/dev/null || die "install $cmd first"
done
xcodebuild -version
xcrun --sdk macosx --show-sdk-path
unset GK3_APFS_LAYOUT GK3_UPSTREAM_DIR GK3_BUILD_KIND GK3_SYSTEM_KEYCHAIN GK3_IRIS_VT PYTHONHOME PYTHONPATH
export GK3_OS=26C62 HOMEBREW_NO_AUTO_UPDATE=1 PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
export CARGO_NET_OFFLINE=false NATIVE_METAL_A690_DESKTOP=1
ipsw_input="${UNIXNU_IPSW:-}"
case "$ipsw_input" in ""|/*) ;; *) die "UNIXNU_IPSW must be an absolute path" ;; esac
out="$("$py" "$tools/prepare_build.py" copy "$src" "$backup" --out "${3:-/tmp/gk3-$$}" $compact)"
cd -P "$out/g"
printf 'Working in %s\n' "$PWD"
mkdir .build
mkdir .build/tmp
export TMPDIR="$PWD/.build/tmp"
"$py" -m venv .build/venv
# Meson probes versioned Python executables. A pyenv shim for a different
# selected interpreter returns 127 even when python3.12 is working. Keep
# the real venv first and exclude only pyenv dispatchers for this build.
if [ -n "$compact" ]; then
    PATH="$("$PWD/.build/venv/bin/python3" -I -c '
import os
from pathlib import Path
shims = (Path(os.environ.get("PYENV_ROOT") or Path.home() / ".pyenv") / "shims").resolve()
print(os.pathsep.join(item for item in os.get_exec_path() if item
      and not item.rstrip("/").endswith("/.pyenv/shims")
      and Path(item).resolve() != shims))
')"
    hash -r
fi
export PATH="$PWD/.build/venv/bin:$PATH"
python3 -m pip install cryptography mako pyyaml packaging jinja2
python3 "$tools/prepare_build.py" inputs "$PWD" "$backup" $compact
export GK3_OSK_AGENT="$PWD/.build/installed/gaokun-osk"
export GK3_WIFI_SERVICES="$PWD/.build/installed"
export GK3_NM_BUNDLE_DIR="$PWD/.build/nm_a690_plugin/m9"
export RUSTUP_HOME="$PWD/.build/rustup" RUSTUP_TOOLCHAIN=1.98.0
for formula in llvm lld dtc meson ninja nasm zstd bison flex pkgconf glslang shaderc spirv-tools; do
    brew list --versions "$formula" >/dev/null 2>&1 || brew install "$formula"
done
tool_path="$PATH"
for formula in llvm lld bison flex; do
    prefix="$(brew --prefix "$formula")"
    tool_path="$prefix/bin:$tool_path"
done
export PATH="$PWD/.build/venv/bin:$tool_path"
if ! command -v glslangValidator >/dev/null; then
    glslang="$(command -v glslang)" || die "missing glslang or glslangValidator"
    ln -s "$glslang" .build/venv/bin/glslangValidator
fi
rustup toolchain install 1.98.0 --profile minimal --component rust-src
rustup default 1.98.0
df -h .
make fetch
python3 tools/fetch.py --video-planes
make mesa
make local-nm-rotate
python3 tools/build_plugin.py --ws-gmem --ws-capture-fix --sync-video-planes --work-dir "$GK3_NM_BUNDLE_DIR"
# The pinned UniXNU build uses JOBS for BaseTools. With macOS make 3.81,
# VfrCompile can compile VfrLexer.cpp before the paired header is complete.
# Keep the override local to the disposable EFI build, including its children.
JOBS=1 python3 tools/build_efi.py
if [ -z "$ipsw_input" ]; then
    mkdir -p .build/ipsw
    ipsw_input="$PWD/.build/ipsw/UniversalMac_27.3_26C62_Restore.ipsw"
    restore_url="$(cat .build/installed/restore.url)"
    [ -n "$restore_url" ] || die "empty restore URL"
    curl -fsSL --retry 4 -C - -o "$ipsw_input" "$restore_url"
fi
export UNIXNU_IPSW="$ipsw_input"
python3 "$tools/prepare_build.py" ipsw "$PWD" "$backup"
if [ -n "$compact" ]; then
    export GK3_VERIFIED_POLICY=1
    policy=--installed-policy
    tcb="$PWD/.build/installed/tcblaunch.exe"
    curl -fsSL --retry 3 https://raw.githubusercontent.com/gaokun3/packages/7e1ec179def782f8e3b7d278ecf104e40b1ffd83/platform/el2/tcblaunch.exe -o "$tcb"
    printf '%s  %s\n' 20679a1586d0211d1ff98730194bd53bbd10b7c844f3b6b3c6b404011b033b28 "$tcb" | shasum -a 256 -c -
else
    policy=""
    python3 "$tools/prepare_build.py" store "$PWD" "$backup"
fi
python3 "$tools/reuse_layout.py" --source "$PWD" --layout "$backup/layout.json" --ipsw "$UNIXNU_IPSW" $policy
df -h .
export XNU_EXTRA_CFLAGS="-Wno-reserved-identifier -Wno-pre-c11-compat -Wno-missing-designated-field-initializers -Wno-suggest-override -Wno-unnecessary-virtual-specifier -Wno-suggest-destructor-override -Wno-ms-bitfield-padding -fmacro-prefix-map=$PWD/.build/gaokun3/gaokun3/macos-27.3-26C62/gaokun3_macos/tree/=./ -fmacro-prefix-map=$PWD/=./"
if [ "$build_vt" = 1 ]; then
    python3 tools/build_kernel.py --iris-vt
else
    python3 tools/build_kernel.py
fi
make check-candidates
boot_args="$(cat .build/installed/flags)"
[ -n "$boot_args" ] || die "empty installed boot arguments"
python3 tools/esp_export.py --output "$out/ESP" --efi-dir .build/efi/pair \
    --tcblaunch "$tcb" --boot-args "$boot_args"
if [ "$build_vt" = 1 ]; then
    # Keep the installed flags on the fallback paths. The local media
    # assembler adds opt-in VT entries only after verifying the final image.
    python3 - "$out/ESP/EFI/UniXNU/Payloads/kernel-d31.macho" <<'PY'
import sys
from pathlib import Path
sys.path.insert(0, "tools/_lib")
from device_package import validate_video_options
validate_video_options({"gk-vfw": "1", "gk-vt": "1"}, Path(sys.argv[1]))
PY
fi
(cd "$out/ESP" && shasum -a 256 -c SHA256SUMS)
if [ -n "$compact" ]; then
    python3 "$tools/cloud_return.py" pack --source "$PWD" --esp "$out/ESP" --out "$out/candidate.zip" --revision "$GK3_SOURCE_REV"
    if [ "$bt_sidecar" = 1 ]; then
        # Same board and source, different marker. Do not power the controller
        # or send Bluetooth firmware to CI. The normal updater refuses this ZIP.
        daily="$(cat .build/native/candidate)"
        GK3_BT_TTY=1 python3 tools/build_kernel.py --skip-wifi
        bt="$(cat .build/native/candidate-bt)"
        [[ "$bt" =~ ^[0-9a-f]{64}$ && "$daily" != "$bt" ]] || die "Bluetooth slot not isolated"
        [ "$daily" = "$(cat .build/native/candidate)" ] || die "daily candidate changed"
        python3 tools/esp_export.py --package "$bt" --output "$out/BT-ESP" --efi-dir .build/efi/pair \
            --tcblaunch "$tcb" --boot-args "$boot_args"
        (cd "$out/BT-ESP" && shasum -a 256 -c SHA256SUMS)
        python3 "$tools/cloud_return.py" pack --development-bt --source "$PWD" --esp "$out/BT-ESP" \
            --out "$out/candidate-bt.zip" --revision "$GK3_SOURCE_REV"
    fi
    printf 'Candidate packed for local validation in %s/candidate.zip.\n' "$out"
    exit 0
fi
python3 "$tools/stage.py" --source "$PWD" --backup "$backup" --esp "$out/ESP" --out "$out/Delta"
printf 'Validated update in %s/Delta. No disk was flashed.\n' "$out"
