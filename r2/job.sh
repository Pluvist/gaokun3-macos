#!/bin/bash
set -euo pipefail
umask 077
out="/tmp/gk3-$GITHUB_RUN_ID"
export HOMEBREW_NO_AUTO_UPDATE=1 HOMEBREW_NO_INSTALL_CLEANUP=1
export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
case "$1" in
  kernel)
    if ! command -v rustup >/dev/null; then
      brew install rustup
      export PATH="$(brew --prefix rustup)/bin:$PATH"
    fi
    GK3_COMPACT_BUILD=1 GK3_BUILD_BT_SIDECAR=1 GK3_BUILD_VT=1 GK3_SOURCE_REV="$REV" \
      bash upgrade/build.sh "$PWD/driver" "$RUNNER_TEMP/bind" "$out"
    test -s "$out/candidate.zip"
    test -s "$out/candidate-bt.zip"
    ;;
  audio)
    python3.12 upgrade/audio_hal.py --source "$PWD/driver" --out "$out" --revision "$REV"
    test -s "$out/audio-hal.zip"
    test -s "$out/audio-hal.sha256"
    ;;
  tools)
    mkdir "$out" "$RUNNER_TEMP/tool-build"
    bash upgrade/tablet_tools.sh "$PWD/driver" "$PWD/diagnostics" "$out" "$RUNNER_TEMP/tool-build"
    # Keep the Bluetooth development tool separate from the macOS service.
    # Compile and sign it only. Do not run it on CI.
    xcrun --sdk macosx clang -arch arm64 -O2 -fblocks -Wall -Wextra -Werror \
      driver/board/gaokun3/bluetooth/BlueTool.c -o "$out/Tools/BlueTool"
    cd "$out/Tools"
    for tool in BlueTool camera-select gk3-pressure gk3-biometry gk3-gpu gk3-frames hbt; do
      xcrun lipo "$tool" -verify_arch arm64
      codesign --verify --strict "$tool"
    done
    shasum -a 256 BlueTool >> SHA256SUMS
    shasum -a 256 -c SHA256SUMS
    printf '%s\n' "$REV" > source-revision
    /usr/bin/zip -X -q ../tools.zip BlueTool camera-select gk3-pressure gk3-biometry \
      gk3-gpu gk3-frames hbt SHA256SUMS source-revision
    cd ..
    shasum -a 256 tools.zip > tools.sha256
    ;;
  checks)
    cd driver
    export GK3_APFS_LAYOUT="$RUNNER_TEMP/test-layout.json"
    python3.12 - <<'PY'
import json, os
names = ("os", "data", "app", "systemos", "container")
values = {s: f"00000000-0000-4000-8000-{i:012d}" for i, s in enumerate(names, 1)}
with open(os.environ["GK3_APFS_LAYOUT"], "x") as f:
    json.dump(dict(values, bytes=4096), f)
PY
    # Stage the pinned Objective-C++ patches, GPU references and touch
    # headers. A bare checkout would silently skip their host tests.
    # A failed Git transfer may end with early EOF. Keep prior complete
    # checkouts and re-run only the idempotent pinned fetcher. Never
    # retry a failed test, patch or checksum.
    fetch_sources() {
      local attempt
      for attempt in 1 2 3; do
        if "$@"; then return 0; fi
        if [ "$attempt" = 3 ]; then return 1; fi
        echo "Retrying source checkout after attempt $attempt" >&2
        sleep "$((attempt * 5))"
        export GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=http.version GIT_CONFIG_VALUE_0=HTTP/1.1
      done
    }
    (fetch_sources python3.12 -B tools/fetch.py)
    (fetch_sources python3.12 -B tools/fetch.py --audio-mic)
    # The kernel builder normally populates these gitlinks. A standalone
    # checkout contains empty directories until they are initialized.
    modules=(drivers/ArmCpu drivers/GopFramebuffer kits/AdrenoPM4 kits/AdrenoFirmware kits/ArmSmmu4K)
    u=.build/src/UniXNU
    (fetch_sources git -C "$u" submodule update --init --depth=1 --jobs 3 -- "${modules[@]}")
    for m in "${modules[@]}"; do
      expected=$(git -C "$u" rev-parse "HEAD:$m")
      actual=$(git -C "$u/$m" rev-parse HEAD)
      test "$expected" = "$actual"
      echo "Verified $m $actual"
    done
    test -s "$u/drivers/GopFramebuffer/NativeLegacyDisplay.cpp"
    test -s "$u/kits/AdrenoPM4/AdrenoPM4.c"
    PYTHONPATH=tools/_lib python3.12 -B - <<'PY'
from pathlib import Path
from tempfile import TemporaryDirectory
import native_touch
with TemporaryDirectory() as tmp:
    native_touch.digitizer(Path(tmp))
    native_touch.himax_tracker(Path(tmp))
PY
    test -s .build/upstream/NativeMetal-latest/objc/NativeAdrenoMetalV2/NativeAdrenoMetalV2.mm
    # Exercise integration and sanitizer harnesses too, using the same
    # entry point as make check-candidates in the kernel job.
    python3.12 -B tests/check_rework.py
    ;;
  *) exit 2 ;;
esac
