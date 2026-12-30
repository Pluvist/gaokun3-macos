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
    python3.12 -B tools/fetch.py
    python3.12 -B tools/fetch.py --audio-mic
    PYTHONPATH=tools/_lib python3.12 -B - <<'PY'
from pathlib import Path
from tempfile import TemporaryDirectory
import native_touch
with TemporaryDirectory() as tmp:
    native_touch.digitizer(Path(tmp))
    native_touch.himax_tracker(Path(tmp))
PY
    test -s .build/upstream/NativeMetal-latest/objc/NativeAdrenoMetalV2/NativeAdrenoMetalV2.mm
    python3.12 -B -m unittest discover -s tests -v
    ;;
  *) exit 2 ;;
esac
