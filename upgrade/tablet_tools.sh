#!/bin/bash
# Build the read-only probes and run their deterministic tests only.
set -euo pipefail
umask 077
[ "$(uname -sm)" = "Darwin arm64" ]
src=$1
diag=$2
out=$3
tmp=$4
mkdir "$out/Tools"
bins="$out/Tools"
cd "$src"
/bin/bash tools/camera/build-mac.sh "$tmp/camera"
cp "$tmp/camera/camera-select" "$bins/"
xcrun clang++ -std=c++17 -O2 -Wall -Wextra -Werror tests/pen_probe_host.cpp -o "$tmp/pen-test"
"$tmp/pen-test"
xcrun clang++ -std=c++17 -O2 -Wall -Wextra -Werror -arch arm64 -mmacosx-version-min=14.0 \
    tools/pen/pressure.cpp -framework IOKit -framework CoreFoundation -o "$bins/gk3-pressure"
python3.12 -B tools/fingerprint/test_board.py
xcrun swiftc -O -swift-version 5 -target arm64-apple-macos14.0 -framework LocalAuthentication \
    -framework IOKit tools/fingerprint/biometry.swift -o "$bins/gk3-biometry"
xcrun swiftc -O -swift-version 5 -target arm64-apple-macos14.0 -framework Metal \
    -framework IOKit tools/graphics/render.swift -o "$bins/gk3-gpu"
for tool in gk3-biometry gk3-gpu; do "$bins/$tool" --self-test; done
xcrun clang -std=gnu11 -Wall -Wextra -Werror -O2 tools/bt/hbt.c -o "$bins/hbt"
xcrun clang -std=gnu11 -Wall -Wextra -Werror -O2 tests/hbt_host.c -o "$tmp/hbt-test"
"$tmp/hbt-test"
cp -R "$diag/nframe" "$tmp/nframe"
/bin/sh "$tmp/nframe/build-mac.sh"
cp "$tmp/nframe/build/nframe" "$bins/gk3-frames"
cd "$bins"
for tool in camera-select gk3-pressure gk3-biometry gk3-gpu gk3-frames hbt; do
    test -x "$tool"
    codesign --verify "$tool"
    shasum -a 256 "$tool" >> SHA256SUMS
done
shasum -a 256 -c SHA256SUMS
