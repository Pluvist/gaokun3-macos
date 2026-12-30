#!/bin/bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Compile on an Apple Silicon Mac. Run only tests in a private temp folder.
set -euo pipefail
test "$(uname -sm)" = "Darwin arm64"
root="$(cd "$(dirname "$0")/../.." && pwd -P)"
out="${1:?provide a new output folder}"
mkdir "$out"
out="$(cd "$out" && pwd -P)"
cd "$root"
sdk="$(xcrun --sdk macosx --show-sdk-path)"
swift=(xcrun --sdk macosx swiftc -parse-as-library -swift-version 5 -target arm64-apple-macos14.0
    -sdk "$sdk" -import-objc-header tools/camera/CameraSelection.h -framework Foundation
    tools/camera/CameraJournal.swift)
"${swift[@]}" -framework AVFoundation tools/camera/select.swift -o "$out/camera-select"
"${swift[@]}" tests/cammac_journal.swift -o "$out/journal-test"
cxx=(xcrun --sdk macosx clang++ -target arm64-apple-macos14.0 -isysroot "$sdk" -std=c++17
    -O2 -Wall -Wextra -Werror -I board/gaokun3/native)
"${cxx[@]}" -c tools/camera/CameraNative.cpp -o "$out/native.o"
# Check the production import independently of every fixture declaration.
xcrun --sdk macosx swiftc -parse-as-library -swift-version 5 -target arm64-apple-macos14.0 \
    -sdk "$sdk" -import-objc-header tools/camera/CameraNative.h -typecheck \
    tools/camera/CameraNative.swift tools/camera/CameraProvider.swift tools/camera/CameraSurface.swift
"${cxx[@]}" -c tests/cammac_sensor.cpp -o "$out/sensor.o"
"${cxx[@]}" tests/cammac_native.cpp "$out/native.o" -o "$out/native-test"
xcrun --sdk macosx swiftc -parse-as-library -swift-version 5 -target arm64-apple-macos14.0 \
    -sdk "$sdk" -import-objc-header tests/cammac_bridge.h -framework Foundation \
    -framework CoreMediaIO -framework CoreAudio -framework CoreMedia -framework CoreVideo \
    -lc++ "$out/sensor.o" "$out/native.o" tools/camera/CameraNative.swift \
    tools/camera/CameraProvider.swift tools/camera/CameraSurface.swift \
    tests/cammac_provider.swift -o "$out/provider-test"
cd "$out"
./journal-test
./native-test
./provider-test
file camera-select
