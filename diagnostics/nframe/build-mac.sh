#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
set -eu
cd "$(dirname "$0")"
mkdir -p build
export TMPDIR="$PWD/build"
flags="-std=c11 -O2 -Wall -Wextra -Werror -mmacosx-version-min=14.0"
xcrun --sdk macosx clang $flags -c nframe.c -o build/nframe.o
xcrun --sdk macosx clang $flags test_nframe.c build/nframe.o -o build/test_nframe
./build/test_nframe
xcrun --sdk macosx clang $flags -fobjc-arc main.m build/nframe.o \
    -framework AppKit -framework QuartzCore -framework CoreFoundation -framework Foundation \
    -o build/nframe
echo "Built $PWD/build/nframe"
