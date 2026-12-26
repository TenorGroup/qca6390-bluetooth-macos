#!/bin/bash
# Builds the kext and the daemon with the Xcode command line tools.
set -euo pipefail
cd "$(dirname "$0")"
S=$(xcrun --show-sdk-path); K=kext/TenorBT.kext/Contents
mkdir -p $K/MacOS
clang++ -arch x86_64 -mmacosx-version-min=13.0 -isysroot "$S" -std=gnu++17 -mkernel -fapple-kext -fno-builtin \
  -nostdinc -nostdinc++ -I"$S/System/Library/Frameworks/Kernel.framework/Headers" \
  -DKERNEL -DKERNEL_PRIVATE -DDRIVER_PRIVATE -DAPPLE -DNeXT -O2 -Wall -Wno-deprecated-declarations \
  -Wno-inconsistent-missing-override -c kext/TenorBT.cpp -o kext/TenorBT.o
clang++ -arch x86_64 -mmacosx-version-min=13.0 -isysroot "$S" -nostdlib -Xlinker -kext -Xlinker -export_dynamic \
  kext/TenorBT.o -o $K/MacOS/TenorBT
plutil -lint $K/Info.plist daemon/vn.tenor.bt.plist
clang -arch x86_64 -mmacosx-version-min=13.0 -O2 -Wall daemon/tenorbtd.c -o daemon/tenorbtd \
  -framework IOKit -framework CoreFoundation
codesign -f -s - daemon/tenorbtd
echo "built $K/MacOS/TenorBT and daemon/tenorbtd"
