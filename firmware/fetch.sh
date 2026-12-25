#!/bin/bash
# Downloads Qualcomm's QCA6390 Bluetooth firmware from linux-firmware (pinned, checksummed). Not stored in this repo.
set -euo pipefail
cd "$(dirname "$0")"
BASE=https://gitlab.com/kernel-firmware/linux-firmware/-/raw/20261124/qca
for f in htbtfw20.tlv htnv20.bin; do [ -s $f ] || curl -fsSL -o $f "$BASE/$f"; done
shasum -a 256 -c SHA256SUMS
