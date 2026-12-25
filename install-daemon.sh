#!/bin/bash
# Installs the daemon, its firmware and the launchd job. Run with sudo, after build.sh and firmware/fetch.sh.
# The kext is not touched: add it to your OpenCore EFI yourself (see README).   sudo ./install-daemon.sh [remove]
set -euo pipefail
cd "$(dirname "$0")"
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
D="/Library/Application Support/TenorBT"; P=/Library/LaunchDaemons/vn.tenor.bt.plist
launchctl bootout system/vn.tenor.bt 2>/dev/null || true
if [ "${1:-}" = remove ]; then rm -f "$P" "$D"/{tenorbtd,htbtfw20.tlv,htnv20.bin}; rmdir "$D" 2>/dev/null || true; echo removed; exit; fi
for f in daemon/tenorbtd firmware/htbtfw20.tlv firmware/htnv20.bin; do [ -s $f ] || { echo "missing $f"; exit 1; }; done
(cd firmware && shasum -a 256 -c SHA256SUMS)
install -d -o root -g wheel -m 755 "$D"
install -o root -g wheel -m 755 daemon/tenorbtd "$D/"
install -o root -g wheel -m 644 firmware/htbtfw20.tlv firmware/htnv20.bin "$D/"
install -o root -g wheel -m 644 daemon/vn.tenor.bt.plist "$P"
[ -e /dev/tenoruart ] || echo "note: /dev/tenoruart is missing, so the kext is not loaded or your UART has another PCI ID"
launchctl bootstrap system "$P"
echo "installed, log: /var/log/tenorbt.log"
