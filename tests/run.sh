#!/bin/bash
# Runs the real daemon between a simulated chip and a simulated bluetoothd. Needs build.sh and firmware/fetch.sh first.
set -euo pipefail
cd "$(dirname "$0")"
clang -O2 -Wall -I../daemon msbc_tool.c -o msbc_tool
python3 simvoice.py
