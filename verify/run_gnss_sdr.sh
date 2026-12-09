#!/usr/bin/env bash
# End-to-end check: generate a scenario with homesim-gen, decode it with GNSS-SDR,
# and compare the receiver's position fix with the simulated truth.
#
# Usage: verify/run_gnss_sdr.sh [build_dir] [work_dir]
# Needs: gnss-sdr on PATH (e.g. `sudo apt install gnss-sdr` on Ubuntu 24.04), python3.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="${1:-$ROOT/build}"
WORK="${2:-$(mktemp -d)}"
LAT=37.4275
LON=-122.1697
HGT=30
DURATION=${DURATION:-90}

mkdir -p "$WORK"
echo "Working in $WORK"
"$BUILD/homesim-gen" -e "$ROOT/data/brdc0010.22n" -t 2022/01/01,11:30:00 \
  -l "$LAT,$LON,$HGT" -d "$DURATION" -s 2.6e6 -f sc8 -o "$WORK/sim.bin"

cp "$ROOT/verify/gnss-sdr_gps_l1_ibyte.conf" "$WORK/"
(cd "$WORK" && gnss-sdr --config_file=gnss-sdr_gps_l1_ibyte.conf > gnss-sdr.log 2>&1) || true

python3 "$ROOT/verify/check_fix.py" "$WORK" "$LAT" "$LON" "$HGT"
