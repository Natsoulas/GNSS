#!/usr/bin/env bash
# End-to-end check: generate scenarios with homesim-gen, decode them with GNSS-SDR,
# and compare the receiver's position fixes with the simulated truth.
#   1. static receiver, ideal clock
#   2. receiver driving a 200 m circle at 20 m/s, with 0.5 ms clock offset and 0.5 ppm drift
#   3. the same drive loaded from scenarios/drive-circle.ini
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

run_case() {
  local name="$1"; shift
  local dir="$WORK/$name"
  mkdir -p "$dir"
  echo "== $name"
  "$BUILD/homesim-gen" -e "$ROOT/data/brdc0010.22n" -t 2022/01/01,11:30:00 \
    -l "$LAT,$LON,$HGT" "$@" -d "$DURATION" -s 2.6e6 -f sc8 -o "$dir/sim.bin" --truth "$dir/truth" \
    2> "$dir/homesim-gen.log"
  cp "$ROOT/verify/gnss-sdr_gps_l1_ibyte.conf" "$dir/"
  (cd "$dir" && gnss-sdr --config_file=gnss-sdr_gps_l1_ibyte.conf > gnss-sdr.log 2>&1) || true
  python3 "$ROOT/tools/homesim_score.py" --truth "$dir/truth" --log "$dir/pvt.nmea" --csv "$dir/errors.csv"
  rm -f "$dir/sim.bin"
}

mkdir -p "$WORK"
echo "Working in $WORK"
run_case static
run_case moving --circle 200,20 --clock-bias 0.0005 --clock-drift 0.5
run_case scenario-file --scenario "$ROOT/scenarios/drive-circle.ini"
