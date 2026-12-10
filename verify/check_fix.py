#!/usr/bin/env python3
"""Compares GNSS-SDR's NMEA position output with the simulated truth.

Usage:
  check_fix.py WORK_DIR LAT LON HEIGHT             static receiver
  check_fix.py WORK_DIR --truth PREFIX_rx.csv      moving receiver (homesim-gen --truth)

Exits non-zero if there is no fix or the mean error exceeds the thresholds below.
"""
import bisect
import csv
import math
import sys
from pathlib import Path

MAX_MEAN_HORIZONTAL_M = 10.0
MAX_MEAN_VERTICAL_M = 15.0
MAX_RMS_HORIZONTAL_M = 15.0
GPS_UTC_LEAP_S = 18  # valid for 2017 onwards


def parse_gga(path):
    """Returns (utc_seconds_of_day, lat, lon, ellipsoidal_height) for each valid GGA."""
    fixes = []
    for line in Path(path).read_text(errors="ignore").splitlines():
        parts = line.strip().split(",")
        if len(parts) < 10 or not parts[0].endswith("GGA") or parts[6] in ("", "0"):
            continue
        hms = parts[1]
        sod = int(hms[0:2]) * 3600 + int(hms[2:4]) * 60 + float(hms[4:])
        lat = int(parts[2][:2]) + float(parts[2][2:]) / 60.0
        lat = -lat if parts[3] == "S" else lat
        lon = int(parts[4][:3]) + float(parts[4][3:]) / 60.0
        lon = -lon if parts[5] == "W" else lon
        geoid = float(parts[11]) if len(parts) > 11 and parts[11] else 0.0
        fixes.append((sod, lat, lon, float(parts[9]) + geoid))
    return fixes


def load_truth(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            rows.append((float(r["gps_sow"]) % 86400.0, float(r["lat"]), float(r["lon"]),
                         float(r["height"])))
    return rows


def interp_truth(truth, sod_gps):
    times = [r[0] for r in truth]
    i = bisect.bisect_left(times, sod_gps)
    if i <= 0 or i >= len(truth):
        return None
    a, b = truth[i - 1], truth[i]
    w = (sod_gps - a[0]) / (b[0] - a[0])
    return tuple(a[k] + w * (b[k] - a[k]) for k in (1, 2, 3))


def main():
    work = Path(sys.argv[1])
    truth = None
    if sys.argv[2] == "--truth":
        truth = load_truth(sys.argv[3])
    else:
        static = tuple(map(float, sys.argv[2:5]))
    nmea = work / "pvt.nmea"
    if not nmea.exists():
        print(f"FAIL: no {nmea}; see {work / 'gnss-sdr.log'}")
        return 1
    fixes = parse_gga(nmea)
    if not fixes:
        print("FAIL: GNSS-SDR produced no position fix")
        return 1
    r_earth = 6378137.0
    dn, de, du = [], [], []
    for sod, lat, lon, h in fixes:
        ref = static if truth is None else interp_truth(truth, sod + GPS_UTC_LEAP_S)
        if ref is None:
            continue
        dn.append(math.radians(lat - ref[0]) * r_earth)
        de.append(math.radians(lon - ref[1]) * r_earth * math.cos(math.radians(ref[0])))
        du.append(h - ref[2])
    n = len(dn)
    if n == 0:
        print("FAIL: no fixes overlap the truth time span")
        return 1
    mn, me, mu = sum(dn) / n, sum(de) / n, sum(du) / n
    horiz = math.hypot(mn, me)
    rms_h = math.sqrt(sum(a * a + b * b for a, b in zip(dn, de)) / n)
    print(f"{n} fixes. Mean error: north {mn:+.2f} m, east {me:+.2f} m, up {mu:+.2f} m")
    print(f"Mean horizontal error {horiz:.2f} m, horizontal RMS {rms_h:.2f} m")
    if horiz > MAX_MEAN_HORIZONTAL_M or abs(mu) > MAX_MEAN_VERTICAL_M or rms_h > MAX_RMS_HORIZONTAL_M:
        print("FAIL: error above threshold")
        return 1
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
