#!/usr/bin/env python3
"""Compares GNSS-SDR's NMEA position output with the simulated receiver position.

Usage: check_fix.py WORK_DIR LAT LON HEIGHT
Exits non-zero if there is no fix or the mean error exceeds the thresholds below.
"""
import math
import sys
from pathlib import Path

MAX_MEAN_HORIZONTAL_M = 10.0
MAX_MEAN_VERTICAL_M = 15.0


def parse_gga(path):
    fixes = []
    for line in Path(path).read_text(errors="ignore").splitlines():
        parts = line.strip().split(",")
        if len(parts) < 10 or not parts[0].endswith("GGA") or parts[6] in ("", "0"):
            continue
        lat = int(parts[2][:2]) + float(parts[2][2:]) / 60.0
        lat = -lat if parts[3] == "S" else lat
        lon = int(parts[4][:3]) + float(parts[4][3:]) / 60.0
        lon = -lon if parts[5] == "W" else lon
        alt = float(parts[9])
        geoid = float(parts[11]) if len(parts) > 11 and parts[11] else 0.0
        fixes.append((lat, lon, alt + geoid))  # ellipsoidal height
    return fixes


def main():
    work, lat0, lon0, h0 = sys.argv[1], *map(float, sys.argv[2:5])
    nmea = Path(work) / "pvt.nmea"
    if not nmea.exists():
        print(f"FAIL: no {nmea}; see {Path(work) / 'gnss-sdr.log'}")
        return 1
    fixes = parse_gga(nmea)
    if not fixes:
        print("FAIL: GNSS-SDR produced no position fix")
        return 1
    r_earth = 6378137.0
    dn = [(f[0] - lat0) * math.pi / 180 * r_earth for f in fixes]
    de = [(f[1] - lon0) * math.pi / 180 * r_earth * math.cos(math.radians(lat0)) for f in fixes]
    du = [f[2] - h0 for f in fixes]
    n = len(fixes)
    mn, me, mu = sum(dn) / n, sum(de) / n, sum(du) / n
    horiz = math.hypot(mn, me)
    rms_h = math.sqrt(sum(a * a + b * b for a, b in zip(dn, de)) / n)
    print(f"{n} fixes. Mean error: north {mn:+.2f} m, east {me:+.2f} m, up {mu:+.2f} m")
    print(f"Mean horizontal error {horiz:.2f} m, horizontal RMS {rms_h:.2f} m")
    if horiz > MAX_MEAN_HORIZONTAL_M or abs(mu) > MAX_MEAN_VERTICAL_M:
        print("FAIL: error above threshold")
        return 1
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
