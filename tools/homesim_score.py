#!/usr/bin/env python3
"""Scores a receiver's output against homesim-gen truth.

Reads a receiver log, either NMEA text (GGA, plus RMC for the date) or u-blox UBX binary
(NAV-PVT, plus NAV-SAT for per-satellite C/N0). It time-aligns each fix with the simulated
truth and reports position and velocity errors, time to first fix, and, for UBX logs, the
reported C/N0 against the simulated C/N0.

Usage:
  homesim_score.py --truth PREFIX [--log receiver.ubx|receiver.nmea] [--csv errors.csv]
                   [--max-mean-h M] [--max-rms-h M] [--max-mean-v M]

PREFIX is what was passed to homesim-gen --truth (PREFIX_rx.csv, PREFIX_obs.csv).
Exit status is 1 if there are no fixes or a threshold is exceeded, otherwise 0.

Capturing a log: most receivers show up as a serial port over USB. For example,
`cat /dev/ttyACM0 > receiver.ubx` on Linux, with the receiver set to output UBX NAV-PVT and
NAV-SAT (or NMEA GGA/RMC) at 1 to 10 Hz.
"""
import argparse
import bisect
import csv
import math
import struct
import sys
from dataclasses import dataclass, field

GPS_UTC_LEAP_S = 18  # valid since 2017-01-01
WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


@dataclass
class Fix:
    gps_sow: float          # GPS seconds of week (NMEA: derived from UTC + leap seconds)
    lat: float              # deg
    lon: float              # deg
    height: float           # m above the ellipsoid
    vel_ned: tuple = None   # m/s (UBX only)
    num_sv: int = 0


@dataclass
class ReceiverLog:
    fixes: list = field(default_factory=list)
    cn0: dict = field(default_factory=dict)  # (gps_sow, prn) -> dB-Hz (UBX NAV-SAT, GPS only)


# --------------------------------------------------------------------------- parsers

def _nmea_checksum_ok(line):
    if "*" not in line:
        return True
    body, _, cs = line[1:].partition("*")
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    try:
        return calc == int(cs[:2], 16)
    except ValueError:
        return False


def parse_nmea(text):
    log = ReceiverLog()
    for raw in text.splitlines():
        line = raw.strip()
        if not line.startswith("$") or not _nmea_checksum_ok(line):
            continue
        parts = line.split("*")[0].split(",")
        if not parts[0].endswith("GGA") or len(parts) < 12 or parts[6] in ("", "0"):
            continue
        hms = parts[1]
        sod = int(hms[0:2]) * 3600 + int(hms[2:4]) * 60 + float(hms[4:])
        lat = int(parts[2][:2]) + float(parts[2][2:]) / 60.0
        lat = -lat if parts[3] == "S" else lat
        lon = int(parts[4][:3]) + float(parts[4][3:]) / 60.0
        lon = -lon if parts[5] == "W" else lon
        geoid = float(parts[11]) if parts[11] else 0.0
        # GGA carries no date: keep seconds of day (GPS); matched modulo one day.
        log.fixes.append(Fix((sod + GPS_UTC_LEAP_S) % 86400.0, lat, lon, float(parts[9]) + geoid,
                             num_sv=int(parts[7] or 0)))
    return log, True


def _ubx_frames(data):
    i = 0
    n = len(data)
    while i + 8 <= n:
        if data[i] != 0xB5 or data[i + 1] != 0x62:
            i += 1
            continue
        cls, mid, length = data[i + 2], data[i + 3], struct.unpack_from("<H", data, i + 4)[0]
        end = i + 6 + length + 2
        if end > n:
            break
        ck_a = ck_b = 0
        for b in data[i + 2:i + 6 + length]:
            ck_a = (ck_a + b) & 0xFF
            ck_b = (ck_b + ck_a) & 0xFF
        if ck_a == data[end - 2] and ck_b == data[end - 1]:
            yield cls, mid, data[i + 6:i + 6 + length]
            i = end
        else:
            i += 1


def parse_ubx(data):
    log = ReceiverLog()
    for cls, mid, p in _ubx_frames(data):
        if cls == 0x01 and mid == 0x07 and len(p) >= 92:  # NAV-PVT
            itow = struct.unpack_from("<I", p, 0)[0]
            fix_type, flags, _, num_sv = struct.unpack_from("<BBBB", p, 20)
            if fix_type < 3 or not (flags & 0x01):
                continue
            lon, lat, height = struct.unpack_from("<iii", p, 24)
            vn, ve, vd = struct.unpack_from("<iii", p, 48)
            log.fixes.append(Fix(itow / 1000.0, lat * 1e-7, lon * 1e-7, height / 1000.0,
                                 (vn / 1000.0, ve / 1000.0, vd / 1000.0), num_sv))
        elif cls == 0x01 and mid == 0x35 and len(p) >= 8:  # NAV-SAT
            itow = struct.unpack_from("<I", p, 0)[0] / 1000.0
            nsv = p[5]
            for k in range(nsv):
                off = 8 + 12 * k
                if off + 12 > len(p):
                    break
                gnss_id, sv_id, cno = p[off], p[off + 1], p[off + 2]
                if gnss_id == 0 and cno > 0:
                    log.cn0[(round(itow, 3), sv_id)] = float(cno)
    return log, False


def load_log(path):
    with open(path, "rb") as f:
        data = f.read()
    if b"\xb5\x62" in data[:4096] or not data.lstrip().startswith(b"$"):
        log, _ = parse_ubx(data)
        if log.fixes or log.cn0:
            return log, False
    return parse_nmea(data.decode("ascii", errors="ignore"))


# --------------------------------------------------------------------------- truth

def load_truth(prefix):
    rx = []
    with open(prefix + "_rx.csv") as f:
        for r in csv.DictReader(f):
            rx.append((float(r["gps_sow"]), float(r["lat"]), float(r["lon"]), float(r["height"]),
                       (float(r["vx"]), float(r["vy"]), float(r["vz"]))))
    obs = {}
    try:
        with open(prefix + "_obs.csv") as f:
            for r in csv.DictReader(f):
                obs.setdefault(int(r["prn"]), []).append((float(r["gps_sow"]), float(r["cn0"])))
    except FileNotFoundError:
        pass
    return rx, obs


def interp(rows, t, modulo_day):
    """Linear interpolation of truth rows at GPS sow `t` (or seconds of day)."""
    key = (lambda r: r[0] % 86400.0) if modulo_day else (lambda r: r[0])
    times = [key(r) for r in rows]
    i = bisect.bisect_left(times, t)
    if i <= 0 or i >= len(rows):
        if 0 <= i < len(rows) and abs(times[i] - t) < 1e-6:
            return rows[i]
        return None
    a, b = rows[i - 1], rows[i]
    w = (t - times[i - 1]) / (times[i] - times[i - 1])
    lin = lambda x, y: x + w * (y - x)
    return (t, lin(a[1], b[1]), lin(a[2], b[2]), lin(a[3], b[3]),
            tuple(lin(a[4][k], b[4][k]) for k in range(3)))


def ecef_vel_to_ned(lat, lon, v):
    sl, cl = math.sin(math.radians(lat)), math.cos(math.radians(lat))
    so, co = math.sin(math.radians(lon)), math.cos(math.radians(lon))
    n = -sl * co * v[0] - sl * so * v[1] + cl * v[2]
    e = -so * v[0] + co * v[1]
    d = -(cl * co * v[0] + cl * so * v[1] + sl * v[2])
    return n, e, d


def ned_error(lat0, lon0, lat, lon, dh):
    sl = math.sin(math.radians(lat0))
    rn = WGS84_A / math.sqrt(1 - WGS84_E2 * sl * sl)
    rm = rn * (1 - WGS84_E2) / (1 - WGS84_E2 * sl * sl)
    return (math.radians(lat - lat0) * rm,
            math.radians(lon - lon0) * rn * math.cos(math.radians(lat0)), dh)


# --------------------------------------------------------------------------- scoring

def score(log, modulo_day, rx_truth, obs_truth):
    rows = []
    for fx in log.fixes:
        ref = interp(rx_truth, fx.gps_sow, modulo_day)
        if ref is None:
            continue
        n, e, u = ned_error(ref[1], ref[2], fx.lat, fx.lon, fx.height - ref[3])
        row = {"gps_sow": fx.gps_sow, "north": n, "east": e, "up": u, "num_sv": fx.num_sv}
        if fx.vel_ned:
            tn, te, td = ecef_vel_to_ned(ref[1], ref[2], ref[4])
            row["vel_err"] = math.sqrt((fx.vel_ned[0] - tn) ** 2 + (fx.vel_ned[1] - te) ** 2 +
                                       (fx.vel_ned[2] - td) ** 2)
        rows.append(row)

    cn0_diffs = {}
    for (t, prn), cno in log.cn0.items():
        series = obs_truth.get(prn)
        if not series:
            continue
        times = [s[0] for s in series]
        i = bisect.bisect_left(times, t)
        if 0 <= i < len(series) and abs(times[i] - t) < 0.2:
            cn0_diffs.setdefault(prn, []).append(cno - series[i][1])
    return rows, cn0_diffs


def stats(rows, rx_truth, modulo_day):
    n = len(rows)
    mean = lambda k: sum(r[k] for r in rows) / n
    mn, me, mu = mean("north"), mean("east"), mean("up")
    h = sorted(math.hypot(r["north"], r["east"]) for r in rows)
    out = {
        "fixes": n,
        "mean_n": mn, "mean_e": me, "mean_u": mu,
        "mean_h": math.hypot(mn, me),
        "rms_h": math.sqrt(sum(x * x for x in h) / n),
        "rms_v": math.sqrt(sum(r["up"] ** 2 for r in rows) / n),
        "p95_h": h[min(n - 1, int(math.ceil(0.95 * n)) - 1)],
    }
    start = rx_truth[0][0] % 86400.0 if modulo_day else rx_truth[0][0]
    out["ttff"] = rows[0]["gps_sow"] - start
    vel = [r["vel_err"] for r in rows if "vel_err" in r]
    if vel:
        out["rms_vel"] = math.sqrt(sum(v * v for v in vel) / len(vel))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--truth", required=True, help="prefix given to homesim-gen --truth")
    ap.add_argument("--log", required=True, help="receiver log (UBX binary or NMEA text)")
    ap.add_argument("--csv", help="write per-fix errors to this CSV")
    ap.add_argument("--max-mean-h", type=float, default=10.0)
    ap.add_argument("--max-rms-h", type=float, default=15.0)
    ap.add_argument("--max-mean-v", type=float, default=15.0)
    a = ap.parse_args(argv)

    log, modulo_day = load_log(a.log)
    rx_truth, obs_truth = load_truth(a.truth)
    rows, cn0_diffs = score(log, modulo_day, rx_truth, obs_truth)
    if not rows:
        print(f"FAIL: no fixes in {a.log} overlap the truth time span")
        return 1
    s = stats(rows, rx_truth, modulo_day)
    print(f"{s['fixes']} fixes, first fix {s['ttff']:.1f} s after scenario start")
    print(f"Mean error: north {s['mean_n']:+.2f} m, east {s['mean_e']:+.2f} m, up {s['mean_u']:+.2f} m")
    print(f"Horizontal: mean {s['mean_h']:.2f} m, RMS {s['rms_h']:.2f} m, 95% {s['p95_h']:.2f} m; "
          f"vertical RMS {s['rms_v']:.2f} m")
    if "rms_vel" in s:
        print(f"Velocity RMS error {s['rms_vel']:.3f} m/s")
    if cn0_diffs:
        print("C/N0 reported minus simulated (dB):")
        for prn in sorted(cn0_diffs):
            d = cn0_diffs[prn]
            print(f"  PRN {prn:2d}: {sum(d) / len(d):+5.1f}  ({len(d)} samples)")
        allv = [x for d in cn0_diffs.values() for x in d]
        print(f"  overall {sum(allv) / len(allv):+.1f} dB: adjust --rx-power or --pluto-fs-dbm by this")
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["gps_sow", "north", "east", "up", "num_sv", "vel_err"])
            w.writeheader()
            for r in rows:
                w.writerow(r)
    if s["mean_h"] > a.max_mean_h or s["rms_h"] > a.max_rms_h or abs(s["mean_u"]) > a.max_mean_v:
        print("FAIL: error above threshold")
        return 1
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
