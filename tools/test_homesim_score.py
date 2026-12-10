"""Unit tests for homesim_score.py (run: python3 -m unittest discover tools)."""
import math
import os
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(__file__))
import homesim_score as hs  # noqa: E402

LAT0, LON0, H0 = 37.4275, -122.1697, 30.0
SOW0 = 559800.0


def ubx(cls, mid, payload):
    body = bytes([cls, mid]) + struct.pack("<H", len(payload)) + payload
    a = b = 0
    for x in body:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return b"\xb5\x62" + body + bytes([a, b])


def nav_pvt(sow, lat, lon, h, vel=(0, 0, 0), fix_type=3):
    p = bytearray(92)
    struct.pack_into("<I", p, 0, int(round(sow * 1000)))
    struct.pack_into("<BBBB", p, 20, fix_type, 0x01, 0, 9)
    struct.pack_into("<iii", p, 24, int(round(lon * 1e7)), int(round(lat * 1e7)), int(round(h * 1000)))
    struct.pack_into("<iii", p, 48, *(int(round(v * 1000)) for v in vel))
    return ubx(0x01, 0x07, bytes(p))


def nav_sat(sow, sats):
    p = bytearray(8 + 12 * len(sats))
    struct.pack_into("<IBB", p, 0, int(round(sow * 1000)), 1, len(sats))
    for k, (prn, cno) in enumerate(sats):
        struct.pack_into("<BBB", p, 8 + 12 * k, 0, prn, cno)
    return ubx(0x01, 0x35, bytes(p))


def nmea_gga(sow, lat, lon, h):
    sod = (sow - 18) % 86400
    hh, mm, ss = int(sod // 3600), int(sod % 3600 // 60), sod % 60
    lat_s = "%02d%09.6f" % (int(lat), (lat - int(lat)) * 60)
    lon_a = abs(lon)
    lon_s = "%03d%09.6f" % (int(lon_a), (lon_a - int(lon_a)) * 60)
    body = "GPGGA,%02d%02d%05.2f,%s,N,%s,W,1,08,1.0,%.3f,M,0.0,M,," % (hh, mm, ss, lat_s, lon_s, h)
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return "$%s*%02X" % (body, cs)


class ScoreTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.prefix = os.path.join(self.dir, "t")
        with open(self.prefix + "_rx.csv", "w") as f:
            f.write("rx_time,gps_week,gps_sow,x,y,z,vx,vy,vz,lat,lon,height,clock_bias\n")
            for k in range(0, 601):
                t = k * 0.1
                f.write("%.3f,2190,%.3f,0,0,0,0,0,0,%.9f,%.9f,%.3f,0\n" % (t, SOW0 + t, LAT0, LON0, H0))
        with open(self.prefix + "_obs.csv", "w") as f:
            f.write("rx_time,gps_week,gps_sow,prn,iode,az,el,range,pseudorange,carrier_range,doppler,"
                    "cn0,sat_clock_bias,iono,tropo\n")
            for k in range(0, 61):
                f.write("%d,2190,%.3f,10,1,0,60,0,0,0,0,44.0,0,0,0\n" % (k, SOW0 + k))
        self.dlat = 5.0 / 111000.0  # ~5 m north

    def test_ubx_position_error_and_cn0(self):
        path = os.path.join(self.dir, "rx.ubx")
        with open(path, "wb") as f:
            f.write(b"garbage")
            for k in range(30, 60):
                f.write(nav_pvt(SOW0 + k, LAT0 + self.dlat, LON0, H0 + 2.0))
                f.write(nav_sat(SOW0 + k, [(10, 41)]))
            f.write(nav_pvt(SOW0 + 59.5, LAT0, LON0, H0, fix_type=0))  # no fix: ignored
        log, modulo = hs.load_log(path)
        self.assertFalse(modulo)
        self.assertEqual(len(log.fixes), 30)
        rx, obs = hs.load_truth(self.prefix)
        rows, cn0 = hs.score(log, modulo, rx, obs)
        s = hs.stats(rows, rx, modulo)
        self.assertAlmostEqual(s["mean_n"], math.radians(self.dlat) * 6385800, delta=0.05)
        self.assertAlmostEqual(s["mean_u"], 2.0, delta=0.01)
        self.assertAlmostEqual(s["ttff"], 30.0, delta=1e-6)
        self.assertAlmostEqual(sum(cn0[10]) / len(cn0[10]), -3.0)

    def test_nmea_alignment(self):
        path = os.path.join(self.dir, "rx.nmea")
        with open(path, "w") as f:
            for k in range(10, 20):
                f.write(nmea_gga(SOW0 + k, LAT0, LON0 - 1e-4, H0) + "\r\n")
            f.write("$GPGGA,bad*00\r\n")
        log, modulo = hs.load_log(path)
        self.assertTrue(modulo)
        rx, obs = hs.load_truth(self.prefix)
        rows, _ = hs.score(log, modulo, rx, obs)
        self.assertEqual(len(rows), 10)
        s = hs.stats(rows, rx, modulo)
        expect_e = -math.radians(1e-4) * 6386000 * math.cos(math.radians(LAT0))
        self.assertAlmostEqual(s["mean_e"], expect_e, delta=0.2)
        self.assertAlmostEqual(s["ttff"], 10.0, delta=0.01)

    def test_main_exit_codes(self):
        path = os.path.join(self.dir, "rx.ubx")
        with open(path, "wb") as f:
            for k in range(5, 10):
                f.write(nav_pvt(SOW0 + k, LAT0, LON0, H0))
        self.assertEqual(hs.main(["--truth", self.prefix, "--log", path]), 0)
        with open(path, "wb") as f:
            for k in range(5, 10):
                f.write(nav_pvt(SOW0 + k, LAT0 + 100 * self.dlat, LON0, H0))
        self.assertEqual(hs.main(["--truth", self.prefix, "--log", path]), 1)


if __name__ == "__main__":
    unittest.main()
