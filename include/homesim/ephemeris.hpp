#pragma once

#include <string>
#include <vector>

#include "homesim/coords.hpp"
#include "homesim/gps_time.hpp"

namespace homesim {

// GPS LNAV broadcast ephemeris, in SI units with angles in radians (as in RINEX).
struct Ephemeris {
  int prn = 0;
  GpsTime toc;          // clock reference time
  double af0 = 0, af1 = 0, af2 = 0;
  double iode = 0, crs = 0, delta_n = 0, m0 = 0;
  double cuc = 0, ecc = 0, cus = 0, sqrt_a = 0;
  GpsTime toe;          // ephemeris reference time
  double cic = 0, omega0 = 0, cis = 0;
  double i0 = 0, crc = 0, omega = 0, omega_dot = 0;
  double idot = 0, codes_on_l2 = 0, l2p_flag = 0;
  double sv_accuracy = 0, health = 0, tgd = 0, iodc = 0;
  double fit_interval = 0;
};

// Klobuchar ionosphere coefficients and UTC parameters from the RINEX header.
struct IonoUtc {
  bool valid_iono = false;
  double alpha[4] = {0, 0, 0, 0};
  double beta[4] = {0, 0, 0, 0};
  bool valid_utc = false;
  double a0 = 0, a1 = 0;
  int tot = 0, wnt = 0;
  int leap_seconds = 18;
};

struct NavData {
  std::vector<Ephemeris> ephemerides;
  IonoUtc iono_utc;
};

// Parses a RINEX 2.x or 3.x navigation file (GPS records only).
bool read_rinex_nav(const std::string& path, NavData* out, std::string* error);

// Picks the healthy ephemeris for `prn` with toe closest to `t` within `max_age` seconds.
const Ephemeris* select_ephemeris(const NavData& nav, int prn, const GpsTime& t,
                                  double max_age = 7200.0);

struct SatState {
  Vec3 pos{};        // ECEF at transmit time, m
  Vec3 vel{};        // ECEF velocity, m/s
  double clock_bias = 0.0;   // s, including relativistic term and minus TGD (L1 C/A user)
  double clock_drift = 0.0;  // s/s
};

// Satellite position/velocity/clock at GPS time `t` (IS-GPS-200 Table 20-IV).
SatState satellite_state(const Ephemeris& eph, const GpsTime& t);

}  // namespace homesim
