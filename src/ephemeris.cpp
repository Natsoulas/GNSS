#include "homesim/ephemeris.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>

#include "homesim/constants.hpp"

namespace homesim {

namespace {

// Parses a Fortran-style float (D or E exponent) from a fixed-width field.
double field(const std::string& line, size_t pos, size_t len) {
  if (pos >= line.size()) return 0.0;
  std::string s = line.substr(pos, len);
  std::replace(s.begin(), s.end(), 'D', 'E');
  std::replace(s.begin(), s.end(), 'd', 'E');
  return std::strtod(s.c_str(), nullptr);
}

int ifield(const std::string& line, size_t pos, size_t len) {
  if (pos >= line.size()) return 0;
  return std::atoi(line.substr(pos, len).c_str());
}

void parse_orbit_line(const std::string& line, size_t start, double* v) {
  for (int i = 0; i < 4; ++i) v[i] = field(line, start + 19 * i, 19);
}

}  // namespace

bool read_rinex_nav(const std::string& path, NavData* out, std::string* error) {
  std::ifstream in(path);
  if (!in) {
    if (error) *error = "cannot open " + path;
    return false;
  }
  std::string line;
  double version = 2.0;
  bool header_done = false;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const std::string label = line.size() > 60 ? line.substr(60) : "";
    if (label.rfind("RINEX VERSION / TYPE", 0) == 0) {
      version = field(line, 0, 9);
    } else if (label.rfind("ION ALPHA", 0) == 0) {
      for (int i = 0; i < 4; ++i) out->iono_utc.alpha[i] = field(line, 2 + 12 * i, 12);
      out->iono_utc.valid_iono = true;
    } else if (label.rfind("ION BETA", 0) == 0) {
      for (int i = 0; i < 4; ++i) out->iono_utc.beta[i] = field(line, 2 + 12 * i, 12);
    } else if (label.rfind("DELTA-UTC", 0) == 0) {
      out->iono_utc.a0 = field(line, 3, 19);
      out->iono_utc.a1 = field(line, 22, 19);
      out->iono_utc.tot = ifield(line, 41, 9);
      out->iono_utc.wnt = ifield(line, 50, 9);
      out->iono_utc.valid_utc = true;
    } else if (label.rfind("IONOSPHERIC CORR", 0) == 0) {
      const std::string kind = line.substr(0, 4);
      double* dst = kind == "GPSA" ? out->iono_utc.alpha : kind == "GPSB" ? out->iono_utc.beta : nullptr;
      if (dst) {
        for (int i = 0; i < 4; ++i) dst[i] = field(line, 5 + 12 * i, 12);
        out->iono_utc.valid_iono = true;
      }
    } else if (label.rfind("TIME SYSTEM CORR", 0) == 0 && line.rfind("GPUT", 0) == 0) {
      out->iono_utc.a0 = field(line, 5, 17);
      out->iono_utc.a1 = field(line, 22, 16);
      out->iono_utc.tot = ifield(line, 38, 7);
      out->iono_utc.wnt = ifield(line, 45, 5);
      out->iono_utc.valid_utc = true;
    } else if (label.rfind("LEAP SECONDS", 0) == 0) {
      out->iono_utc.leap_seconds = ifield(line, 0, 6);
    } else if (label.rfind("END OF HEADER", 0) == 0) {
      header_done = true;
      break;
    }
  }
  if (!header_done) {
    if (error) *error = "no END OF HEADER in " + path;
    return false;
  }

  const bool v3 = version >= 3.0;
  const size_t data_start = v3 ? 4 : 3;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.size() < 22) continue;
    if (v3 && line[0] != 'G') {
      // Skip non-GPS records: their line count depends on the system, so skip
      // continuation lines (which begin with spaces) until the next record.
      continue;
    }
    Ephemeris e;
    int y, mo, d, h, mi;
    double sec;
    if (v3) {
      e.prn = ifield(line, 1, 2);
      y = ifield(line, 4, 4);
      mo = ifield(line, 9, 2);
      d = ifield(line, 12, 2);
      h = ifield(line, 15, 2);
      mi = ifield(line, 18, 2);
      sec = field(line, 21, 2);
    } else {
      e.prn = ifield(line, 0, 2);
      y = ifield(line, 3, 2);
      y += y < 80 ? 2000 : 1900;
      mo = ifield(line, 6, 2);
      d = ifield(line, 9, 2);
      h = ifield(line, 12, 2);
      mi = ifield(line, 15, 2);
      sec = field(line, 17, 5);
    }
    if (e.prn < 1 || e.prn > kMaxGpsPrn) continue;
    e.toc = gps_time_from_calendar(y, mo, d, h, mi, sec);
    const size_t clk = v3 ? 23 : 22;
    e.af0 = field(line, clk, 19);
    e.af1 = field(line, clk + 19, 19);
    e.af2 = field(line, clk + 38, 19);

    double v[7][4];
    bool ok = true;
    for (int i = 0; i < 7; ++i) {
      if (!std::getline(in, line)) {
        ok = false;
        break;
      }
      if (!line.empty() && line.back() == '\r') line.pop_back();
      parse_orbit_line(line, data_start, v[i]);
    }
    if (!ok) break;
    e.iode = v[0][0]; e.crs = v[0][1]; e.delta_n = v[0][2]; e.m0 = v[0][3];
    e.cuc = v[1][0]; e.ecc = v[1][1]; e.cus = v[1][2]; e.sqrt_a = v[1][3];
    e.toe.sow = v[2][0]; e.cic = v[2][1]; e.omega0 = v[2][2]; e.cis = v[2][3];
    e.i0 = v[3][0]; e.crc = v[3][1]; e.omega = v[3][2]; e.omega_dot = v[3][3];
    e.idot = v[4][0]; e.codes_on_l2 = v[4][1]; e.toe.week = static_cast<int>(v[4][2]);
    e.l2p_flag = v[4][3];
    e.sv_accuracy = v[5][0]; e.health = v[5][1]; e.tgd = v[5][2]; e.iodc = v[5][3];
    e.fit_interval = v[6][1];
    out->ephemerides.push_back(e);
  }
  if (out->ephemerides.empty()) {
    if (error) *error = "no GPS ephemerides in " + path;
    return false;
  }
  return true;
}

const Ephemeris* select_ephemeris(const NavData& nav, int prn, const GpsTime& t, double max_age) {
  const Ephemeris* best = nullptr;
  double best_dt = max_age;
  for (const auto& e : nav.ephemerides) {
    if (e.prn != prn || e.health != 0) continue;
    const double dt = std::fabs(t - e.toe);
    if (dt <= best_dt) {
      best_dt = dt;
      best = &e;
    }
  }
  return best;
}

namespace {

void kepler_position(const Ephemeris& eph, const GpsTime& t, Vec3* pos, double* ecc_anomaly) {
  const double a = eph.sqrt_a * eph.sqrt_a;
  const double n0 = std::sqrt(kMuEarth / (a * a * a));
  const double tk = wrap_half_week(t - eph.toe);
  const double n = n0 + eph.delta_n;
  const double m = eph.m0 + n * tk;

  double e_anom = m;
  for (int i = 0; i < 30; ++i) {
    const double next = e_anom - (e_anom - eph.ecc * std::sin(e_anom) - m) /
                                     (1.0 - eph.ecc * std::cos(e_anom));
    if (std::fabs(next - e_anom) < 1e-14) {
      e_anom = next;
      break;
    }
    e_anom = next;
  }
  const double sin_e = std::sin(e_anom), cos_e = std::cos(e_anom);
  const double nu = std::atan2(std::sqrt(1.0 - eph.ecc * eph.ecc) * sin_e, cos_e - eph.ecc);
  const double phi = nu + eph.omega;
  const double s2 = std::sin(2.0 * phi), c2 = std::cos(2.0 * phi);
  const double u = phi + eph.cus * s2 + eph.cuc * c2;
  const double r = a * (1.0 - eph.ecc * cos_e) + eph.crs * s2 + eph.crc * c2;
  const double inc = eph.i0 + eph.cis * s2 + eph.cic * c2 + eph.idot * tk;
  const double xp = r * std::cos(u), yp = r * std::sin(u);
  const double om = eph.omega0 + (eph.omega_dot - kOmegaEarth) * tk - kOmegaEarth * eph.toe.sow;
  const double so = std::sin(om), co = std::cos(om), ci = std::cos(inc), si = std::sin(inc);
  *pos = {xp * co - yp * ci * so, xp * so + yp * ci * co, yp * si};
  *ecc_anomaly = e_anom;
}

double clock_bias(const Ephemeris& eph, const GpsTime& t, double ecc_anomaly) {
  const double dt = wrap_half_week(t - eph.toc);
  const double rel = kRelativisticF * eph.ecc * eph.sqrt_a * std::sin(ecc_anomaly);
  return eph.af0 + eph.af1 * dt + eph.af2 * dt * dt + rel - eph.tgd;
}

}  // namespace

SatState satellite_state(const Ephemeris& eph, const GpsTime& t) {
  SatState s;
  double e0, ep, em;
  kepler_position(eph, t, &s.pos, &e0);
  s.clock_bias = clock_bias(eph, t, e0);

  // Central differences for velocity and clock drift; adequate at the 1e-6 m/s level.
  const double h = 0.5;
  Vec3 pp, pm;
  kepler_position(eph, t + h, &pp, &ep);
  kepler_position(eph, t + (-h), &pm, &em);
  s.vel = (1.0 / (2.0 * h)) * (pp - pm);
  s.clock_drift = (clock_bias(eph, t + h, ep) - clock_bias(eph, t + (-h), em)) / (2.0 * h);
  return s;
}

}  // namespace homesim
