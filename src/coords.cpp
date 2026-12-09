#include "homesim/coords.hpp"

#include "homesim/constants.hpp"

namespace homesim {

Vec3 llh_to_ecef(const Llh& llh) {
  const double sl = std::sin(llh.lat), cl = std::cos(llh.lat);
  const double n = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sl * sl);
  return {(n + llh.height) * cl * std::cos(llh.lon), (n + llh.height) * cl * std::sin(llh.lon),
          (n * (1.0 - kWgs84E2) + llh.height) * sl};
}

Llh ecef_to_llh(const Vec3& p) {
  Llh out;
  const double rho = std::hypot(p[0], p[1]);
  out.lon = std::atan2(p[1], p[0]);
  double lat = std::atan2(p[2], rho * (1.0 - kWgs84E2));
  double h = 0.0;
  for (int i = 0; i < 10; ++i) {
    const double sl = std::sin(lat);
    const double n = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sl * sl);
    h = rho / std::cos(lat) - n;
    lat = std::atan2(p[2], rho * (1.0 - kWgs84E2 * n / (n + h)));
  }
  out.lat = lat;
  out.height = h;
  return out;
}

AzEl azimuth_elevation(const Llh& o, const Vec3& observer, const Vec3& target) {
  const Vec3 d = target - observer;
  const double sl = std::sin(o.lat), cl = std::cos(o.lat);
  const double so = std::sin(o.lon), co = std::cos(o.lon);
  const double e = -so * d[0] + co * d[1];
  const double n = -sl * co * d[0] - sl * so * d[1] + cl * d[2];
  const double u = cl * co * d[0] + cl * so * d[1] + sl * d[2];
  AzEl ae;
  ae.az = std::atan2(e, n);
  if (ae.az < 0) ae.az += 2.0 * 3.14159265358979323846;
  ae.el = std::atan2(u, std::hypot(e, n));
  return ae;
}

}  // namespace homesim
