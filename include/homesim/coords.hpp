#pragma once

#include <array>
#include <cmath>

namespace homesim {

using Vec3 = std::array<double, 3>;

inline Vec3 operator-(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline Vec3 operator+(const Vec3& a, const Vec3& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
inline Vec3 operator*(double s, const Vec3& a) { return {s * a[0], s * a[1], s * a[2]}; }
inline double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }

// Geodetic position: latitude and longitude in radians, height above the ellipsoid in meters.
struct Llh {
  double lat = 0.0;
  double lon = 0.0;
  double height = 0.0;
};

Vec3 llh_to_ecef(const Llh& llh);
Llh ecef_to_llh(const Vec3& ecef);

// Azimuth (rad, clockwise from north) and elevation (rad) of `target` seen from `observer`.
struct AzEl {
  double az = 0.0;
  double el = 0.0;
};
AzEl azimuth_elevation(const Llh& observer_llh, const Vec3& observer_ecef, const Vec3& target);

}  // namespace homesim
