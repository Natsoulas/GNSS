#include "homesim/atmosphere.hpp"

#include <algorithm>
#include <cmath>

#include "homesim/constants.hpp"

namespace homesim {

double klobuchar_delay_m(const IonoUtc& iono, const Llh& user, const AzEl& azel, double gps_sow) {
  if (!iono.valid_iono) return 0.0;
  // All angles in semicircles per the ICD.
  const double el = azel.el / kGpsPi;
  const double lat = user.lat / kGpsPi;
  const double lon = user.lon / kGpsPi;

  const double psi = 0.0137 / (el + 0.11) - 0.022;
  double phi_i = lat + psi * std::cos(azel.az);
  phi_i = std::clamp(phi_i, -0.416, 0.416);
  const double lam_i = lon + psi * std::sin(azel.az) / std::cos(phi_i * kGpsPi);
  const double phi_m = phi_i + 0.064 * std::cos((lam_i - 1.617) * kGpsPi);

  double t = 4.32e4 * lam_i + gps_sow;
  t = std::fmod(t, 86400.0);
  if (t < 0) t += 86400.0;

  const double f = 1.0 + 16.0 * std::pow(0.53 - el, 3);
  double amp = 0, per = 0, pm = 1;
  for (int n = 0; n < 4; ++n) {
    amp += iono.alpha[n] * pm;
    per += iono.beta[n] * pm;
    pm *= phi_m;
  }
  amp = std::max(amp, 0.0);
  per = std::max(per, 72000.0);
  const double x = 2.0 * kGpsPi * (t - 50400.0) / per;
  double delay = 5e-9;
  if (std::fabs(x) < 1.57) delay += amp * (1.0 - x * x / 2.0 + x * x * x * x / 24.0);
  return f * delay * kSpeedOfLight;
}

double troposphere_delay_m(const Llh& user, const AzEl& azel) {
  if (azel.el <= 0) return 0.0;
  // Standard atmosphere at the user's height.
  const double h = std::max(user.height, 0.0);
  const double pressure = 1013.25 * std::pow(1.0 - 2.2557e-5 * h, 5.2568);  // hPa
  const double temp = 288.15 - 6.5e-3 * h;                                    // K
  const double humidity = 0.5;
  const double e = 6.108 * humidity * std::exp((17.15 * temp - 4684.0) / (temp - 38.45));
  const double z = kGpsPi / 2.0 - azel.el;
  const double zenith_delay = 0.002277 * (pressure + (1255.0 / temp + 0.05) * e);
  return zenith_delay / std::cos(std::min(z, 1.5));
}

}  // namespace homesim
