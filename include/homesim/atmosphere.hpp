#pragma once

#include "homesim/coords.hpp"
#include "homesim/ephemeris.hpp"

namespace homesim {

// Klobuchar single-frequency ionospheric delay on L1, in meters (IS-GPS-200 20.3.3.5.2.5).
double klobuchar_delay_m(const IonoUtc& iono, const Llh& user, const AzEl& azel, double gps_sow);

// Simple tropospheric delay model, in meters (standard atmosphere, Saastamoinen zenith
// delay with a 1/sin(el) style mapping). Adequate for receiver-level simulation.
double troposphere_delay_m(const Llh& user, const AzEl& azel);

}  // namespace homesim
