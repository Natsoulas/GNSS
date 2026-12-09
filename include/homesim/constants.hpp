#pragma once

namespace homesim {

// Physical and GPS interface constants (IS-GPS-200 values where specified).
constexpr double kSpeedOfLight = 299792458.0;           // m/s
constexpr double kGpsPi = 3.1415926535898;              // pi as defined by IS-GPS-200
constexpr double kMuEarth = 3.986005e14;                // m^3/s^2, WGS-84 per IS-GPS-200
constexpr double kOmegaEarth = 7.2921151467e-5;         // rad/s
constexpr double kRelativisticF = -4.442807633e-10;     // s/m^0.5

constexpr double kL1Freq = 1575.42e6;                   // Hz
constexpr double kL1Wavelength = kSpeedOfLight / kL1Freq;
constexpr double kCaChipRate = 1.023e6;                 // chips/s
constexpr int kCaCodeLength = 1023;                     // chips
constexpr double kCaCodePeriod = 1e-3;                  // s

constexpr double kSecondsPerWeek = 604800.0;
constexpr double kHalfWeek = 302400.0;

// WGS-84 ellipsoid
constexpr double kWgs84A = 6378137.0;
constexpr double kWgs84F = 1.0 / 298.257223563;
constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

constexpr int kMaxGpsPrn = 32;

}  // namespace homesim
