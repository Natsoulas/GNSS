#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <random>
#include <vector>

#include "homesim/ca_code.hpp"
#include "homesim/coords.hpp"
#include "homesim/ephemeris.hpp"
#include "homesim/nav_message.hpp"

namespace homesim {

struct ScenarioConfig {
  GpsTime start;
  Llh receiver;                 // static receiver position
  double sample_rate = 2.6e6;   // complex samples/s
  double duration = 60.0;       // s
  double elevation_mask_deg = 5.0;
  double cn0_zenith_dbhz = 47.0;  // C/N0 at 90 deg elevation
  double cn0_horizon_dbhz = 39.0; // C/N0 at 0 deg elevation (linear in elevation between)
  bool iono = true;
  bool tropo = true;
  bool noise = true;
  double noise_sigma = 1.0;     // per I/Q component, in output-scale units before quantization
  uint64_t seed = 1;
  std::vector<int> only_prns;   // if non-empty, simulate only these PRNs
  int max_channels = 12;
};

// Per-satellite geometry and observables at one instant (the "truth").
struct Observation {
  int prn = 0;
  double az_deg = 0, el_deg = 0;
  double geometric_range = 0;  // m, Sagnac-corrected
  double pseudorange = 0;      // m, code (includes sat clock, iono, tropo)
  double carrier_range = 0;    // m, carrier (iono advance)
  double sat_clock_bias = 0;   // s
  double iono_m = 0, tropo_m = 0;
};

// Computes the observation of `eph` for a receiver at `rx` (ECEF) at receive time `t_rx`.
Observation observe(const Ephemeris& eph, const IonoUtc& iono, const Llh& rx_llh, const Vec3& rx,
                    const GpsTime& t_rx, bool use_iono, bool use_tropo);

// Generates complex baseband samples of the L1 C/A signals in view, centered on L1.
class Synthesizer {
 public:
  Synthesizer(const ScenarioConfig& cfg, const NavData& nav);

  // Satellites selected at the scenario start (for logging).
  struct ChannelInfo {
    int prn;
    Observation obs;
    double doppler_hz;
    double cn0_dbhz;
  };
  const std::vector<ChannelInfo>& channels() const { return info_; }

  // Fills `iq` (interleaved I,Q floats) with the next `n` samples. Returns samples written.
  size_t generate(float* iq, size_t n);

  uint64_t samples_generated() const { return sample_index_; }
  uint64_t total_samples() const { return total_samples_; }

 private:
  struct Channel {
    int prn;
    const Ephemeris* eph;
    std::unique_ptr<NavMessageEncoder> nav;
    std::array<int8_t, 1023> code;  // +/-1
    double amplitude;
    // Cached subframe bits (as +/-1) and the subframe index they belong to.
    long long subframe_index = -1;
    std::array<int8_t, 300> bits{};
    // Per-block state.
    long long ms_count = 0;   // integer ms of satellite time (sow * 1000, may exceed a week)
    double code_phase = 0;    // chips within the current ms [0, 1023)
    double code_step = 0;     // chips per sample
    double carr_phase = 0;    // cycles [0, 1)
    double carr_step = 0;     // cycles per sample
    int week0 = 0;            // week that ms_count is relative to
  };

  void start_block();
  void load_subframe(Channel& ch, long long subframe_index);

  ScenarioConfig cfg_;
  const NavData& nav_;
  Vec3 rx_ecef_;
  std::vector<Channel> ch_;
  std::vector<ChannelInfo> info_;
  uint64_t sample_index_ = 0;
  uint64_t total_samples_ = 0;
  uint64_t block_end_ = 0;
  uint64_t block_len_ = 0;
  std::mt19937_64 rng_;
  std::normal_distribution<float> gauss_{0.0f, 1.0f};
  std::vector<float> sin_lut_;
};

}  // namespace homesim
