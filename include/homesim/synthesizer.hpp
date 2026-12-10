#pragma once

#include <cstdint>
#include <functional>
#include <mutex>
#include <memory>
#include <vector>

#include "homesim/ca_code.hpp"
#include "homesim/commands.hpp"
#include "homesim/constants.hpp"
#include "homesim/coords.hpp"
#include "homesim/ephemeris.hpp"
#include "homesim/nav_message.hpp"
#include "homesim/trajectory.hpp"

namespace homesim {

struct ScenarioConfig {
  GpsTime start;                                // GPS time at receiver-clock time 0
  std::shared_ptr<const Trajectory> trajectory; // receiver antenna motion
  double rx_clock_bias = 0.0;                   // s, receiver clock minus GPS time at start
  double rx_clock_drift = 0.0;                  // s/s (1e-6 = 1 ppm fast)
  double sample_rate = 2.6e6;                   // complex samples/s
  double duration = 60.0;                       // s of receiver time
  double elevation_mask_deg = 5.0;
  double cn0_zenith_dbhz = 47.0;                // C/N0 at 90 deg elevation
  double cn0_horizon_dbhz = 39.0;               // C/N0 at 0 deg (linear in elevation between)
  bool iono = true;
  bool tropo = true;
  bool noise = true;
  double noise_sigma = 1.0;                     // per I/Q component, output units
  uint64_t seed = 1;
  std::vector<int> only_prns;                   // if non-empty, simulate only these PRNs
  int max_channels = 12;
  double channel_update_interval = 1.0;         // s between visibility/power updates
  int threads = 1;                              // worker threads for signal rendering
};

// Per-satellite geometry and observables at one instant (the "truth").
struct Observation {
  int prn = 0;
  double az_deg = 0, el_deg = 0;
  double geometric_range = 0;  // m, Sagnac-corrected
  double pseudorange = 0;      // m, code (sat clock, iono, tropo; receiver clock added by caller)
  double carrier_range = 0;    // m, carrier (iono advance)
  double sat_clock_bias = 0;   // s
  double iono_m = 0, tropo_m = 0;
};

// Computes the observation of `eph` for a receiver at `rx` (ECEF) at true GPS time `t_rx`.
Observation observe(const Ephemeris& eph, const IonoUtc& iono, const Vec3& rx,
                    const GpsTime& t_rx, bool use_iono, bool use_tropo);

// Truth record emitted by the synthesizer (see Synthesizer::set_truth_callback).
struct TruthEpoch {
  double rx_time = 0;          // receiver-clock seconds since start
  GpsTime gps_time;            // true GPS time
  Vec3 rx_pos{}, rx_vel{};     // ECEF
  double rx_clock_bias = 0;    // s
  struct Sat {
    int prn;
    Observation obs;           // pseudorange/carrier_range include the receiver clock term
    double doppler_hz;
    double cn0_dbhz;
    int iode;
  };
  std::vector<Sat> sats;
};

// Generates complex baseband samples of the L1 C/A signals in view, centered on L1.
class Synthesizer {
 public:
  Synthesizer(const ScenarioConfig& cfg, const NavData& nav);

  // Satellites currently being simulated, with their state at the last update. Only call
  // from the thread that runs generate(); other threads should use snapshot().
  const TruthEpoch& current() const { return current_; }
  TruthEpoch snapshot() const;

  // Thread-safe: queues a command to apply at the next 10 ms block boundary.
  void submit(const Command& cmd);
  // Queues a command to apply once receiver time reaches `rx_time` (call before generating).
  void schedule(double rx_time, const Command& cmd);

  // Called at each block start whose receiver time crosses a multiple of `interval` seconds.
  void set_truth_callback(double interval, std::function<void(const TruthEpoch&)> cb);

  // Fills `iq` (interleaved I,Q floats) with the next `n` samples. Returns samples written.
  size_t generate(float* iq, size_t n);

  uint64_t samples_generated() const { return sample_index_; }
  uint64_t total_samples() const { return total_samples_; }

 private:
  // One propagation path of a satellite signal: the direct path, or an echo.
  struct Path {
    double extra_m = 0;       // extra range vs. the direct path
    double rel_amp = 1;       // amplitude relative to the direct path
    double fading_hz = 0;     // extra carrier frequency (relative motion of the reflector)
    long long subframe_index = -1;
    std::array<int8_t, 300> bits{};
    long long ms_count = 0;   // integer ms of satellite time relative to week0
    double code_phase = 0;    // chips within the current ms [0, 1023)
    double code_step = 0;     // chips per sample
    double carr_phase = 0;    // cycles [0, 1)
    double carr_step = 0;     // cycles per sample
  };
  struct Channel {
    int prn;
    const Ephemeris* eph;
    std::unique_ptr<NavMessageEncoder> nav;
    std::array<int8_t, 1023> code;  // +/-1
    double amplitude = 0;
    double cn0 = 0;
    std::vector<Path> paths;  // paths[0] is the direct signal
    Observation obs;          // at the current block start (receiver clock included)
    double doppler = 0;
  };
  struct Echo {
    double extra_m, rel_db, fading_hz;
  };
  struct Interferer {
    bool chirp = false;
    double center_hz = 0, bandwidth_hz = 0, period_s = 1, amplitude = 0;
    double phase = 0;   // cycles
    double t = 0;       // seconds into the sweep
  };
  void rebuild_paths(Channel& ch);
  void add_interference(float* out, size_t n);

  double rx_clock(double rx_time) const;
  GpsTime true_time(double rx_time) const;
  Observation observe_at(const Ephemeris& eph, double rx_time) const;
  void update_channels(double rx_time);
  void set_power(Channel& ch, double el_deg);
  void start_block();
  void load_subframe(Channel& ch, Path& p, long long subframe_index);
  void render(Channel& ch, float* out, size_t n);

  struct SatOverride {
    bool enabled = true;
    double power_db = 0;
    double offset_m = 0;
    double rate_mps = 0;
    double t_ref = 0;  // receiver time at which offset_m applies
    std::vector<Echo> echoes;
  };
  void apply(const Command& cmd, double rx_time);
  double range_offset(int prn, double rx_time) const;

  ScenarioConfig cfg_;
  const NavData& nav_;
  std::array<SatOverride, kMaxGpsPrn + 1> ovr_{};
  mutable std::mutex mutex_;              // guards pending_ and snapshot_
  std::vector<Command> pending_;
  std::vector<std::pair<double, Command>> scheduled_;  // sorted by time
  TruthEpoch snapshot_;
  std::vector<Interferer> interferers_;
  int week0_ = 0;
  std::vector<Channel> ch_;
  TruthEpoch current_;
  uint64_t sample_index_ = 0;
  uint64_t total_samples_ = 0;
  uint64_t block_end_ = 0;
  uint64_t block_len_ = 0;
  double next_channel_update_ = 0;
  double truth_interval_ = 0;
  double next_truth_ = 0;
  std::function<void(const TruthEpoch&)> truth_cb_;
  uint64_t rng_state_;
  std::vector<float> sin_lut_;
  std::vector<std::vector<float>> scratch_;
};

}  // namespace homesim
