#include "homesim/synthesizer.hpp"

#include <algorithm>
#include <cmath>
#include <thread>

#include "homesim/atmosphere.hpp"
#include "homesim/constants.hpp"

namespace homesim {

namespace {

constexpr int kLutBits = 12;
constexpr int kLutSize = 1 << kLutBits;
constexpr double kDropHysteresisDeg = 2.0;

long long floor_div(long long a, long long b) {
  long long q = a / b;
  if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
  return q;
}

}  // namespace

Observation observe(const Ephemeris& eph, const IonoUtc& iono, const Vec3& rx,
                    const GpsTime& t_rx, bool use_iono, bool use_tropo) {
  Observation o;
  o.prn = eph.prn;
  double tau = 0.075;
  SatState st;
  Vec3 sat_rot{};
  for (int i = 0; i < 5; ++i) {
    st = satellite_state(eph, t_rx + (-tau));
    // Rotate the transmit-time ECEF position into the receive-time ECEF frame (Sagnac).
    const double th = kOmegaEarth * tau;
    const double c = std::cos(th), s = std::sin(th);
    sat_rot = {c * st.pos[0] + s * st.pos[1], -s * st.pos[0] + c * st.pos[1], st.pos[2]};
    tau = norm(sat_rot - rx) / kSpeedOfLight;
  }
  const Llh rx_llh = ecef_to_llh(rx);
  o.geometric_range = norm(sat_rot - rx);
  const AzEl ae = azimuth_elevation(rx_llh, rx, sat_rot);
  o.az_deg = ae.az * kRadToDeg;
  o.el_deg = ae.el * kRadToDeg;
  o.sat_clock_bias = st.clock_bias;
  o.iono_m = use_iono ? klobuchar_delay_m(iono, rx_llh, ae, t_rx.sow) : 0.0;
  o.tropo_m = use_tropo ? troposphere_delay_m(rx_llh, ae) : 0.0;
  const double base = o.geometric_range - kSpeedOfLight * st.clock_bias + o.tropo_m;
  o.pseudorange = base + o.iono_m;
  o.carrier_range = base - o.iono_m;
  return o;
}

Synthesizer::Synthesizer(const ScenarioConfig& cfg, const NavData& nav)
    : cfg_(cfg), nav_(nav), rng_state_(cfg.seed * 0x9E3779B97F4A7C15ULL + 1) {
  week0_ = cfg_.start.week;
  total_samples_ = static_cast<uint64_t>(std::llround(cfg_.duration * cfg_.sample_rate));
  block_len_ = std::max<uint64_t>(1, static_cast<uint64_t>(std::llround(cfg_.sample_rate * 0.01)));
  sin_lut_.resize(kLutSize);
  for (int i = 0; i < kLutSize; ++i)
    sin_lut_[i] = static_cast<float>(std::sin(2.0 * 3.14159265358979323846 * i / kLutSize));
  update_channels(0.0);
  next_channel_update_ = cfg_.channel_update_interval;
  // Populate current_ with the state at t = 0 (doppler from a 1 s look-ahead).
  current_.rx_time = 0;
  current_.gps_time = true_time(0);
  current_.rx_pos = cfg_.trajectory->position(0);
  current_.rx_vel = cfg_.trajectory->velocity(0);
  current_.rx_clock_bias = rx_clock(0);
  for (auto& ch : ch_) {
    ch.obs = observe_at(*ch.eph, 0.0);
    const Observation o1 = observe_at(*ch.eph, 1.0);
    ch.doppler = -(o1.carrier_range - ch.obs.carrier_range) / kL1Wavelength;
    current_.sats.push_back({ch.prn, ch.obs, ch.doppler, ch.cn0, static_cast<int>(ch.eph->iode)});
  }
  snapshot_ = current_;
}

void Synthesizer::set_truth_callback(double interval, std::function<void(const TruthEpoch&)> cb) {
  truth_interval_ = interval;
  next_truth_ = 0;
  truth_cb_ = std::move(cb);
}

double Synthesizer::rx_clock(double rx_time) const {
  return cfg_.rx_clock_bias + cfg_.rx_clock_drift * rx_time;
}

GpsTime Synthesizer::true_time(double rx_time) const {
  return cfg_.start + (rx_time - rx_clock(rx_time));
}

Observation Synthesizer::observe_at(const Ephemeris& eph, double rx_time) const {
  const double t_true_rel = rx_time - rx_clock(rx_time);
  Observation o = observe(eph, nav_.iono_utc, cfg_.trajectory->position(t_true_rel),
                          cfg_.start + t_true_rel, cfg_.iono, cfg_.tropo);
  const double clk = kSpeedOfLight * rx_clock(rx_time) + range_offset(eph.prn, rx_time);
  o.pseudorange += clk;
  o.carrier_range += clk;
  return o;
}

double Synthesizer::range_offset(int prn, double rx_time) const {
  const SatOverride& o = ovr_[prn];
  return o.offset_m + o.rate_mps * (rx_time - o.t_ref);
}

TruthEpoch Synthesizer::snapshot() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return snapshot_;
}

void Synthesizer::submit(const Command& cmd) {
  std::lock_guard<std::mutex> lk(mutex_);
  pending_.push_back(cmd);
}

void Synthesizer::schedule(double rx_time, const Command& cmd) {
  auto it = std::upper_bound(scheduled_.begin(), scheduled_.end(), rx_time,
                             [](double t, const std::pair<double, Command>& e) { return t < e.first; });
  scheduled_.insert(it, {rx_time, cmd});
}

void Synthesizer::apply(const Command& cmd, double rx_time) {
  const int lo = cmd.prn == 0 ? 1 : cmd.prn;
  const int hi = cmd.prn == 0 ? kMaxGpsPrn : cmd.prn;
  for (int prn = lo; prn <= hi; ++prn) {
    SatOverride& o = ovr_[prn];
    switch (cmd.type) {
      case Command::Type::kPower: o.power_db = cmd.value; break;
      case Command::Type::kEnable: o.enabled = true; break;
      case Command::Type::kDisable: o.enabled = false; break;
      case Command::Type::kOffset:
        o.offset_m = cmd.value;
        o.rate_mps = cmd.rate;
        o.t_ref = rx_time;
        break;
      case Command::Type::kMultipath:
        if (cmd.off) o.echoes.clear();
        else if (o.echoes.size() < 4) o.echoes.push_back({cmd.value, cmd.rate, cmd.p3});
        break;
      default: break;
    }
  }
  const double sigma2 = 2.0 * cfg_.noise_sigma * cfg_.noise_sigma;
  if (cmd.type == Command::Type::kCw || cmd.type == Command::Type::kChirp) {
    Interferer j;
    j.chirp = cmd.type == Command::Type::kChirp;
    j.center_hz = cmd.value;
    j.bandwidth_hz = j.chirp ? cmd.rate : 0;
    j.period_s = j.chirp ? cmd.p3 : 1;
    j.amplitude = std::sqrt(std::pow(10.0, cmd.p4 / 10.0) * sigma2);
    interferers_.push_back(j);
  } else if (cmd.type == Command::Type::kInterferenceOff) {
    interferers_.clear();
  } else if (cmd.type == Command::Type::kMultipath) {
    for (auto& ch : ch_)
      if (cmd.prn == 0 || ch.prn == cmd.prn) rebuild_paths(ch);
  }
  if (cmd.type == Command::Type::kDisable) {
    ch_.erase(std::remove_if(ch_.begin(), ch_.end(), [&](const Channel& c) { return !ovr_[c.prn].enabled; }),
              ch_.end());
  } else if (cmd.type == Command::Type::kEnable) {
    update_channels(rx_time);
  } else if (cmd.type == Command::Type::kPower) {
    for (auto& ch : ch_) set_power(ch, ch.obs.el_deg);
  }
}

void Synthesizer::set_power(Channel& ch, double el_deg) {
  const double n0 = 2.0 * cfg_.noise_sigma * cfg_.noise_sigma / cfg_.sample_rate;
  const double frac = std::clamp(el_deg / 90.0, 0.0, 1.0);
  ch.cn0 = cfg_.cn0_horizon_dbhz + (cfg_.cn0_zenith_dbhz - cfg_.cn0_horizon_dbhz) * frac +
           ovr_[ch.prn].power_db;
  ch.amplitude = std::sqrt(std::pow(10.0, ch.cn0 / 10.0) * n0);
}

void Synthesizer::update_channels(double rx_time) {
  const GpsTime t = true_time(rx_time);
  // Drop satellites that have set below the mask (with hysteresis); refresh power.
  for (auto it = ch_.begin(); it != ch_.end();) {
    const Observation o = observe_at(*it->eph, rx_time);
    if (o.el_deg < cfg_.elevation_mask_deg - kDropHysteresisDeg) {
      it = ch_.erase(it);
    } else {
      set_power(*it, o.el_deg);
      ++it;
    }
  }
  if (static_cast<int>(ch_.size()) >= cfg_.max_channels) return;

  struct Candidate {
    const Ephemeris* eph;
    double el;
  };
  std::vector<Candidate> cands;
  for (int prn = 1; prn <= kMaxGpsPrn; ++prn) {
    if (!cfg_.only_prns.empty() &&
        std::find(cfg_.only_prns.begin(), cfg_.only_prns.end(), prn) == cfg_.only_prns.end())
      continue;
    if (!ovr_[prn].enabled) continue;
    if (std::any_of(ch_.begin(), ch_.end(), [&](const Channel& c) { return c.prn == prn; })) continue;
    const Ephemeris* eph = select_ephemeris(nav_, prn, t);
    if (!eph) continue;
    const Observation o = observe_at(*eph, rx_time);
    if (o.el_deg >= cfg_.elevation_mask_deg) cands.push_back({eph, o.el_deg});
  }
  std::sort(cands.begin(), cands.end(), [](const Candidate& a, const Candidate& b) { return a.el > b.el; });
  for (const auto& c : cands) {
    if (static_cast<int>(ch_.size()) >= cfg_.max_channels) break;
    Channel ch;
    ch.prn = c.eph->prn;
    ch.eph = c.eph;
    ch.nav = std::make_unique<NavMessageEncoder>(*c.eph, nav_.iono_utc);
    CaCode code;
    generate_ca_code(ch.prn, &code);
    for (int i = 0; i < 1023; ++i) ch.code[i] = code[i] ? -1 : 1;
    set_power(ch, c.el);
    rebuild_paths(ch);
    ch_.push_back(std::move(ch));
  }
}

void Synthesizer::load_subframe(Channel& ch, Path& p, long long subframe_index) {
  // Echoes usually sit in the same subframe as the direct path: reuse its bits when possible.
  for (const auto& other : ch.paths) {
    if (&other != &p && other.subframe_index == subframe_index) {
      p.bits = other.bits;
      p.subframe_index = subframe_index;
      return;
    }
  }
  const GpsTime t = GpsTime{week0_, static_cast<double>(subframe_index) * 6.0}.normalized();
  const Subframe sf = ch.nav->subframe_at(t);
  for (int w = 0; w < 10; ++w)
    for (int b = 0; b < 30; ++b) p.bits[w * 30 + b] = ((sf[w] >> (29 - b)) & 1) ? -1 : 1;
  p.subframe_index = subframe_index;
}

void Synthesizer::rebuild_paths(Channel& ch) {
  Path direct = ch.paths.empty() ? Path{} : ch.paths.front();
  direct.extra_m = 0;
  direct.rel_amp = 1;
  direct.fading_hz = 0;
  ch.paths.clear();
  ch.paths.push_back(direct);
  for (const auto& e : ovr_[ch.prn].echoes) {
    Path p;
    p.extra_m = e.extra_m;
    p.rel_amp = std::pow(10.0, e.rel_db / 20.0);
    p.fading_hz = e.fading_hz;
    ch.paths.push_back(p);
  }
}

void Synthesizer::add_interference(float* out, size_t n) {
  if (interferers_.empty()) return;
  const double dt = 1.0 / cfg_.sample_rate;
  for (auto& j : interferers_) {
    const float a = static_cast<float>(j.amplitude);
    double ph = j.phase, t = j.t;
    for (size_t i = 0; i < n; ++i) {
      const int idx = static_cast<int>(ph * kLutSize) & (kLutSize - 1);
      out[2 * i] += a * sin_lut_[(idx + kLutSize / 4) & (kLutSize - 1)];
      out[2 * i + 1] += a * sin_lut_[idx];
      double f = j.center_hz;
      if (j.chirp) {
        f += j.bandwidth_hz * (t / j.period_s - 0.5);
        t += dt;
        if (t >= j.period_s) t -= j.period_s;
      }
      ph += f * dt;
      ph -= std::floor(ph);
    }
    j.phase = ph;
    j.t = t;
  }
}

void Synthesizer::start_block() {
  const uint64_t n0 = sample_index_;
  const uint64_t n1 = std::min(n0 + block_len_, total_samples_);
  const double r0 = static_cast<double>(n0) / cfg_.sample_rate;
  const double r1 = static_cast<double>(n1) / cfg_.sample_rate;
  const double T = r1 - r0;

  {
    std::vector<Command> cmds;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      cmds.swap(pending_);
    }
    while (!scheduled_.empty() && scheduled_.front().first <= r0 + 1e-9) {
      cmds.push_back(scheduled_.front().second);
      scheduled_.erase(scheduled_.begin());
    }
    for (const auto& c : cmds) apply(c, r0);
  }

  if (r0 >= next_channel_update_) {
    update_channels(r0);
    next_channel_update_ += cfg_.channel_update_interval;
  }

  const GpsTime t0 = true_time(r0);
  for (auto& ch : ch_) {
    // Ephemeris handover: switch to a newer set only at the start of a 30 s frame, in the
    // first block of subframe 1 (TLM bits are identical, so no parity glitch results).
    const Ephemeris* best = select_ephemeris(nav_, ch.prn, t0);
    if (best && best != ch.eph) {
      const double t_sv_ms = ((cfg_.start.sow + r0) - ch.obs.pseudorange / kSpeedOfLight) * 1000.0;
      const long long ms = static_cast<long long>(std::floor(t_sv_ms));
      const long long in_frame = ms - floor_div(ms, 30000) * 30000;
      if (ch.paths[0].subframe_index >= 0 && in_frame < 20) {
        ch.eph = best;
        ch.nav = std::make_unique<NavMessageEncoder>(*best, nav_.iono_utc);
        for (auto& p : ch.paths) p.subframe_index = -1;
      }
    }

    const Observation o0 = observe_at(*ch.eph, r0);
    const Observation o1 = observe_at(*ch.eph, r1);
    const double prdot = (o1.pseudorange - o0.pseudorange) / T;
    const double crdot = (o1.carrier_range - o0.carrier_range) / T;

    for (auto& p : ch.paths) {
      // Satellite clock time of the signal arriving at receiver time r0, relative to week0.
      const double pr = o0.pseudorange + p.extra_m;
      const double t_sv_ms = ((cfg_.start.sow + r0) - pr / kSpeedOfLight) * 1000.0;
      p.ms_count = static_cast<long long>(std::floor(t_sv_ms));
      p.code_phase = (t_sv_ms - static_cast<double>(p.ms_count)) * kCaCodeLength;
      p.code_step = kCaChipRate * (1.0 - prdot / kSpeedOfLight) / cfg_.sample_rate;

      double ph = -(o0.carrier_range + p.extra_m) / kL1Wavelength + p.fading_hz * r0;
      ph -= std::floor(ph);
      p.carr_phase = ph;
      p.carr_step = (-crdot / kL1Wavelength + p.fading_hz) / cfg_.sample_rate;
    }
    ch.obs = o0;
    ch.doppler = -crdot / kL1Wavelength;
  }
  block_end_ = n1;

  current_.rx_time = r0;
  current_.gps_time = t0;
  current_.rx_clock_bias = rx_clock(r0);
  const double t_true_rel = t0 - cfg_.start;
  current_.rx_pos = cfg_.trajectory->position(t_true_rel);
  current_.rx_vel = cfg_.trajectory->velocity(t_true_rel);
  current_.sats.clear();
  for (const auto& ch : ch_)
    current_.sats.push_back({ch.prn, ch.obs, ch.doppler, ch.cn0, static_cast<int>(ch.eph->iode)});

  {
    std::lock_guard<std::mutex> lk(mutex_);
    snapshot_ = current_;
  }

  if (truth_cb_ && r0 + 1e-9 >= next_truth_) {
    truth_cb_(current_);
    if (truth_interval_ <= 0) {
      next_truth_ = r0;  // every block
    } else {
      while (next_truth_ <= r0 + 1e-9) next_truth_ += truth_interval_;
    }
  }
}

void Synthesizer::render(Channel& ch, float* out, size_t todo) {
  for (auto& p : ch.paths) {
    long long sfi = floor_div(p.ms_count, 6000);
    if (sfi != p.subframe_index) load_subframe(ch, p, sfi);
    int bit = p.bits[static_cast<size_t>((p.ms_count - sfi * 6000) / 20)];
    double cp = p.code_phase, ph = p.carr_phase;
    const double cstep = p.code_step, pstep = p.carr_step;
    const float amp = static_cast<float>(ch.amplitude * p.rel_amp);
    for (size_t i = 0; i < todo; ++i) {
      const float v = amp * static_cast<float>(bit * ch.code[static_cast<int>(cp)]);
      const int idx = static_cast<int>(ph * kLutSize) & (kLutSize - 1);
      out[2 * i] += v * sin_lut_[(idx + kLutSize / 4) & (kLutSize - 1)];  // cos
      out[2 * i + 1] += v * sin_lut_[idx];
      cp += cstep;
      if (cp >= kCaCodeLength) {
        cp -= kCaCodeLength;
        ++p.ms_count;
        sfi = floor_div(p.ms_count, 6000);
        if (sfi != p.subframe_index) load_subframe(ch, p, sfi);
        bit = p.bits[static_cast<size_t>((p.ms_count - sfi * 6000) / 20)];
      }
      ph += pstep;
      ph -= std::floor(ph);
    }
    p.code_phase = cp;
    p.carr_phase = ph;
  }
}

size_t Synthesizer::generate(float* iq, size_t n) {
  size_t written = 0;
  const float sigma = static_cast<float>(cfg_.noise_sigma);
  while (written < n && sample_index_ < total_samples_) {
    if (sample_index_ >= block_end_) start_block();
    const size_t todo = static_cast<size_t>(std::min<uint64_t>(n - written, block_end_ - sample_index_));
    float* out = iq + 2 * written;
    if (cfg_.noise) {
      // Box-Muller on a xorshift64* stream: one (I,Q) pair per uniform pair.
      for (size_t i = 0; i < todo; ++i) {
        rng_state_ ^= rng_state_ >> 12;
        rng_state_ ^= rng_state_ << 25;
        rng_state_ ^= rng_state_ >> 27;
        const uint64_t r = rng_state_ * 0x2545F4914F6CDD1DULL;
        const float u1 = (static_cast<float>(r >> 40) + 1.0f) * (1.0f / 16777217.0f);  // (0,1]
        const float u2 = static_cast<float>((r >> 16) & 0xFFFFFF) * (1.0f / 16777216.0f);
        const float mag = sigma * std::sqrt(-2.0f * std::log(u1));
        const int idx = static_cast<int>(u2 * kLutSize) & (kLutSize - 1);
        out[2 * i] = mag * sin_lut_[(idx + kLutSize / 4) & (kLutSize - 1)];
        out[2 * i + 1] = mag * sin_lut_[idx];
      }
    } else {
      std::fill(out, out + 2 * todo, 0.0f);
    }
    add_interference(out, todo);
    const int nthreads = std::max(1, std::min<int>(cfg_.threads, static_cast<int>(ch_.size())));
    if (nthreads == 1) {
      for (auto& ch : ch_) render(ch, out, todo);
    } else {
      // Channels are split round-robin across threads; each thread renders into its own
      // scratch buffer, which is then summed into the output.
      if (scratch_.size() < static_cast<size_t>(nthreads)) scratch_.resize(nthreads);
      std::vector<std::thread> workers;
      for (int t = 0; t < nthreads; ++t) {
        auto& buf = scratch_[t];
        buf.assign(2 * todo, 0.0f);
        auto job = [this, t, nthreads, &buf, todo]() {
          for (size_t c = t; c < ch_.size(); c += nthreads) render(ch_[c], buf.data(), todo);
        };
        if (t == 0) continue;
        workers.emplace_back(job);
      }
      for (size_t c = 0; c < ch_.size(); c += nthreads) render(ch_[c], scratch_[0].data(), todo);
      for (auto& w : workers) w.join();
      for (int t = 0; t < nthreads; ++t) {
        const float* b = scratch_[t].data();
        for (size_t i = 0; i < 2 * todo; ++i) out[i] += b[i];
      }
    }
    sample_index_ += todo;
    written += todo;
  }
  return written;
}

}  // namespace homesim
