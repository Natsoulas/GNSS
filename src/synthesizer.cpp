#include "homesim/synthesizer.hpp"

#include <algorithm>
#include <cmath>

#include "homesim/atmosphere.hpp"
#include "homesim/constants.hpp"

namespace homesim {

namespace {

constexpr int kLutBits = 12;
constexpr int kLutSize = 1 << kLutBits;

long long floor_div(long long a, long long b) {
  long long q = a / b;
  if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
  return q;
}

}  // namespace

Observation observe(const Ephemeris& eph, const IonoUtc& iono, const Llh& rx_llh, const Vec3& rx,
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
    : cfg_(cfg), nav_(nav), rng_(cfg.seed) {
  rx_ecef_ = llh_to_ecef(cfg_.receiver);
  total_samples_ = static_cast<uint64_t>(std::llround(cfg_.duration * cfg_.sample_rate));
  block_len_ = std::max<uint64_t>(1, static_cast<uint64_t>(std::llround(cfg_.sample_rate * 0.01)));

  sin_lut_.resize(kLutSize);
  for (int i = 0; i < kLutSize; ++i)
    sin_lut_[i] = static_cast<float>(std::sin(2.0 * 3.14159265358979323846 * i / kLutSize));

  struct Candidate {
    const Ephemeris* eph;
    Observation obs;
  };
  std::vector<Candidate> cands;
  for (int prn = 1; prn <= kMaxGpsPrn; ++prn) {
    if (!cfg_.only_prns.empty() &&
        std::find(cfg_.only_prns.begin(), cfg_.only_prns.end(), prn) == cfg_.only_prns.end())
      continue;
    const Ephemeris* eph = select_ephemeris(nav_, prn, cfg_.start);
    if (!eph) continue;
    const Observation o =
        observe(*eph, nav_.iono_utc, cfg_.receiver, rx_ecef_, cfg_.start, cfg_.iono, cfg_.tropo);
    if (o.el_deg < cfg_.elevation_mask_deg) continue;
    cands.push_back({eph, o});
  }
  std::sort(cands.begin(), cands.end(),
            [](const Candidate& a, const Candidate& b) { return a.obs.el_deg > b.obs.el_deg; });
  if (static_cast<int>(cands.size()) > cfg_.max_channels) cands.resize(cfg_.max_channels);

  const double n0 = 2.0 * cfg_.noise_sigma * cfg_.noise_sigma / cfg_.sample_rate;
  for (const auto& c : cands) {
    Channel ch;
    ch.prn = c.eph->prn;
    ch.eph = c.eph;
    ch.nav = std::make_unique<NavMessageEncoder>(*c.eph, nav_.iono_utc);
    CaCode code;
    generate_ca_code(ch.prn, &code);
    for (int i = 0; i < 1023; ++i) ch.code[i] = code[i] ? -1 : 1;
    const double frac = std::clamp(c.obs.el_deg / 90.0, 0.0, 1.0);
    const double cn0 = cfg_.cn0_horizon_dbhz + (cfg_.cn0_zenith_dbhz - cfg_.cn0_horizon_dbhz) * frac;
    ch.amplitude = std::sqrt(std::pow(10.0, cn0 / 10.0) * n0);
    ch.week0 = cfg_.start.week;

    const Observation o1 = observe(*c.eph, nav_.iono_utc, cfg_.receiver, rx_ecef_,
                                   cfg_.start + 1.0, cfg_.iono, cfg_.tropo);
    info_.push_back({ch.prn, c.obs, -(o1.carrier_range - c.obs.carrier_range) / kL1Wavelength, cn0});
    ch_.push_back(std::move(ch));
  }
}

void Synthesizer::load_subframe(Channel& ch, long long subframe_index) {
  const GpsTime t = GpsTime{ch.week0, static_cast<double>(subframe_index) * 6.0}.normalized();
  const Subframe sf = ch.nav->subframe_at(t);
  for (int w = 0; w < 10; ++w)
    for (int b = 0; b < 30; ++b) ch.bits[w * 30 + b] = ((sf[w] >> (29 - b)) & 1) ? -1 : 1;
  ch.subframe_index = subframe_index;
}

void Synthesizer::start_block() {
  const uint64_t n0 = sample_index_;
  const uint64_t n1 = std::min(n0 + block_len_, total_samples_);
  const double dt0 = static_cast<double>(n0) / cfg_.sample_rate;
  const double dt1 = static_cast<double>(n1) / cfg_.sample_rate;
  const double T = dt1 - dt0;
  const GpsTime t0 = cfg_.start + dt0;
  const GpsTime t1 = cfg_.start + dt1;
  for (auto& ch : ch_) {
    const Observation o0 = observe(*ch.eph, nav_.iono_utc, cfg_.receiver, rx_ecef_, t0, cfg_.iono, cfg_.tropo);
    const Observation o1 = observe(*ch.eph, nav_.iono_utc, cfg_.receiver, rx_ecef_, t1, cfg_.iono, cfg_.tropo);
    const double prdot = (o1.pseudorange - o0.pseudorange) / T;
    const double crdot = (o1.carrier_range - o0.carrier_range) / T;

    // Satellite clock time of the signal arriving at t0, relative to week0.
    const double t_sv_ms = ((cfg_.start.sow + dt0) - o0.pseudorange / kSpeedOfLight) * 1000.0;
    ch.ms_count = static_cast<long long>(std::floor(t_sv_ms));
    ch.code_phase = (t_sv_ms - static_cast<double>(ch.ms_count)) * kCaCodeLength;
    ch.code_step = kCaChipRate * (1.0 - prdot / kSpeedOfLight) / cfg_.sample_rate;

    double ph = -o0.carrier_range / kL1Wavelength;
    ph -= std::floor(ph);
    ch.carr_phase = ph;
    ch.carr_step = -crdot / kL1Wavelength / cfg_.sample_rate;
  }
  block_end_ = n1;
}

size_t Synthesizer::generate(float* iq, size_t n) {
  size_t written = 0;
  const float sigma = static_cast<float>(cfg_.noise_sigma);
  while (written < n && sample_index_ < total_samples_) {
    if (sample_index_ >= block_end_) start_block();
    const size_t todo = static_cast<size_t>(std::min<uint64_t>(n - written, block_end_ - sample_index_));
    float* out = iq + 2 * written;
    if (cfg_.noise) {
      for (size_t i = 0; i < 2 * todo; ++i) out[i] = sigma * gauss_(rng_);
    } else {
      std::fill(out, out + 2 * todo, 0.0f);
    }
    for (auto& ch : ch_) {
      long long sfi = floor_div(ch.ms_count, 6000);
      if (sfi != ch.subframe_index) load_subframe(ch, sfi);
      int bit = ch.bits[static_cast<size_t>((ch.ms_count - sfi * 6000) / 20)];
      double cp = ch.code_phase, ph = ch.carr_phase;
      const double cstep = ch.code_step, pstep = ch.carr_step;
      const float amp = static_cast<float>(ch.amplitude);
      for (size_t i = 0; i < todo; ++i) {
        const float v = amp * static_cast<float>(bit * ch.code[static_cast<int>(cp)]);
        const int idx = static_cast<int>(ph * kLutSize) & (kLutSize - 1);
        out[2 * i] += v * sin_lut_[(idx + kLutSize / 4) & (kLutSize - 1)];  // cos
        out[2 * i + 1] += v * sin_lut_[idx];
        cp += cstep;
        if (cp >= kCaCodeLength) {
          cp -= kCaCodeLength;
          ++ch.ms_count;
          sfi = floor_div(ch.ms_count, 6000);
          if (sfi != ch.subframe_index) load_subframe(ch, sfi);
          bit = ch.bits[static_cast<size_t>((ch.ms_count - sfi * 6000) / 20)];
        }
        ph += pstep;
        ph -= std::floor(ph);
      }
      ch.code_phase = cp;
      ch.carr_phase = ph;
    }
    sample_index_ += todo;
    written += todo;
  }
  return written;
}

}  // namespace homesim
