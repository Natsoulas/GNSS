#include <complex>
#include <random>

#include "homesim/atmosphere.hpp"
#include "homesim/ca_code.hpp"
#include "homesim/constants.hpp"
#include "homesim/ephemeris.hpp"
#include "homesim/gps_time.hpp"
#include "homesim/nav_message.hpp"
#include "homesim/synthesizer.hpp"
#include "testing.hpp"

using namespace homesim;

namespace {

const NavData& sample_nav() {
  static NavData nav;
  static bool loaded = false;
  if (!loaded) {
    std::string err;
    loaded = read_rinex_nav(HOMESIM_DATA_DIR "/brdc0010.22n", &nav, &err);
    if (!loaded) std::printf("  cannot load sample RINEX: %s\n", err.c_str());
  }
  return nav;
}

}  // namespace

TEST(ca_code_first_ten_chips) {
  // IS-GPS-200 Table 3-Ia, "First 10 Chips C/A" in octal.
  const int expected[10] = {01440, 01620, 01710, 01744, 01133, 01455, 01131, 01454, 01626, 01504};
  for (int prn = 1; prn <= 10; ++prn) {
    CaCode c;
    CHECK(generate_ca_code(prn, &c));
    int v = 0;
    for (int i = 0; i < 10; ++i) v = (v << 1) | c[i];
    CHECK(v == expected[prn - 1]);
  }
  CaCode c;
  CHECK(!generate_ca_code(0, &c));
  CHECK(!generate_ca_code(33, &c));
}

TEST(ca_code_balance_and_gold_correlation) {
  std::vector<CaCode> codes(32);
  for (int p = 0; p < 32; ++p) {
    generate_ca_code(p + 1, &codes[p]);
    int ones = 0;
    for (auto b : codes[p]) ones += b;
    CHECK(ones == 512);
  }
  // Gold codes: periodic cross-correlation takes only the values -65, -1 and 63.
  for (int a = 0; a < 4; ++a) {
    for (int b = a + 1; b < 32; b += 5) {
      for (int lag = 0; lag < 1023; lag += 7) {
        int acc = 0;
        for (int i = 0; i < 1023; ++i)
          acc += (codes[a][i] ? -1 : 1) * (codes[b][(i + lag) % 1023] ? -1 : 1);
        CHECK(acc == -65 || acc == -1 || acc == 63);
      }
    }
  }
}

TEST(gps_time_conversion) {
  const GpsTime t = gps_time_from_calendar(2022, 1, 1, 0, 0, 0);
  CHECK(t.week == 2190);
  CHECK_NEAR(t.sow, 518400.0, 1e-9);
  const GpsTime e = gps_time_from_calendar(1980, 1, 6, 0, 0, 0);
  CHECK(e.week == 0);
  CHECK_NEAR(e.sow, 0.0, 1e-9);
  const GpsTime w = t + 86400.0 + 3600.0;  // crosses into week 2191
  CHECK(w.week == 2191);
  CHECK_NEAR(w.sow, 3600.0, 1e-9);
  CHECK_NEAR(w - t, 90000.0, 1e-9);
  GpsTime p;
  CHECK(parse_gps_time("2022/01/01,11:30:00", &p));
  CHECK_NEAR(p.sow, 518400.0 + 11.5 * 3600.0, 1e-9);
  CHECK(!parse_gps_time("garbage", &p));
}

TEST(rinex_parse) {
  const NavData& nav = sample_nav();
  CHECK(nav.ephemerides.size() > 100);
  CHECK(nav.iono_utc.valid_iono);
  CHECK_NEAR(nav.iono_utc.alpha[0], 0.1211e-07, 1e-15);
  CHECK_NEAR(nav.iono_utc.beta[3], 0.1114e+07, 1.0);
  const Ephemeris& e = nav.ephemerides.front();
  CHECK(e.prn == 1);
  CHECK_NEAR(e.af0, 0.469126738608e-03, 1e-15);
  CHECK_NEAR(e.sqrt_a, 0.515367499542e+04, 1e-8);
  CHECK(e.toe.week == 2190);
  CHECK_NEAR(e.toe.sow, 518400.0, 1e-6);
  CHECK_NEAR(e.iodc, 39.0, 1e-9);
}

TEST(orbit_sanity) {
  const NavData& nav = sample_nav();
  for (const auto& e : nav.ephemerides) {
    const SatState s = satellite_state(e, e.toe + 600.0);
    const double r = norm(s.pos);
    CHECK(r > 25.5e6 && r < 27.5e6);
    const double v = norm(s.vel);
    CHECK(v > 1.5e3 && v < 4.5e3);  // ECEF speed (inertial ~3.9 km/s minus Earth rotation)
    CHECK(std::fabs(s.clock_bias) < 1e-2);
  }
}

TEST(parity_roundtrip_and_detection) {
  std::mt19937 rng(42);
  for (int i = 0; i < 2000; ++i) {
    const uint32_t data = rng() & 0xFFFFFF;
    const int d29 = rng() & 1, d30 = rng() & 1;
    const uint32_t w = encode_word(data, d29, d30);
    uint32_t back = 0;
    CHECK(decode_word(w, d29, d30, &back));
    CHECK(back == data);
    // Any single-bit error must be detected.
    const uint32_t bad = w ^ (1u << (rng() % 30));
    CHECK(!decode_word(bad, d29, d30, &back));
    const uint32_t z = encode_word_zero_tail(data, d29, d30);
    CHECK((z & 3u) == 0);
    CHECK(decode_word(z, d29, d30, &back));
  }
}

TEST(nav_message_ephemeris_roundtrip) {
  const NavData& nav = sample_nav();
  for (size_t k = 0; k < nav.ephemerides.size(); k += 13) {
    const Ephemeris& e = nav.ephemerides[k];
    NavMessageEncoder enc(e, nav.iono_utc);
    // Frame starting at a multiple of 30 s: subframes 1, 2, 3.
    const GpsTime f{e.toe.week, 518400.0 + 30.0 * 10};
    const Subframe s1 = enc.subframe_at(f), s2 = enc.subframe_at(f + 6.0), s3 = enc.subframe_at(f + 12.0);
    DecodedEphemeris d;
    CHECK(decode_ephemeris(s1, s2, s3, &d));
    CHECK(d.week_mod1024 == e.toe.week % 1024);
    CHECK(d.iodc == static_cast<int>(e.iodc));
    CHECK(d.iode2 == static_cast<int>(e.iode));
    CHECK(d.iode3 == static_cast<int>(e.iode));
    CHECK_NEAR(d.toe, e.toe.sow, 1e-9);
    CHECK_NEAR(d.toc, e.toc.sow, 1e-9);
    CHECK_NEAR(d.af0, e.af0, std::ldexp(1.0, -31));
    CHECK_NEAR(d.af1, e.af1, std::ldexp(1.0, -43));
    CHECK_NEAR(d.sqrt_a, e.sqrt_a, std::ldexp(1.0, -19));
    CHECK_NEAR(d.ecc, e.ecc, std::ldexp(1.0, -33));
    CHECK_NEAR(d.m0, e.m0, std::ldexp(kGpsPi, -31));
    CHECK_NEAR(d.omega0, e.omega0, std::ldexp(kGpsPi, -31));
    CHECK_NEAR(d.i0, e.i0, std::ldexp(kGpsPi, -31));
    CHECK_NEAR(d.omega, e.omega, std::ldexp(kGpsPi, -31));
    CHECK_NEAR(d.omega_dot, e.omega_dot, std::ldexp(kGpsPi, -43));
    CHECK_NEAR(d.idot, e.idot, std::ldexp(kGpsPi, -43));
    CHECK_NEAR(d.delta_n, e.delta_n, std::ldexp(kGpsPi, -43));
    CHECK_NEAR(d.crs, e.crs, std::ldexp(1.0, -5));
    CHECK_NEAR(d.crc, e.crc, std::ldexp(1.0, -5));
    CHECK_NEAR(d.cuc, e.cuc, std::ldexp(1.0, -29));
    CHECK_NEAR(d.cis, e.cis, std::ldexp(1.0, -29));
    CHECK_NEAR(d.tgd, e.tgd, std::ldexp(1.0, -31));
  }
}

TEST(nav_message_how_and_subframe_ids) {
  const NavData& nav = sample_nav();
  NavMessageEncoder enc(nav.ephemerides.front(), nav.iono_utc);
  for (int k = 0; k < 10; ++k) {
    const GpsTime t{2190, 518400.0 + 6.0 * k};
    int tow = 0, id = 0;
    CHECK(decode_how(enc.subframe_at(t), &tow, &id));
    CHECK(tow == static_cast<int>(t.sow / 6.0) + 1);
    CHECK(id == k % 5 + 1);
  }
}

TEST(atmosphere_magnitudes) {
  const NavData& nav = sample_nav();
  const Llh user{37.0 * kDegToRad, -122.0 * kDegToRad, 0.0};
  const double zen_iono = klobuchar_delay_m(nav.iono_utc, user, {0.0, 90 * kDegToRad}, 72000.0);
  const double low_iono = klobuchar_delay_m(nav.iono_utc, user, {0.0, 10 * kDegToRad}, 72000.0);
  CHECK(zen_iono > 1.0 && zen_iono < 30.0);
  CHECK(low_iono > zen_iono);
  const double zen_tropo = troposphere_delay_m(user, {0.0, 90 * kDegToRad});
  CHECK(zen_tropo > 2.2 && zen_tropo < 2.7);
  CHECK(troposphere_delay_m(user, {0.0, 10 * kDegToRad}) > 10.0);
}

TEST(synthesized_signal_correlates_at_predicted_code_phase) {
  const NavData& nav = sample_nav();
  ScenarioConfig cfg;
  parse_gps_time("2022/01/01,11:30:00", &cfg.start);
  cfg.trajectory = std::make_shared<StaticTrajectory>(Llh{37.4275 * kDegToRad, -122.1697 * kDegToRad, 30.0});
  cfg.sample_rate = 4.092e6;
  cfg.duration = 0.004;
  cfg.noise = false;
  Synthesizer synth(cfg, nav);
  CHECK(!synth.current().sats.empty());
  if (synth.current().sats.empty()) return;
  const auto info = synth.current().sats.front();

  std::vector<float> iq(2 * 16368);
  CHECK(synth.generate(iq.data(), 16368) == 16368);

  CaCode code;
  generate_ca_code(info.prn, &code);
  // Code phase at t = start: satellite time t_sv = t - pr/c; chips = frac(t_sv / 1ms) * 1023.
  const double t_sv_ms = (cfg.start.sow - info.obs.pseudorange / kSpeedOfLight) * 1000.0;
  const double chip0 = (t_sv_ms - std::floor(t_sv_ms)) * 1023.0;

  auto correlate = [&](double chip_offset) {
    std::complex<double> acc = 0;
    for (int n = 4092; n < 8184; ++n) {  // second millisecond (avoid nav-bit edges at sample 0)
      const double t = n / cfg.sample_rate;
      double chip = chip0 + chip_offset + t * 1.023e6;
      chip = std::fmod(chip, 1023.0);
      const int c = code[static_cast<int>(chip)] ? -1 : 1;
      const double ph = -2.0 * kGpsPi * info.doppler_hz * t;
      acc += std::complex<double>(iq[2 * n], iq[2 * n + 1]) * std::polar(1.0, ph) * double(c);
    }
    return std::abs(acc);
  };
  const double peak = correlate(0.0);
  const double off = correlate(5.0);
  const double half = correlate(0.5);
  CHECK(peak > 10.0 * off);
  CHECK(half > 0.3 * peak && half < 0.7 * peak);
}

TEST(rinex3_mixed_file_reads_gps_records_only) {
  NavData v3;
  std::string err;
  CHECK(read_rinex_nav(HOMESIM_DATA_DIR "/../tests/data/mixed_v3.rnx", &v3, &err));
  CHECK(v3.ephemerides.size() == 1);
  if (v3.ephemerides.size() != 1) return;
  const Ephemeris& a = v3.ephemerides[0];
  const Ephemeris& b = sample_nav().ephemerides.front();
  CHECK(a.prn == 1);
  CHECK_NEAR(a.toc - b.toc, 0.0, 1e-9);
  CHECK_NEAR(a.af0, b.af0, 1e-15);
  CHECK_NEAR(a.sqrt_a, b.sqrt_a, 1e-8);
  CHECK_NEAR(a.omega_dot, b.omega_dot, 1e-20);
  CHECK(a.toe.week == b.toe.week);
  CHECK_NEAR(a.fit_interval, b.fit_interval, 1e-9);
  CHECK(v3.iono_utc.valid_iono);
  CHECK_NEAR(v3.iono_utc.beta[3], 1.114e6, 1.0);
}
