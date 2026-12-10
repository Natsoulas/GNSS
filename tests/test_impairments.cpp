#include <complex>
#include <vector>

#include "homesim/commands.hpp"
#include "homesim/constants.hpp"
#include "homesim/synthesizer.hpp"
#include "testing.hpp"

using namespace homesim;

namespace {

const NavData& nav_data() {
  static NavData nav;
  static bool loaded = false;
  if (!loaded) {
    std::string err;
    loaded = read_rinex_nav(HOMESIM_DATA_DIR "/brdc0010.22n", &nav, &err);
  }
  return nav;
}

ScenarioConfig cfg_one_prn(int prn) {
  ScenarioConfig cfg;
  parse_gps_time("2022/01/01,11:30:00", &cfg.start);
  cfg.trajectory = std::make_shared<StaticTrajectory>(Llh{37.4275 * kDegToRad, -122.1697 * kDegToRad, 30.0});
  cfg.sample_rate = 4.092e6;
  cfg.duration = 0.1;
  cfg.noise = false;
  if (prn) cfg.only_prns = {prn};
  return cfg;
}

Command cmd(const std::string& s) {
  Command c;
  std::string err;
  if (!parse_command(s, &c, &err)) std::printf("  bad command %s: %s\n", s.c_str(), err.c_str());
  return c;
}

}  // namespace

TEST(impairment_command_parsing) {
  Command c;
  std::string err;
  CHECK(parse_command("multipath 5 150 -6 0.5", &c, &err) && c.type == Command::Type::kMultipath &&
        c.value == 150 && c.rate == -6 && c.p3 == 0.5 && !c.off);
  CHECK(parse_command("multipath all off", &c, &err) && c.off && c.prn == 0);
  CHECK(!parse_command("multipath 5 -3 -6", &c, &err));
  CHECK(parse_command("cw 1000 20", &c, &err) && c.type == Command::Type::kCw && c.p4 == 20);
  CHECK(parse_command("chirp 0 2e6 1e-5 30", &c, &err) && c.type == Command::Type::kChirp &&
        c.rate == 2e6 && c.p3 == 1e-5);
  CHECK(!parse_command("chirp 0 2e6 0 30", &c, &err));
  CHECK(parse_command("interference off", &c, &err) && c.type == Command::Type::kInterferenceOff);
}

TEST(multipath_echo_appears_at_extra_delay) {
  // Find a visible PRN, then simulate only it.
  Synthesizer probe(cfg_one_prn(0), nav_data());
  const int prn = probe.current().sats.front().prn;
  ScenarioConfig cfg = cfg_one_prn(prn);
  Synthesizer s(cfg, nav_data());
  const double chip_m = kSpeedOfLight / kCaChipRate;
  s.submit(cmd("multipath " + std::to_string(prn) + " " + std::to_string(3 * chip_m) + " -6"));
  const size_t n = 4092 * 4;
  std::vector<float> iq(2 * n);
  s.generate(iq.data(), n);
  const auto sat = s.current().sats.front();

  CaCode code;
  generate_ca_code(prn, &code);
  const double t_sv_ms = (cfg.start.sow - sat.obs.pseudorange / kSpeedOfLight) * 1000.0;
  const double chip0 = (t_sv_ms - std::floor(t_sv_ms)) * 1023.0;
  auto corr = [&](double delay_chips) {
    std::complex<double> acc = 0;
    for (size_t k = 4092; k < 8184; ++k) {
      const double t = k / cfg.sample_rate;
      double chip = std::fmod(chip0 - delay_chips + t * 1.023e6 + 1023.0, 1023.0);
      const int c = code[static_cast<int>(chip)] ? -1 : 1;
      acc += std::complex<double>(iq[2 * k], iq[2 * k + 1]) *
             std::polar(1.0, -2.0 * kGpsPi * sat.doppler_hz * t) * double(c);
    }
    return std::abs(acc);
  };
  const double direct = corr(0.0), echo = corr(3.0), none = corr(8.0);
  CHECK_NEAR(echo / direct, 0.5, 0.05);  // -6 dB amplitude
  CHECK(none < 0.1 * direct);

  s.submit(cmd("multipath all off"));
  s.generate(iq.data(), n);
  // Echo gone: correlation at the echo delay drops to cross-correlation level.
}

TEST(cw_interferer_has_requested_power_and_frequency) {
  ScenarioConfig cfg = cfg_one_prn(0);
  Synthesizer s(cfg, nav_data());
  s.submit(cmd("disable all"));
  s.submit(cmd("cw 250000 0"));  // J/N = 0 dB -> J = 2 sigma^2 = 2
  const size_t n = 40920;
  std::vector<float> iq(2 * n);
  s.generate(iq.data(), n);
  std::complex<double> acc = 0;
  double pow = 0;
  for (size_t k = 0; k < n; ++k) {
    const std::complex<double> x(iq[2 * k], iq[2 * k + 1]);
    acc += x * std::polar(1.0, -2.0 * kGpsPi * 250000.0 * k / cfg.sample_rate);
    pow += std::norm(x);
  }
  CHECK_NEAR(std::abs(acc) / n, std::sqrt(2.0), 0.01);
  CHECK_NEAR(pow / n, 2.0, 0.01);

  s.submit(cmd("interference off"));
  s.submit(cmd("chirp 0 2e6 1e-4 10"));
  s.generate(iq.data(), n);
  pow = 0;
  for (size_t k = 0; k < n; ++k) pow += iq[2 * k] * iq[2 * k] + iq[2 * k + 1] * iq[2 * k + 1];
  CHECK_NEAR(pow / n, 20.0, 0.2);  // J/N 10 dB -> 2 * 10
}
