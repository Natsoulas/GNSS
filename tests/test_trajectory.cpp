#include <cstdio>
#include <fstream>
#include <set>

#include "homesim/constants.hpp"
#include "homesim/synthesizer.hpp"
#include "homesim/trajectory.hpp"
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

const Llh kStanford{37.4275 * kDegToRad, -122.1697 * kDegToRad, 30.0};

ScenarioConfig base_config() {
  ScenarioConfig cfg;
  parse_gps_time("2022/01/01,11:30:00", &cfg.start);
  cfg.trajectory = std::make_shared<StaticTrajectory>(kStanford);
  cfg.sample_rate = 2e5;
  cfg.duration = 0.05;
  cfg.noise = false;
  return cfg;
}

const TruthEpoch::Sat* find_prn(const TruthEpoch& e, int prn) {
  for (const auto& s : e.sats)
    if (s.prn == prn) return &s;
  return nullptr;
}

}  // namespace

TEST(circle_trajectory_radius_and_speed) {
  CircleTrajectory c(kStanford, 100.0, 20.0);
  const Vec3 center = llh_to_ecef(kStanford);
  for (double t = 0; t < 60; t += 3.7) {
    CHECK_NEAR(norm(c.position(t) - center), 100.0, 1e-6);
    CHECK_NEAR(norm(c.velocity(t)), 20.0, 1e-3);
  }
}

TEST(sampled_trajectory_interpolation) {
  // Constant-velocity samples: the spline must reproduce the straight line exactly.
  std::vector<SampledTrajectory::Sample> s;
  const Vec3 p0{1e6, 2e6, 3e6}, v{10, -5, 2};
  for (int i = 0; i < 6; ++i) s.push_back({i * 1.0, p0 + (i * 1.0) * v});
  SampledTrajectory tr(s);
  for (double t = 0.05; t <= 4.95; t += 0.13) {
    const Vec3 e = p0 + t * v;
    CHECK_NEAR(norm(tr.position(t) - e), 0.0, 1e-6);
    CHECK_NEAR(norm(tr.velocity(t) - v), 0.0, 1e-4);
  }
  // Holds the end points outside the time span.
  CHECK_NEAR(norm(tr.position(-3) - s.front().pos), 0.0, 1e-9);
  CHECK_NEAR(norm(tr.position(99) - s.back().pos), 0.0, 1e-9);
}

TEST(trajectory_csv_loading) {
  const std::string path = "homesim_test_traj.csv";
  {
    std::ofstream f(path);
    f << "# comment\nt,lat,lon,height\n0,37.4275,-122.1697,30\n1,37.4276,-122.1697,30\n";
  }
  std::string err;
  auto tr = load_trajectory_csv(path, &err);
  CHECK(tr != nullptr);
  if (tr) {
    const Llh l = ecef_to_llh(tr->position(1.0));
    CHECK_NEAR(l.lat * kRadToDeg, 37.4276, 1e-9);
    CHECK_NEAR(l.height, 30.0, 1e-4);
  }
  {
    std::ofstream f(path);
    f << "time,a,b,c\n0,1,2,3\n";
  }
  CHECK(load_trajectory_csv(path, &err) == nullptr);
  CHECK(err.find("header") != std::string::npos);
  {
    std::ofstream f(path);
    f << "t,x,y,z\n1,0,0,0\n1,0,0,0\n";
  }
  CHECK(load_trajectory_csv(path, &err) == nullptr);
  std::remove(path.c_str());
}

TEST(receiver_clock_bias_and_drift) {
  ScenarioConfig a = base_config();
  ScenarioConfig b = base_config();
  b.rx_clock_bias = 1e-3;
  ScenarioConfig d = base_config();
  d.rx_clock_drift = 1e-6;  // 1 ppm fast
  Synthesizer sa(a, nav_data()), sb(b, nav_data()), sd(d, nav_data());
  CHECK(!sa.current().sats.empty());
  for (const auto& s : sa.current().sats) {
    const auto* sbias = find_prn(sb.current(), s.prn);
    const auto* sdrift = find_prn(sd.current(), s.prn);
    CHECK(sbias && sdrift);
    if (!sbias || !sdrift) continue;
    // Bias adds c*b to the pseudorange (geometry differs by range-rate * 1 ms, under 1 m).
    CHECK_NEAR(sbias->obs.pseudorange - s.obs.pseudorange, kSpeedOfLight * 1e-3, 1.0);
    // A fast receiver clock lowers the observed Doppler by drift * f_L1.
    CHECK_NEAR(sdrift->doppler_hz - s.doppler_hz, -1e-6 * kL1Freq, 0.5);
  }
}

TEST(ephemeris_handover_happens_at_frame_boundary) {
  ScenarioConfig cfg = base_config();
  // Toes in the file are every 2 h; the closest one changes from 10:00 to 12:00 at 11:00.
  parse_gps_time("2022/01/01,10:59:20", &cfg.start);
  cfg.duration = 75.0;
  Synthesizer probe(cfg, nav_data());
  CHECK(!probe.current().sats.empty());
  if (probe.current().sats.empty()) return;
  cfg.only_prns = {probe.current().sats.front().prn};

  Synthesizer synth(cfg, nav_data());
  std::set<int> iodes;
  double switch_sow = -1;
  int last_iode = -1;
  synth.set_truth_callback(0.0, [&](const TruthEpoch& e) {
    if (e.sats.empty()) return;
    const int iode = e.sats.front().iode;
    if (last_iode >= 0 && iode != last_iode && switch_sow < 0) switch_sow = e.gps_time.sow;
    last_iode = iode;
    iodes.insert(iode);
  });
  std::vector<float> buf(2 * 65536);
  while (synth.generate(buf.data(), 65536) > 0) {
  }
  CHECK(iodes.size() == 2);
  CHECK(switch_sow > 0);
  // Switch happens within the first 20 ms of satellite time in a frame. The signal arrives
  // ~65-90 ms after it was sent, so in receive time that is 60-120 ms after a 30 s boundary.
  const double into_frame = std::fmod(switch_sow, 30.0);
  CHECK(into_frame > 0.05 && into_frame < 0.13);
}
