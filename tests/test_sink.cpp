#include <cstdio>
#include <fstream>
#include <iterator>
#include <thread>
#include <vector>

#include "homesim/constants.hpp"
#include "homesim/sink.hpp"
#include "homesim/synthesizer.hpp"
#include "testing.hpp"

using namespace homesim;

TEST(quantize_rounds_and_clips) {
  const float in[4] = {0.4f, -0.6f, 200.0f, -300.0f};
  int8_t o8[4];
  uint64_t clipped = 0;
  quantize_sc8(in, 2, 1.0f, o8, &clipped);
  CHECK(o8[0] == 0 && o8[1] == -1 && o8[2] == 127 && o8[3] == -127);
  CHECK(clipped == 2);
  int16_t o16[4];
  clipped = 0;
  quantize_sc16(in, 2, 10.0f, 2047, o16, &clipped);
  CHECK(o16[0] == 4 && o16[1] == -6 && o16[2] == 2000 && o16[3] == -2047);
  CHECK(clipped == 1);
}

TEST(file_sink_writes_expected_bytes) {
  const std::string path = "homesim_test_sink.bin";
  {
    FileSink s(path, SampleFormat::kSc16, 2.0f);
    CHECK(s.ok());
    const float in[4] = {1.0f, -2.0f, 3.0f, -4.0f};
    CHECK(s.write(in, 2));
  }
  std::ifstream f(path, std::ios::binary);
  std::vector<char> bytes((std::istreambuf_iterator<char>(f)), {});
  CHECK(bytes.size() == 8);
  const int16_t* v = reinterpret_cast<const int16_t*>(bytes.data());
  CHECK(v[0] == 2 && v[1] == -4 && v[2] == 6 && v[3] == -8);
  std::remove(path.c_str());
}

TEST(threaded_rendering_matches_single_thread) {
  NavData nav;
  std::string err;
  CHECK(read_rinex_nav(HOMESIM_DATA_DIR "/brdc0010.22n", &nav, &err));
  ScenarioConfig cfg;
  parse_gps_time("2022/01/01,11:30:00", &cfg.start);
  cfg.trajectory = std::make_shared<StaticTrajectory>(Llh{0.65, -2.13, 30.0});
  cfg.sample_rate = 2.6e6;
  cfg.duration = 0.05;
  cfg.noise = false;
  ScenarioConfig cfg4 = cfg;
  cfg4.threads = 4;
  Synthesizer a(cfg, nav), b(cfg4, nav);
  const size_t n = 130000;
  std::vector<float> ba(2 * n), bb(2 * n);
  CHECK(a.generate(ba.data(), n) == n);
  CHECK(b.generate(bb.data(), n) == n);
  double max_diff = 0;
  for (size_t i = 0; i < 2 * n; ++i) max_diff = std::max(max_diff, std::fabs(double(ba[i]) - bb[i]));
  CHECK(max_diff < 1e-4);  // only float summation order differs
}

TEST(pluto_stub_reports_unsupported_without_libiio) {
  if (pluto_supported()) return;  // real hardware path is exercised on the bench
  std::string err;
  CHECK(make_pluto_sink(PlutoConfig{}, &err) == nullptr);
  CHECK(!err.empty());
}
