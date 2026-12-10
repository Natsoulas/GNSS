#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <thread>

#include "homesim/commands.hpp"
#include "homesim/control_server.hpp"
#include "homesim/scenario_file.hpp"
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

ScenarioConfig small_config() {
  ScenarioConfig cfg;
  parse_gps_time("2022/01/01,11:30:00", &cfg.start);
  cfg.trajectory = std::make_shared<StaticTrajectory>(Llh{0.6532, -2.1323, 30.0});
  cfg.sample_rate = 2e5;
  cfg.duration = 3.0;
  cfg.noise = false;
  return cfg;
}

void run_for(Synthesizer& s, double seconds, double fs) {
  std::vector<float> buf(2 * 4096);
  size_t left = static_cast<size_t>(seconds * fs);
  while (left > 0) {
    const size_t n = s.generate(buf.data(), std::min<size_t>(left, 4096));
    if (n == 0) break;
    left -= n;
  }
}

const TruthEpoch::Sat* find(const TruthEpoch& e, int prn) {
  for (const auto& s : e.sats)
    if (s.prn == prn) return &s;
  return nullptr;
}

}  // namespace

TEST(command_parsing) {
  Command c;
  std::string err;
  CHECK(parse_command("power 5 -10", &c, &err) && c.type == Command::Type::kPower && c.prn == 5 &&
        c.value == -10);
  CHECK(parse_command("power all 3  # comment", &c, &err) && c.prn == 0 && c.value == 3);
  CHECK(parse_command("disable 12", &c, &err) && c.type == Command::Type::kDisable && c.prn == 12);
  CHECK(parse_command("enable all", &c, &err) && c.type == Command::Type::kEnable && c.prn == 0);
  CHECK(parse_command("offset 7 150 2.5", &c, &err) && c.type == Command::Type::kOffset &&
        c.value == 150 && c.rate == 2.5);
  CHECK(parse_command("offset 7 -20", &c, &err) && c.rate == 0);
  CHECK(parse_command("status", &c, &err) && c.type == Command::Type::kStatus);
  CHECK(!parse_command("power 33 1", &c, &err));
  CHECK(!parse_command("power 5", &c, &err));
  CHECK(!parse_command("power 5 99", &c, &err));
  CHECK(!parse_command("jam everything", &c, &err));
  CHECK(!parse_command("offset 4 abc", &c, &err));
  CHECK(!parse_command("", &c, &err));
}

TEST(scenario_file_parsing) {
  const std::string dir = "homesim_test_scen";
  std::filesystem::create_directories(dir);
  const std::string path = dir + "/s.ini";
  {
    std::ofstream f(path);
    f << "# test scenario\n[scenario]\nephemeris = nav.rnx\nstart = 2022/01/01,11:30:00\n"
         "duration = 30\n[receiver]\nposition = 1,2,3\n[signal]\niono = false\nnoise = true\n"
         "[output]\nfile = /tmp/x.bin\nrealtime = yes\n[events]\n20 = disable 5\n"
         "10.5 = power all -3\n";
  }
  ScenarioFile sf;
  std::string err;
  CHECK(load_scenario_file(path, &sf, &err));
  const std::vector<std::string> want = {"-e", dir + "/nav.rnx", "-t", "2022/01/01,11:30:00",
                                         "-d", "30", "-l", "1,2,3", "--no-iono",
                                         "-o", "/tmp/x.bin", "--realtime"};
  CHECK(sf.args == want);
  CHECK(sf.events.size() == 2);
  if (sf.events.size() == 2) {
    CHECK(sf.events[0].first == 10.5 && sf.events[0].second.type == Command::Type::kPower);
    CHECK(sf.events[1].first == 20 && sf.events[1].second.type == Command::Type::kDisable);
  }
  {
    std::ofstream f(path);
    f << "[receiver]\nspeed = 3\n";
  }
  ScenarioFile bad;
  CHECK(!load_scenario_file(path, &bad, &err));
  CHECK(err.find("unknown key") != std::string::npos);
  {
    std::ofstream f(path);
    f << "[events]\nsoon = disable 3\n";
  }
  ScenarioFile bad2;
  CHECK(!load_scenario_file(path, &bad2, &err));
  std::filesystem::remove_all(dir);
}

TEST(power_disable_and_offset_commands) {
  const ScenarioConfig cfg = small_config();
  Synthesizer ref(cfg, nav_data()), s(cfg, nav_data());
  CHECK(s.current().sats.size() >= 3);
  if (s.current().sats.size() < 3) return;
  const int p0 = s.current().sats[0].prn, p1 = s.current().sats[1].prn, p2 = s.current().sats[2].prn;
  const double cn0 = s.current().sats[0].cn0_dbhz;

  Command c;
  parse_command("power " + std::to_string(p0) + " -10", &c, nullptr);
  s.submit(c);
  parse_command("disable " + std::to_string(p1), &c, nullptr);
  s.submit(c);
  parse_command("offset " + std::to_string(p2) + " 100 10", &c, nullptr);
  s.submit(c);
  run_for(s, 0.02, cfg.sample_rate);
  run_for(ref, 0.02, cfg.sample_rate);
  CHECK(find(s.current(), p1) == nullptr);
  const auto* a = find(s.current(), p0);
  CHECK(a && std::fabs(a->cn0_dbhz - (cn0 - 10)) < 0.1);

  run_for(s, 1.0, cfg.sample_rate);
  run_for(ref, 1.0, cfg.sample_rate);
  const auto* o = find(s.current(), p2);
  const auto* r = find(ref.current(), p2);
  CHECK(o && r);
  // Offset applied at rx_time 0 (first block), so after ~1.01 s: 100 + 10 * 1.01 m.
  if (o && r) CHECK_NEAR(o->obs.pseudorange - r->obs.pseudorange, 100 + 10 * (s.current().rx_time), 1e-3);

  parse_command("enable " + std::to_string(p1), &c, nullptr);
  s.submit(c);
  run_for(s, 0.02, cfg.sample_rate);
  CHECK(find(s.current(), p1) != nullptr);
}

TEST(scheduled_events_fire_at_their_time) {
  const ScenarioConfig cfg = small_config();
  Synthesizer s(cfg, nav_data());
  const int prn = s.current().sats.front().prn;
  Command c;
  parse_command("disable " + std::to_string(prn), &c, nullptr);
  s.schedule(0.5, c);
  run_for(s, 0.45, cfg.sample_rate);
  CHECK(find(s.current(), prn) != nullptr);
  run_for(s, 0.1, cfg.sample_rate);
  CHECK(find(s.current(), prn) == nullptr);
}

TEST(control_server_round_trip) {
  ScenarioConfig cfg = small_config();
  Synthesizer s(cfg, nav_data());
  ControlServer server(s);
  std::string err;
  CHECK(server.start(0, &err));
  if (server.port() == 0) return;

  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(static_cast<uint16_t>(server.port()));
  CHECK(::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
  const std::string msg = "power all -6\nbogus\nstatus\nquit\n";
  ::send(fd, msg.data(), msg.size(), 0);
  std::string reply;
  char buf[1024];
  ssize_t n;
  while ((n = ::recv(fd, buf, sizeof(buf), 0)) > 0) reply.append(buf, static_cast<size_t>(n));
  ::close(fd);
  CHECK(reply.find("OK\n") == 0);
  CHECK(reply.find("ERR unknown command 'bogus'") != std::string::npos);
  CHECK(reply.find("satellites") != std::string::npos);

  // The power command is applied at the next block.
  const double before = s.current().sats.front().cn0_dbhz;
  run_for(s, 0.02, cfg.sample_rate);
  CHECK_NEAR(s.current().sats.front().cn0_dbhz, before - 6, 0.2);
  server.stop();
}
