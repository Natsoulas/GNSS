// homesim-gen: generates GPS L1 C/A complex baseband and writes it to a file, stdout, or an
// ADALM-Pluto transmitter.
//
// Example (file):
//   homesim-gen -e data/brdc0010.22n -t 2022/01/01,11:30:00 -l 37.4275,-122.1697,30
//               -d 60 -s 2.6e6 -f sc8 -o sim.bin
// Example (Pluto, cabled bench only; see README "RF safety"):
//   homesim-gen -e brdc.rnx -t now -l 37.4275,-122.1697,30 -d 600 --pluto --cabled
//               --ext-atten 50

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "homesim/constants.hpp"
#include "homesim/control_server.hpp"
#include "homesim/scenario_file.hpp"
#include "homesim/sink.hpp"
#include "homesim/synthesizer.hpp"
#include "homesim/trajectory.hpp"

using namespace homesim;

namespace {

void usage() {
  std::fprintf(stderr,
      "Usage: homesim-gen -e <rinex_nav> (-l <lat,lon,height> | --traj FILE) [options]\n"
      "       homesim-gen --scenario FILE.ini [options that override the file]\n"
      "Scenario:\n"
      "  --scenario FILE    load settings and timed events from an INI scenario file\n"
      "  --control PORT     accept live commands on 127.0.0.1:PORT (e.g. nc localhost 4600)\n"
      "  -e FILE      RINEX 2/3 GPS navigation file (broadcast ephemeris)\n"
      "  -l LAT,LON,H receiver position, degrees and meters (WGS-84)\n"
      "  --traj FILE  receiver trajectory CSV (header t,lat,lon,height or t,x,y,z)\n"
      "  --circle R,V drive a horizontal circle of radius R m at V m/s around -l\n"
      "  -t TIME      start, GPS time YYYY/MM/DD,hh:mm:ss, or 'now' (default: first toe)\n"
      "  -d SECONDS   duration (default 60)\n"
      "  -p PRNS      comma-separated PRN list to simulate (default: all in view)\n"
      "  -m DEG       elevation mask in degrees (default 5)\n"
      "  -c DBHZ      C/N0 at zenith in dB-Hz (default 47; horizon is 8 dB lower)\n"
      "  --clock-bias S     receiver clock offset at start, seconds (default 0)\n"
      "  --clock-drift PPM  receiver clock frequency error, ppm (default 0)\n"
      "  --no-iono --no-tropo --no-noise   disable model components\n"
      "  --seed N     noise seed (default 1)\n"
      "  --truth PREFIX     write PREFIX_rx.csv and PREFIX_obs.csv (truth, 10 Hz)\n"
      "Output:\n"
      "  -s RATE      sample rate in Hz (default 2.6e6)\n"
      "  -o FILE      output file, or '-' for stdout (default sim.bin)\n"
      "  -f FORMAT    sc8 (int8 I/Q), sc16 (int16 I/Q) or fc32 (float I/Q); default sc8\n"
      "  --realtime   pace file/stdout output at the sample rate\n"
      "  --threads N  rendering threads (default: hardware threads, max 8)\n"
      "ADALM-Pluto (conducted/cabled use only):\n"
      "  --pluto [URI]      transmit on a Pluto (default URI ip:192.168.2.1; e.g. usb:)\n"
      "  --cabled           required with --pluto: confirms SDR -> attenuators -> DC block ->\n"
      "                     receiver over coax, and no antenna on the TX port\n"
      "  --ext-atten DB     external attenuation between Pluto and receiver (default 50)\n"
      "  --rx-power DBM     power of a zenith satellite at the receiver input (default -128)\n"
      "  --tx-atten DB      set the Pluto TX attenuation directly (overrides the two above)\n"
      "  --pluto-fs-dbm DBM Pluto output for a full-scale tone at 0 dB atten (default 5)\n"
      "  --xo-correction HZ Pluto reference oscillator correction (default: unchanged)\n");
}

bool parse_triplet(const char* s, double* a, double* b, double* c) {
  return std::sscanf(s, "%lf,%lf,%lf", a, b, c) == 3;
}

GpsTime gps_now() {
  // Unix time -> GPS time: GPS epoch is 1980-01-06, and GPS is ahead of UTC by the leap
  // seconds accumulated since then (18 s since 2017-01-01).
  const double unix_s =
      std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  const double gps_s = unix_s - 315964800.0 + 18.0;
  GpsTime t;
  t.week = static_cast<int>(gps_s / kSecondsPerWeek);
  t.sow = gps_s - t.week * kSecondsPerWeek;
  return t;
}

// Bounded queue of sample chunks between the generator thread and the writer.
struct ChunkQueue {
  std::mutex m;
  std::condition_variable cv;
  std::deque<std::vector<float>> q;
  size_t capacity = 8;
  bool done = false;

  void push(std::vector<float>&& v) {
    std::unique_lock<std::mutex> lk(m);
    cv.wait(lk, [&] { return q.size() < capacity; });
    q.push_back(std::move(v));
    cv.notify_all();
  }
  // Returns false when the producer has finished and the queue is empty.
  bool pop(std::vector<float>* out, bool* waited) {
    std::unique_lock<std::mutex> lk(m);
    *waited = q.empty() && !done;
    cv.wait(lk, [&] { return !q.empty() || done; });
    if (q.empty()) return false;
    *out = std::move(q.front());
    q.pop_front();
    cv.notify_all();
    return true;
  }
  void finish() {
    std::lock_guard<std::mutex> lk(m);
    done = true;
    cv.notify_all();
  }
};

}  // namespace

int main(int argc_in, char** argv_in) {
  // Expand --scenario files in place so later flags override the file's settings.
  std::vector<std::string> args{argv_in[0]};
  std::vector<std::pair<double, Command>> events;
  for (int i = 1; i < argc_in; ++i) {
    if (std::strcmp(argv_in[i], "--scenario") == 0) {
      if (i + 1 >= argc_in) {
        usage();
        return 2;
      }
      ScenarioFile sf;
      std::string serr;
      if (!load_scenario_file(argv_in[++i], &sf, &serr)) {
        std::fprintf(stderr, "error: %s\n", serr.c_str());
        return 2;
      }
      args.insert(args.end(), sf.args.begin(), sf.args.end());
      events.insert(events.end(), sf.events.begin(), sf.events.end());
    } else {
      args.push_back(argv_in[i]);
    }
  }
  std::vector<char*> argv_vec;
  for (auto& a : args) argv_vec.push_back(a.data());
  const int argc = static_cast<int>(argv_vec.size());
  char** argv = argv_vec.data();
  int control_port = -1;

  std::string rinex, out_path = "sim.bin", format = "sc8", time_str;
  ScenarioConfig cfg;
  cfg.threads = std::max(1u, std::min(8u, std::thread::hardware_concurrency()));
  Llh receiver;
  bool have_pos = false, circle = false, realtime = false;
  std::string traj_path, truth_prefix;
  double circle_r = 0, circle_v = 0;
  bool use_pluto = false, cabled = false, noise_set = false;
  PlutoConfig pluto;
  double ext_atten = 50.0, rx_power = -128.0, pluto_fs_dbm = 5.0, tx_atten = -1.0;

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> const char* {
      if (i + 1 >= argc) {
        usage();
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "-e") rinex = next();
    else if (a == "-o") out_path = next();
    else if (a == "-f") format = next();
    else if (a == "-t") time_str = next();
    else if (a == "-d") cfg.duration = std::atof(next());
    else if (a == "-s") cfg.sample_rate = std::atof(next());
    else if (a == "-m") cfg.elevation_mask_deg = std::atof(next());
    else if (a == "-c") {
      cfg.cn0_zenith_dbhz = std::atof(next());
      cfg.cn0_horizon_dbhz = cfg.cn0_zenith_dbhz - 8.0;
    } else if (a == "--seed") cfg.seed = std::strtoull(next(), nullptr, 10);
    else if (a == "--traj") traj_path = next();
    else if (a == "--truth") truth_prefix = next();
    else if (a == "--clock-bias") cfg.rx_clock_bias = std::atof(next());
    else if (a == "--clock-drift") cfg.rx_clock_drift = std::atof(next()) * 1e-6;
    else if (a == "--circle") {
      if (std::sscanf(next(), "%lf,%lf", &circle_r, &circle_v) != 2) {
        std::fprintf(stderr, "bad --circle value\n");
        return 2;
      }
      circle = true;
    } else if (a == "--no-iono") cfg.iono = false;
    else if (a == "--no-tropo") cfg.tropo = false;
    else if (a == "--no-noise") { cfg.noise = false; noise_set = true; }
    else if (a == "--realtime") realtime = true;
    else if (a == "--control") control_port = std::atoi(next());
    else if (a == "--threads") cfg.threads = std::max(1, std::atoi(next()));
    else if (a == "--pluto") {
      use_pluto = true;
      if (i + 1 < argc && argv[i + 1][0] != '-') pluto.uri = argv[++i];
    } else if (a == "--cabled") cabled = true;
    else if (a == "--ext-atten") ext_atten = std::atof(next());
    else if (a == "--rx-power") rx_power = std::atof(next());
    else if (a == "--tx-atten") tx_atten = std::atof(next());
    else if (a == "--pluto-fs-dbm") pluto_fs_dbm = std::atof(next());
    else if (a == "--xo-correction") pluto.xo_correction_hz = std::atoll(next());
    else if (a == "-p") {
      std::stringstream ss(next());
      std::string tok;
      while (std::getline(ss, tok, ',')) cfg.only_prns.push_back(std::atoi(tok.c_str()));
    } else if (a == "-l") {
      double lat, lon, h;
      if (!parse_triplet(next(), &lat, &lon, &h)) {
        std::fprintf(stderr, "bad -l value\n");
        return 2;
      }
      receiver = {lat * kDegToRad, lon * kDegToRad, h};
      have_pos = true;
    } else if (a == "-h" || a == "--help") {
      usage();
      return 0;
    } else {
      std::fprintf(stderr, "unknown option %s\n", a.c_str());
      usage();
      return 2;
    }
  }
  if (rinex.empty() || (!have_pos && traj_path.empty()) || (circle && !have_pos)) {
    usage();
    return 2;
  }
  SampleFormat fmt;
  if (!parse_sample_format(format, &fmt)) {
    std::fprintf(stderr, "unknown format %s\n", format.c_str());
    return 2;
  }
  if (use_pluto && !cabled) {
    std::fprintf(stderr,
                 "Refusing to transmit without --cabled.\n"
                 "Transmitting on GNSS frequencies over the air is illegal almost everywhere and can\n"
                 "disrupt aviation and emergency services. Connect Pluto TX -> 40-60 dB of fixed\n"
                 "attenuators -> DC block -> receiver antenna input with coax, never attach an\n"
                 "antenna to the TX port, then add --cabled.\n");
    return 2;
  }

  if (!traj_path.empty()) {
    std::string terr;
    cfg.trajectory = load_trajectory_csv(traj_path, &terr);
    if (!cfg.trajectory) {
      std::fprintf(stderr, "error: %s\n", terr.c_str());
      return 1;
    }
  } else if (circle) {
    cfg.trajectory = std::make_shared<CircleTrajectory>(receiver, circle_r, circle_v);
  } else {
    cfg.trajectory = std::make_shared<StaticTrajectory>(receiver);
  }

  NavData nav;
  std::string err;
  if (!read_rinex_nav(rinex, &nav, &err)) {
    std::fprintf(stderr, "error: %s\n", err.c_str());
    return 1;
  }
  if (time_str.empty()) {
    cfg.start = nav.ephemerides.front().toe;
  } else if (time_str == "now") {
    cfg.start = gps_now();
  } else if (!parse_gps_time(time_str, &cfg.start)) {
    std::fprintf(stderr, "bad -t value (want YYYY/MM/DD,hh:mm:ss or now)\n");
    return 2;
  }

  // Scaling. For files, simulator units are set so the added noise has sigma = 1 and the
  // sink scales it to leave headroom. Over RF the receiver supplies its own thermal noise, so
  // noise is off by default and the absolute level is set by the attenuators.
  std::unique_ptr<SampleSink> sink;
  cfg.noise_sigma = 1.0;
  if (use_pluto) {
    if (!noise_set) cfg.noise = false;
    pluto.sample_rate = cfg.sample_rate;
    pluto.rf_bandwidth = std::min(cfg.sample_rate, 2.5e6);
    const double a_max = std::sqrt(std::pow(10.0, cfg.cn0_zenith_dbhz / 10.0) * 2.0 / cfg.sample_rate);
    // Worst case all channels add in phase: keep that at 90% of the 12-bit full scale.
    pluto.scale = static_cast<float>(0.9 * 2047.0 / (cfg.max_channels * a_max));
    const double sat_dbfs = 20.0 * std::log10(a_max * pluto.scale / 2047.0);
    if (tx_atten >= 0) {
      pluto.attenuation_db = tx_atten;
    } else {
      pluto.attenuation_db = pluto_fs_dbm + sat_dbfs - ext_atten - rx_power;
    }
    if (pluto.attenuation_db < 0 || pluto.attenuation_db > 89.75) {
      std::fprintf(stderr,
                   "error: needed TX attenuation %.1f dB is outside 0..89.75 dB; change --ext-atten\n",
                   pluto.attenuation_db);
      return 2;
    }
    pluto.attenuation_db = std::round(pluto.attenuation_db * 4.0) / 4.0;  // 0.25 dB steps
    std::fprintf(stderr,
                 "Pluto: zenith satellite at %.1f dBFS, TX attenuation %.2f dB, ~%.1f dBm at the\n"
                 "       receiver after %.0f dB external attenuation (uncalibrated estimate)\n",
                 sat_dbfs, pluto.attenuation_db,
                 pluto_fs_dbm + sat_dbfs - pluto.attenuation_db - ext_atten, ext_atten);
    if (ext_atten < 30.0)
      std::fprintf(stderr, "warning: less than 30 dB of external attenuation; check your setup\n");
    sink = make_pluto_sink(pluto, &err);
    if (!sink) {
      std::fprintf(stderr, "error: %s\n", err.c_str());
      return 1;
    }
  } else {
    float scale = 1.0f;
    if (fmt == SampleFormat::kSc8) scale = 24.0f;
    else if (fmt == SampleFormat::kSc16) scale = 512.0f;
    auto fs = std::make_unique<FileSink>(out_path, fmt, scale);
    if (!fs->ok()) {
      std::fprintf(stderr, "error: cannot open %s\n", out_path.c_str());
      return 1;
    }
    sink = std::move(fs);
  }

  Synthesizer synth(cfg, nav);
  std::fprintf(stderr, "Start %s, %zu satellites in view:\n", cfg.start.to_string().c_str(),
               synth.current().sats.size());
  std::fprintf(stderr, "  PRN   az(deg)  el(deg)  pseudorange(m)  doppler(Hz)  C/N0  iono(m) tropo(m)\n");
  for (const auto& c : synth.current().sats) {
    std::fprintf(stderr, "  %3d  %7.1f  %7.1f  %14.3f  %11.1f  %4.1f  %6.2f  %6.2f\n", c.prn,
                 c.obs.az_deg, c.obs.el_deg, c.obs.pseudorange, c.doppler_hz, c.cn0_dbhz,
                 c.obs.iono_m, c.obs.tropo_m);
  }
  if (synth.current().sats.empty()) {
    std::fprintf(stderr, "error: no satellites in view (check time vs. ephemeris file)\n");
    return 1;
  }

  std::unique_ptr<FILE, int (*)(FILE*)> rx_csv(nullptr, std::fclose), obs_csv(nullptr, std::fclose);
  if (!truth_prefix.empty()) {
    rx_csv.reset(std::fopen((truth_prefix + "_rx.csv").c_str(), "w"));
    obs_csv.reset(std::fopen((truth_prefix + "_obs.csv").c_str(), "w"));
    if (!rx_csv || !obs_csv) {
      std::fprintf(stderr, "error: cannot write truth files with prefix %s\n", truth_prefix.c_str());
      return 1;
    }
    std::fprintf(rx_csv.get(), "rx_time,gps_week,gps_sow,x,y,z,vx,vy,vz,lat,lon,height,clock_bias\n");
    std::fprintf(obs_csv.get(),
                 "rx_time,gps_week,gps_sow,prn,iode,az,el,range,pseudorange,carrier_range,doppler,cn0,"
                 "sat_clock_bias,iono,tropo\n");
    synth.set_truth_callback(0.1, [&](const TruthEpoch& e) {
      const Llh l = ecef_to_llh(e.rx_pos);
      std::fprintf(rx_csv.get(), "%.3f,%d,%.9f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.9f,%.9f,%.4f,%.12e\n",
                   e.rx_time, e.gps_time.week, e.gps_time.sow, e.rx_pos[0], e.rx_pos[1], e.rx_pos[2],
                   e.rx_vel[0], e.rx_vel[1], e.rx_vel[2], l.lat * kRadToDeg, l.lon * kRadToDeg,
                   l.height, e.rx_clock_bias);
      for (const auto& s : e.sats) {
        std::fprintf(obs_csv.get(),
                     "%.3f,%d,%.9f,%d,%d,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.2f,%.12e,%.4f,%.4f\n",
                     e.rx_time, e.gps_time.week, e.gps_time.sow, s.prn, s.iode, s.obs.az_deg,
                     s.obs.el_deg, s.obs.geometric_range, s.obs.pseudorange, s.obs.carrier_range,
                     s.doppler_hz, s.cn0_dbhz, s.obs.sat_clock_bias, s.obs.iono_m, s.obs.tropo_m);
      }
    });
  }

  for (const auto& ev : events) synth.schedule(ev.first, ev.second);
  if (!events.empty()) std::fprintf(stderr, "Scheduled %zu scenario events\n", events.size());
  ControlServer control(synth);
  if (control_port >= 0) {
    if (!control.start(control_port, &err)) {
      std::fprintf(stderr, "error: %s\n", err.c_str());
      return 1;
    }
    std::fprintf(stderr, "Control port listening on 127.0.0.1:%d\n", control.port());
  }

  // Generator thread -> bounded queue -> writer (this thread).
  const size_t chunk = 1 << 16;
  ChunkQueue queue;
  std::thread producer([&] {
    while (true) {
      std::vector<float> buf(2 * chunk);
      const size_t n = synth.generate(buf.data(), chunk);
      if (n == 0) break;
      buf.resize(2 * n);
      queue.push(std::move(buf));
    }
    queue.finish();
  });

  std::fprintf(stderr, "Output: %s\n", sink->describe().c_str());
  const auto t_start = std::chrono::steady_clock::now();
  uint64_t written = 0, last_report = 0, underruns = 0;
  bool ok = true, primed = false;
  std::vector<float> buf;
  bool waited = false;
  while (queue.pop(&buf, &waited)) {
    if (waited && primed) ++underruns;
    primed = true;
    const size_t n = buf.size() / 2;
    if (!sink->write(buf.data(), n)) {
      std::fprintf(stderr, "\nerror: write failed\n");
      ok = false;
      break;
    }
    written += n;
    if (realtime && !sink->paced()) {
      std::this_thread::sleep_until(t_start + std::chrono::duration<double>(written / cfg.sample_rate));
    }
    if (written - last_report >= static_cast<uint64_t>(cfg.sample_rate * 5)) {
      std::fprintf(stderr, "\r  %.1f / %.1f s", written / cfg.sample_rate, cfg.duration);
      last_report = written;
    }
  }
  if (!ok) {
    // Drain the producer so it can exit.
    while (queue.pop(&buf, &waited)) {
    }
  }
  producer.join();
  sink->finish();
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
  std::fprintf(stderr, "\r  %.1f / %.1f s\nDone: %s, %.3f Msps, %.1f s in %.1f s wall (%.2fx real time).\n",
               written / cfg.sample_rate, cfg.duration, sink->describe().c_str(),
               cfg.sample_rate / 1e6, written / cfg.sample_rate, wall,
               (written / cfg.sample_rate) / std::max(wall, 1e-9));
  std::fprintf(stderr, "Clipped values: %llu\n", static_cast<unsigned long long>(sink->clipped()));
  if (sink->paced() && underruns > 0)
    std::fprintf(stderr, "warning: generator fell behind the hardware %llu times (gaps in the signal); "
                 "lower -s or the satellite count, or use more --threads\n",
                 static_cast<unsigned long long>(underruns));
  return ok ? 0 : 1;
}
