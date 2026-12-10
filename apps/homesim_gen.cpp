// homesim-gen: writes a complex baseband IQ file of GPS L1 C/A signals for a static receiver.
//
// Example:
//   homesim-gen -e data/brdc0010.22n -t 2022/01/01,11:30:00 -l 37.4275,-122.1697,30
//               -d 60 -s 2.6e6 -f sc8 -o sim.bin

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "homesim/constants.hpp"
#include "homesim/synthesizer.hpp"
#include "homesim/trajectory.hpp"

using namespace homesim;

namespace {

void usage() {
  std::fprintf(stderr,
               "Usage: homesim-gen -e <rinex_nav> -l <lat,lon,height> [options]\n"
               "  -e FILE      RINEX 2/3 GPS navigation file (broadcast ephemeris)\n"
               "  -l LAT,LON,H receiver position, degrees and meters (WGS-84)\n"
               "  --traj FILE  receiver trajectory CSV (header t,lat,lon,height or t,x,y,z)\n"
               "  --circle R,V drive a horizontal circle of radius R m at V m/s around -l\n"
               "  --clock-bias S     receiver clock offset at start, seconds (default 0)\n"
               "  --clock-drift PPM  receiver clock frequency error, ppm (default 0)\n"
               "  --truth PREFIX     write PREFIX_rx.csv and PREFIX_obs.csv (truth, 10 Hz)\n"
               "  -t TIME      start time as GPS time, YYYY/MM/DD,hh:mm:ss (default: first toe)\n"
               "  -d SECONDS   duration (default 60)\n"
               "  -s RATE      sample rate in Hz (default 2.6e6)\n"
               "  -f FORMAT    sc8 (int8 I/Q), sc16 (int16 I/Q) or fc32 (float I/Q); default sc8\n"
               "  -o FILE      output file (default sim.bin)\n"
               "  -p PRNS      comma-separated PRN list to simulate (default: all in view)\n"
               "  -m DEG       elevation mask in degrees (default 5)\n"
               "  -c DBHZ      C/N0 at zenith in dB-Hz (default 47; horizon is 8 dB lower)\n"
               "  --no-iono --no-tropo --no-noise   disable model components\n"
               "  --seed N     noise seed (default 1)\n");
}

bool parse_triplet(const char* s, double* a, double* b, double* c) {
  return std::sscanf(s, "%lf,%lf,%lf", a, b, c) == 3;
}

}  // namespace

int main(int argc, char** argv) {
  std::string rinex, out_path = "sim.bin", format = "sc8", time_str;
  ScenarioConfig cfg;
  Llh receiver;
  bool have_pos = false;
  std::string traj_path, truth_prefix;
  double circle_r = 0, circle_v = 0;
  bool circle = false;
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
    }
    else if (a == "--no-iono") cfg.iono = false;
    else if (a == "--no-tropo") cfg.tropo = false;
    else if (a == "--no-noise") cfg.noise = false;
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
  if (format != "sc8" && format != "sc16" && format != "fc32") {
    std::fprintf(stderr, "unknown format %s\n", format.c_str());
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
  } else if (!parse_gps_time(time_str, &cfg.start)) {
    std::fprintf(stderr, "bad -t value (want YYYY/MM/DD,hh:mm:ss)\n");
    return 2;
  }

  // Output scaling: noise sigma in output units, leaving headroom for the signals and peaks.
  double scale = 1.0;
  if (format == "sc8") scale = 24.0;
  else if (format == "sc16") scale = 512.0;
  cfg.noise_sigma = scale;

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

  std::unique_ptr<FILE, int (*)(FILE*)> fp(std::fopen(out_path.c_str(), "wb"), std::fclose);
  if (!fp) {
    std::fprintf(stderr, "error: cannot open %s\n", out_path.c_str());
    return 1;
  }
  const size_t chunk = 1 << 16;
  std::vector<float> buf(2 * chunk);
  std::vector<int8_t> b8(2 * chunk);
  std::vector<int16_t> b16(2 * chunk);
  size_t clipped = 0;
  uint64_t last_report = 0;
  while (true) {
    const size_t n = synth.generate(buf.data(), chunk);
    if (n == 0) break;
    if (format == "fc32") {
      std::fwrite(buf.data(), sizeof(float), 2 * n, fp.get());
    } else if (format == "sc8") {
      for (size_t i = 0; i < 2 * n; ++i) {
        float v = std::nearbyint(buf[i]);
        if (v > 127.f) { v = 127.f; ++clipped; }
        if (v < -127.f) { v = -127.f; ++clipped; }
        b8[i] = static_cast<int8_t>(v);
      }
      std::fwrite(b8.data(), 1, 2 * n, fp.get());
    } else {
      for (size_t i = 0; i < 2 * n; ++i) {
        float v = std::nearbyint(buf[i]);
        if (v > 32767.f) { v = 32767.f; ++clipped; }
        if (v < -32767.f) { v = -32767.f; ++clipped; }
        b16[i] = static_cast<int16_t>(v);
      }
      std::fwrite(b16.data(), sizeof(int16_t), 2 * n, fp.get());
    }
    const uint64_t done = synth.samples_generated();
    if (done - last_report >= static_cast<uint64_t>(cfg.sample_rate * 5) ||
        done == synth.total_samples()) {
      std::fprintf(stderr, "\r  %.1f / %.1f s", done / cfg.sample_rate, cfg.duration);
      last_report = done;
    }
  }
  std::fprintf(stderr, "\nWrote %s (%s, %.3f Msps). Clipped values: %zu\n", out_path.c_str(),
               format.c_str(), cfg.sample_rate / 1e6, clipped);
  return 0;
}
