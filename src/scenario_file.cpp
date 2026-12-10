#include "homesim/scenario_file.hpp"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <map>

namespace homesim {

namespace {

std::string trim(const std::string& s) {
  const size_t a = s.find_first_not_of(" \t\r");
  if (a == std::string::npos) return "";
  const size_t b = s.find_last_not_of(" \t\r");
  return s.substr(a, b - a + 1);
}

std::string strip_comment(const std::string& s) {
  const size_t p = s.find_first_of("#;");
  return p == std::string::npos ? s : s.substr(0, p);
}

bool is_true(const std::string& v) { return v == "true" || v == "yes" || v == "on" || v == "1"; }
bool is_false(const std::string& v) { return v == "false" || v == "no" || v == "off" || v == "0"; }

struct KeySpec {
  const char* flag;
  enum Kind { kValue, kPath, kSwitch, kInverseSwitch, kOptionalValue } kind;
};

// section.key -> command-line flag.
const std::map<std::string, KeySpec>& key_table() {
  static const std::map<std::string, KeySpec> t = {
      {"scenario.ephemeris", {"-e", KeySpec::kPath}},
      {"scenario.start", {"-t", KeySpec::kValue}},
      {"scenario.duration", {"-d", KeySpec::kValue}},
      {"receiver.position", {"-l", KeySpec::kValue}},
      {"receiver.trajectory", {"--traj", KeySpec::kPath}},
      {"receiver.circle", {"--circle", KeySpec::kValue}},
      {"receiver.clock_bias", {"--clock-bias", KeySpec::kValue}},
      {"receiver.clock_drift_ppm", {"--clock-drift", KeySpec::kValue}},
      {"signal.cn0_zenith", {"-c", KeySpec::kValue}},
      {"signal.elevation_mask", {"-m", KeySpec::kValue}},
      {"signal.prns", {"-p", KeySpec::kValue}},
      {"signal.iono", {"--no-iono", KeySpec::kInverseSwitch}},
      {"signal.tropo", {"--no-tropo", KeySpec::kInverseSwitch}},
      {"signal.noise", {"--no-noise", KeySpec::kInverseSwitch}},
      {"signal.seed", {"--seed", KeySpec::kValue}},
      {"output.file", {"-o", KeySpec::kPath}},
      {"output.format", {"-f", KeySpec::kValue}},
      {"output.sample_rate", {"-s", KeySpec::kValue}},
      {"output.truth", {"--truth", KeySpec::kPath}},
      {"output.realtime", {"--realtime", KeySpec::kSwitch}},
      {"output.threads", {"--threads", KeySpec::kValue}},
      {"pluto.uri", {"--pluto", KeySpec::kValue}},
      {"pluto.cabled", {"--cabled", KeySpec::kSwitch}},
      {"pluto.ext_atten", {"--ext-atten", KeySpec::kValue}},
      {"pluto.rx_power", {"--rx-power", KeySpec::kValue}},
      {"pluto.tx_atten", {"--tx-atten", KeySpec::kValue}},
      {"pluto.fs_dbm", {"--pluto-fs-dbm", KeySpec::kValue}},
      {"pluto.xo_correction", {"--xo-correction", KeySpec::kValue}},
      {"control.port", {"--control", KeySpec::kValue}},
  };
  return t;
}

}  // namespace

bool load_scenario_file(const std::string& path, ScenarioFile* out, std::string* error) {
  std::ifstream in(path);
  if (!in) {
    if (error) *error = "cannot open " + path;
    return false;
  }
  const size_t slash = path.find_last_of('/');
  const std::string dir = slash == std::string::npos ? "" : path.substr(0, slash + 1);
  auto resolve = [&](const std::string& p) {
    if (p.empty() || p[0] == '/' || p == "-" || dir.empty()) return p;
    return dir + p;
  };

  std::string line, section;
  int line_no = 0;
  auto fail = [&](const std::string& msg) {
    if (error) *error = path + ":" + std::to_string(line_no) + ": " + msg;
    return false;
  };
  while (std::getline(in, line)) {
    ++line_no;
    const std::string s = trim(strip_comment(line));
    if (s.empty()) continue;
    if (s.front() == '[') {
      if (s.back() != ']') return fail("bad section header");
      section = trim(s.substr(1, s.size() - 2));
      continue;
    }
    const size_t eq = s.find('=');
    if (eq == std::string::npos) return fail("expected key = value");
    const std::string key = trim(s.substr(0, eq));
    const std::string value = trim(s.substr(eq + 1));

    if (section == "events") {
      char* end = nullptr;
      const double t = std::strtod(key.c_str(), &end);
      if (!end || *end != '\0' || t < 0) return fail("event key must be a time in seconds");
      Command c;
      std::string cerr;
      if (!parse_command(value, &c, &cerr)) return fail(cerr);
      if (c.type == Command::Type::kStatus || c.type == Command::Type::kHelp)
        return fail("status/help are not scenario events");
      out->events.push_back({t, c});
      continue;
    }

    const auto it = key_table().find(section + "." + key);
    if (it == key_table().end()) return fail("unknown key '" + key + "' in [" + section + "]");
    const KeySpec& k = it->second;
    switch (k.kind) {
      case KeySpec::kValue:
      case KeySpec::kOptionalValue:
        out->args.push_back(k.flag);
        out->args.push_back(value);
        break;
      case KeySpec::kPath:
        out->args.push_back(k.flag);
        out->args.push_back(resolve(value));
        break;
      case KeySpec::kSwitch:
        if (is_true(value)) out->args.push_back(k.flag);
        else if (!is_false(value)) return fail("expected true or false");
        break;
      case KeySpec::kInverseSwitch:
        if (is_false(value)) out->args.push_back(k.flag);
        else if (!is_true(value)) return fail("expected true or false");
        break;
    }
  }
  std::stable_sort(out->events.begin(), out->events.end(),
                   [](const auto& a, const auto& b) { return a.first < b.first; });
  return true;
}

}  // namespace homesim
