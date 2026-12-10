#include "homesim/commands.hpp"

#include <cstdlib>
#include <sstream>
#include <vector>

#include "homesim/constants.hpp"

namespace homesim {

namespace {

bool parse_number(const std::string& s, double* v) {
  char* end = nullptr;
  *v = std::strtod(s.c_str(), &end);
  return end && *end == '\0' && !s.empty();
}

bool parse_prn(const std::string& s, int* prn) {
  if (s == "all") {
    *prn = 0;
    return true;
  }
  double v;
  if (!parse_number(s, &v) || v != static_cast<int>(v) || v < 1 || v > kMaxGpsPrn) return false;
  *prn = static_cast<int>(v);
  return true;
}

}  // namespace

const char* command_help() {
  return "power <prn|all> <dB>        power offset relative to the elevation model\n"
         "disable <prn|all>           stop transmitting\n"
         "enable <prn|all>            resume transmitting\n"
         "offset <prn|all> <m> [m/s]  pseudorange offset, optionally ramping\n"
         "status                      list simulated satellites\n"
         "help                        this text\n";
}

bool parse_command(const std::string& line, Command* out, std::string* error) {
  std::stringstream ss(line);
  std::vector<std::string> tok;
  std::string t;
  while (ss >> t) {
    if (t[0] == '#') break;
    tok.push_back(t);
  }
  auto fail = [&](const std::string& msg) {
    if (error) *error = msg;
    return false;
  };
  if (tok.empty()) return fail("empty command");
  const std::string& verb = tok[0];
  Command c;
  if (verb == "status" || verb == "help") {
    if (tok.size() != 1) return fail(verb + " takes no arguments");
    c.type = verb == "status" ? Command::Type::kStatus : Command::Type::kHelp;
  } else if (verb == "enable" || verb == "disable") {
    if (tok.size() != 2 || !parse_prn(tok[1], &c.prn)) return fail("usage: " + verb + " <prn|all>");
    c.type = verb == "enable" ? Command::Type::kEnable : Command::Type::kDisable;
  } else if (verb == "power") {
    if (tok.size() != 3 || !parse_prn(tok[1], &c.prn) || !parse_number(tok[2], &c.value))
      return fail("usage: power <prn|all> <dB>");
    if (c.value > 30 || c.value < -60) return fail("power offset must be within -60..+30 dB");
    c.type = Command::Type::kPower;
  } else if (verb == "offset") {
    if ((tok.size() != 3 && tok.size() != 4) || !parse_prn(tok[1], &c.prn) ||
        !parse_number(tok[2], &c.value) || (tok.size() == 4 && !parse_number(tok[3], &c.rate)))
      return fail("usage: offset <prn|all> <meters> [meters_per_second]");
    c.type = Command::Type::kOffset;
  } else {
    return fail("unknown command '" + verb + "' (try help)");
  }
  *out = c;
  return true;
}

}  // namespace homesim
