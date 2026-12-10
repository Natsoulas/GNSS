#pragma once

#include <string>

namespace homesim {

// Runtime scenario commands, used by scenario-file events and the live control port.
//
//   power <prn|all> <dB>          set a power offset relative to the elevation model
//   disable <prn|all>             stop transmitting a satellite
//   enable <prn|all>              resume transmitting a satellite
//   offset <prn|all> <m> [m/s]    add a pseudorange offset (code and carrier), optionally ramping
//   multipath <prn|all> <extra_m> <rel_dB> [fading_hz]   add an echo (up to 4 per satellite)
//   multipath <prn|all> off       remove echoes
//   cw <offset_hz> <J/N_dB>       add a continuous-wave interferer
//   chirp <center_hz> <bandwidth_hz> <period_s> <J/N_dB>   add a swept (chirp) interferer
//   interference off              remove all interferers
//   status                        (control port only) list the satellites being simulated
//   help                          (control port only) list commands
struct Command {
  enum class Type {
    kPower, kEnable, kDisable, kOffset, kMultipath, kCw, kChirp, kInterferenceOff, kStatus, kHelp
  };
  Type type = Type::kHelp;
  int prn = 0;       // 0 = all satellites
  double value = 0;  // dB for power, meters for offset
  double rate = 0;   // m/s for offset
  double p3 = 0, p4 = 0;  // extra parameters (multipath fading Hz; chirp period and J/N)
  bool off = false;       // "multipath <prn> off"
};

// Parses one command line. Returns false and sets `error` on bad input.
bool parse_command(const std::string& line, Command* out, std::string* error);

// Text listing the commands, for `help`.
const char* command_help();

}  // namespace homesim
