#pragma once

#include <string>
#include <utility>
#include <vector>

#include "homesim/commands.hpp"

namespace homesim {

// A scenario file is an INI-style text file whose keys mirror homesim-gen's command-line flags,
// plus an [events] section of time-tagged commands. See scenarios/*.ini for examples.
struct ScenarioFile {
  std::vector<std::string> args;                     // equivalent command-line arguments
  std::vector<std::pair<double, Command>> events;    // receiver time (s) -> command
};

// Parses `path`. Relative file paths inside it are resolved against the file's directory.
bool load_scenario_file(const std::string& path, ScenarioFile* out, std::string* error);

}  // namespace homesim
