#pragma once

#include <atomic>
#include <string>
#include <thread>

#include "homesim/synthesizer.hpp"

namespace homesim {

// Line-based TCP control port bound to 127.0.0.1. One client at a time; each line is a command
// (see commands.hpp) and gets a reply ending in "OK" or "ERR <reason>". Try: `nc localhost 4600`.
class ControlServer {
 public:
  explicit ControlServer(Synthesizer& synth) : synth_(synth) {}
  ~ControlServer();

  // Starts listening on `port` (0 picks a free port; see port()). Returns false on error.
  bool start(int port, std::string* error);
  void stop();
  int port() const { return port_; }

  // Handles one command line and returns the reply text (used by the server and tests).
  std::string handle(const std::string& line);

 private:
  void run();

  Synthesizer& synth_;
  int listen_fd_ = -1;
  int port_ = 0;
  std::atomic<bool> running_{false};
  std::thread thread_;
};

}  // namespace homesim
