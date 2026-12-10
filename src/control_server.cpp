#include "homesim/control_server.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>

namespace homesim {

ControlServer::~ControlServer() { stop(); }

bool ControlServer::start(int port, std::string* error) {
  listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd_ < 0) {
    if (error) *error = std::strerror(errno);
    return false;
  }
  int one = 1;
  ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // local machine only
  addr.sin_port = htons(static_cast<uint16_t>(port));
  if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
      ::listen(listen_fd_, 1) < 0) {
    if (error) *error = std::string("cannot listen on port ") + std::to_string(port) + ": " + std::strerror(errno);
    ::close(listen_fd_);
    listen_fd_ = -1;
    return false;
  }
  socklen_t len = sizeof(addr);
  ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len);
  port_ = ntohs(addr.sin_port);
  running_ = true;
  thread_ = std::thread([this] { run(); });
  return true;
}

void ControlServer::stop() {
  running_ = false;
  if (thread_.joinable()) thread_.join();
  if (listen_fd_ >= 0) {
    ::close(listen_fd_);
    listen_fd_ = -1;
  }
}

std::string ControlServer::handle(const std::string& line) {
  Command cmd;
  std::string err;
  if (!parse_command(line, &cmd, &err)) return "ERR " + err + "\n";
  if (cmd.type == Command::Type::kHelp) return std::string(command_help()) + "OK\n";
  if (cmd.type == Command::Type::kStatus) {
    const TruthEpoch e = synth_.snapshot();
    char buf[160];
    std::string out;
    std::snprintf(buf, sizeof(buf), "rx_time %.2f s, GPS week %d sow %.3f, %zu satellites\n",
                  e.rx_time, e.gps_time.week, e.gps_time.sow, e.sats.size());
    out += buf;
    out += "prn  az     el     pseudorange_m    doppler_hz  cn0\n";
    for (const auto& s : e.sats) {
      std::snprintf(buf, sizeof(buf), "%3d %6.1f %6.1f %16.3f %11.1f %5.1f\n", s.prn, s.obs.az_deg,
                    s.obs.el_deg, s.obs.pseudorange, s.doppler_hz, s.cn0_dbhz);
      out += buf;
    }
    return out + "OK\n";
  }
  synth_.submit(cmd);
  return "OK\n";
}

void ControlServer::run() {
  while (running_) {
    pollfd p{listen_fd_, POLLIN, 0};
    if (::poll(&p, 1, 200) <= 0) continue;
    const int fd = ::accept(listen_fd_, nullptr, nullptr);
    if (fd < 0) continue;
    std::string pending;
    char buf[512];
    while (running_) {
      pollfd q{fd, POLLIN, 0};
      const int r = ::poll(&q, 1, 200);
      if (r == 0) continue;
      if (r < 0) break;
      const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
      if (n <= 0) break;
      pending.append(buf, static_cast<size_t>(n));
      size_t nl;
      bool quit = false;
      while ((nl = pending.find('\n')) != std::string::npos) {
        std::string line = pending.substr(0, nl);
        pending.erase(0, nl + 1);
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.find_first_not_of(" \t") == std::string::npos) continue;
        if (line == "quit" || line == "exit") {
          quit = true;
          break;
        }
        const std::string reply = handle(line);
        if (::send(fd, reply.data(), reply.size(), MSG_NOSIGNAL) < 0) {
          quit = true;
          break;
        }
      }
      if (quit || pending.size() > 4096) break;
    }
    ::close(fd);
  }
}

}  // namespace homesim
