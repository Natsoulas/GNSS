#include "homesim/trajectory.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <sstream>

#include "homesim/constants.hpp"

namespace homesim {

Vec3 Trajectory::velocity(double t) const {
  const double h = 0.01;
  return (1.0 / (2.0 * h)) * (position(t + h) - position(t - h));
}

CircleTrajectory::CircleTrajectory(const Llh& center, double radius, double speed)
    : center_(llh_to_ecef(center)), radius_(radius), omega_(radius > 0 ? speed / radius : 0.0) {
  const double sl = std::sin(center.lat), cl = std::cos(center.lat);
  const double so = std::sin(center.lon), co = std::cos(center.lon);
  east_ = {-so, co, 0.0};
  north_ = {-sl * co, -sl * so, cl};
}

Vec3 CircleTrajectory::position(double t) const {
  const double a = omega_ * t;
  return center_ + (radius_ * std::cos(a)) * east_ + (radius_ * std::sin(a)) * north_;
}

SampledTrajectory::SampledTrajectory(std::vector<Sample> samples) : s_(std::move(samples)) {}

Vec3 SampledTrajectory::position(double t) const {
  if (s_.empty()) return {0, 0, 0};
  if (s_.size() == 1 || t <= s_.front().t) return s_.front().pos;
  if (t >= s_.back().t) return s_.back().pos;
  const auto it = std::upper_bound(s_.begin(), s_.end(), t,
                                   [](double v, const Sample& s) { return v < s.t; });
  const size_t i1 = static_cast<size_t>(it - s_.begin());
  const size_t i0 = i1 - 1;
  const Sample& p1 = s_[i0];
  const Sample& p2 = s_[i1];
  const double dt = p2.t - p1.t;
  // Tangents from neighbours (non-uniform Catmull-Rom); one-sided at the ends.
  auto tangent = [&](size_t i) -> Vec3 {
    const size_t a = i == 0 ? 0 : i - 1;
    const size_t b = std::min(i + 1, s_.size() - 1);
    return (1.0 / (s_[b].t - s_[a].t)) * (s_[b].pos - s_[a].pos);
  };
  const Vec3 m1 = dt * tangent(i0);
  const Vec3 m2 = dt * tangent(i1);
  const double u = (t - p1.t) / dt;
  const double u2 = u * u, u3 = u2 * u;
  const double h00 = 2 * u3 - 3 * u2 + 1, h10 = u3 - 2 * u2 + u;
  const double h01 = -2 * u3 + 3 * u2, h11 = u3 - u2;
  return h00 * p1.pos + h10 * m1 + h01 * p2.pos + h11 * m2;
}

std::shared_ptr<Trajectory> load_trajectory_csv(const std::string& path, std::string* error) {
  std::ifstream in(path);
  if (!in) {
    if (error) *error = "cannot open " + path;
    return nullptr;
  }
  std::string line;
  bool header_seen = false, llh = true;
  std::vector<SampledTrajectory::Sample> samples;
  int line_no = 0;
  while (std::getline(in, line)) {
    ++line_no;
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line[0] == '#') continue;
    std::string lower = line;
    std::transform(lower.begin(), lower.end(), lower.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    lower.erase(std::remove(lower.begin(), lower.end(), ' '), lower.end());
    if (!header_seen) {
      header_seen = true;
      if (lower.rfind("t,lat,lon,height", 0) == 0) {
        llh = true;
        continue;
      }
      if (lower.rfind("t,x,y,z", 0) == 0) {
        llh = false;
        continue;
      }
      if (error) *error = path + ": header must be 't,lat,lon,height' or 't,x,y,z'";
      return nullptr;
    }
    std::stringstream ss(line);
    double v[4];
    char comma;
    if (!(ss >> v[0] >> comma >> v[1] >> comma >> v[2] >> comma >> v[3])) {
      if (error) *error = path + ":" + std::to_string(line_no) + ": expected 4 numbers";
      return nullptr;
    }
    SampledTrajectory::Sample s;
    s.t = v[0];
    s.pos = llh ? llh_to_ecef({v[1] * kDegToRad, v[2] * kDegToRad, v[3]}) : Vec3{v[1], v[2], v[3]};
    if (!samples.empty() && s.t <= samples.back().t) {
      if (error) *error = path + ":" + std::to_string(line_no) + ": time must increase";
      return nullptr;
    }
    samples.push_back(s);
  }
  if (samples.empty()) {
    if (error) *error = path + ": no samples";
    return nullptr;
  }
  return std::make_shared<SampledTrajectory>(std::move(samples));
}

}  // namespace homesim
