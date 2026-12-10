#pragma once

#include <memory>
#include <string>
#include <vector>

#include "homesim/coords.hpp"

namespace homesim {

// Receiver antenna motion as a function of time since scenario start (seconds).
class Trajectory {
 public:
  virtual ~Trajectory() = default;
  virtual Vec3 position(double t) const = 0;  // ECEF, m
  // ECEF velocity, m/s. The default uses a central difference of position().
  virtual Vec3 velocity(double t) const;
};

class StaticTrajectory : public Trajectory {
 public:
  explicit StaticTrajectory(const Llh& llh) : pos_(llh_to_ecef(llh)) {}
  Vec3 position(double) const override { return pos_; }
  Vec3 velocity(double) const override { return {0, 0, 0}; }

 private:
  Vec3 pos_;
};

// Constant-speed horizontal circle around `center` (radius m, speed m/s, counter-clockwise
// seen from above, starting due east of the center).
class CircleTrajectory : public Trajectory {
 public:
  CircleTrajectory(const Llh& center, double radius, double speed);
  Vec3 position(double t) const override;

 private:
  Vec3 center_;
  Vec3 east_, north_;
  double radius_, omega_;
};

// Time-tagged samples interpolated with a Catmull-Rom spline (C1-continuous, so Doppler has
// no steps). Before the first or after the last sample, the end positions are held.
class SampledTrajectory : public Trajectory {
 public:
  struct Sample {
    double t;
    Vec3 pos;
  };
  explicit SampledTrajectory(std::vector<Sample> samples);
  Vec3 position(double t) const override;
  const std::vector<Sample>& samples() const { return s_; }

 private:
  std::vector<Sample> s_;
};

// Loads a CSV trajectory. The header selects the columns:
//   t,lat,lon,height   (seconds, degrees, degrees, meters above WGS-84 ellipsoid)
//   t,x,y,z            (seconds, ECEF meters)
// Lines starting with '#' are ignored. Times must increase.
std::shared_ptr<Trajectory> load_trajectory_csv(const std::string& path, std::string* error);

}  // namespace homesim
