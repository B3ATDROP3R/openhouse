#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include "lh/types.hpp"

namespace lh {

// Six-axis attitude in a local Y-up frame. Heading is arbitrary at startup.
// Hold the initial bias fixed so the comparison measures free-running drift.
class ImuOrientation {
 public:
  using Vec = Eigen::Vector3d;
  using Quat = Eigen::Quaterniond;
  Quat attitude = Quat::Identity();
  bool ready = false;

  void Add(const ImuSample& s) {
    const Vec a(s.accel.data()), w(s.gyro.data());
    if (!std::isfinite(s.time) || !a.allFinite() || !w.allFinite() || s.saturated) {
      *this = {};
      return;
    }
    const double dt = s.time - lastTime_;
    if (seen_ && dt == 0) return;
    if (dt < 0 || dt > 0.1) *this = {};
    seen_ = true;
    lastTime_ = s.time;
    const double gravityError = std::abs(a.norm() - 9.81);
    if (!ready) {
      if (w.norm() > 0.06 || gravityError > 0.5 ||
          (count_ && ((a - accelMean_).norm() > 0.35 || (w - bias_).norm() > 0.025))) {
        count_ = 0;
        return;
      }
      if (!count_) start_ = s.time;
      ++count_;
      bias_ += (w - bias_) / count_;
      accelMean_ += (a - accelMean_) / count_;
      prev_ = w;
      if (s.time - start_ < 3.0) return;
      attitude = Quat::FromTwoVectors(accelMean_, Vec::UnitY());
      ready = true;
      return;
    }
    Vec rate = (prev_ + w) * 0.5 - bias_;
    prev_ = w;
    // Correct only tilt. Suppress accelerometer feedback during fast motion.
    if (gravityError < 0.35 && rate.norm() < 0.5)
      rate += 0.8 * a.normalized().cross(attitude.conjugate() * Vec::UnitY());
    const double speed = rate.norm();
    if (speed > 1e-10)
      attitude = (attitude * Quat(Eigen::AngleAxisd(speed * dt, rate / speed))).normalized();
  }

 private:
  Vec prev_ = Vec::Zero(), bias_ = Vec::Zero(), accelMean_ = Vec::Zero();
  double lastTime_ = 0, start_ = 0;
  int count_ = 0;
  bool seen_ = false;
};

}  // namespace lh
