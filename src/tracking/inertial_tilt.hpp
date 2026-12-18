#pragma once

#include <Eigen/Geometry>
#include <cmath>

namespace lh {

// Six-axis experiment inspired by the separation of gyro integration and
// inclination in Laidig & Seel (2023). No magnetic or optical inputs.
class InertialTilt {
  using Q = Eigen::Quaterniond;
  using V = Eigen::Vector3d;
  Q gyro_ = Q::Identity(), inclination_ = Q::Identity();
  V fast_ = 9.81 * V::UnitY(), slow_ = fast_;
  bool started_ = false;

 public:
  Q Update(const Q& initial, const V& rate, const V& accel, double dt, bool reject) {
    if (!started_) {
      gyro_ = initial;
      started_ = true;
    }
    const double speed = rate.norm();
    if (speed > 1e-10)
      gyro_ = (gyro_ * Q(Eigen::AngleAxisd(speed * dt, rate / speed))).normalized();

    if (reject || dt > 0.025) {
      fast_ = slow_ = inclination_.conjugate() * (9.81 * V::UnitY());
    } else {
      // Smooth in the gyro-only frame, so tilt updates never rotate the
      // acceleration history. Two cascaded poles suppress short swings.
      const double k = dt / (0.75 + dt);
      fast_ += k * (gyro_ * accel - fast_);
      slow_ += k * (fast_ - slow_);
      const V g = inclination_ * slow_;
      if (std::abs(g.norm() - 9.81) < 1 && g.y() > 0) {
        const V axis = g.cross(V::UnitY());
        const double n = axis.norm();
        if (n > 1e-10) {
          const double angle = std::atan2(n, g.y()) * (1 - std::exp(-dt));
          inclination_ = (Q(Eigen::AngleAxisd(angle, axis / n)) * inclination_).normalized();
        }
      }
    }
    return (inclination_ * gyro_).normalized();
  }
};

}  // namespace lh
