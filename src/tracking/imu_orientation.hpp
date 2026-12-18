#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include "lh/types.hpp"

namespace lh {

// Six-axis attitude in a local Y-up frame. Heading is arbitrary at startup.
// Bias learning uses only accelerometer and gyro measurements.
class ImuOrientation {
 public:
  using Vec = Eigen::Vector3d;
  using Quat = Eigen::Quaterniond;
  Quat attitude = Quat::Identity();
  bool ready = false;

  const Vec& Bias() const { return bias_; }
  bool Learning() const { return learning_; }

  void Add(const ImuSample& s, bool adaptive = true, const Eigen::Matrix3d* gyroMatrix = nullptr) {
    const Vec a(s.accel.data()), w(s.gyro.data());
    // Accel clipping invalidates gravity and rest detection, but a valid gyro
    // still carries the entire rotation through a high-acceleration swing.
    const bool accelClipped = (s.saturated & 7u) != 0;
    if (!std::isfinite(s.time) || !a.allFinite() || !w.allFinite() || (s.saturated & ~7u)) {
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
      if (accelClipped || w.norm() > 0.06 || gravityError > 0.5 ||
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
      initialBias_ = bias_;
      ready = true;
      return;
    }
    if (adaptive && !accelClipped) ObserveRest(a, w, dt);
    else ClearWindow();
    Vec rate = (prev_ + w) * 0.5 - bias_;
    if (gyroMatrix) rate = *gyroMatrix * rate;  // calibrated sensor axes, after raw bias removal
    prev_ = w;
    // Correct only tilt. Suppress accelerometer feedback during fast motion.
    if (!accelClipped && gravityError < 0.35 && rate.norm() < 0.5)
      rate += 0.8 * a.normalized().cross(attitude.conjugate() * Vec::UnitY());
    const double speed = rate.norm();
    if (speed > 1e-10)
      attitude = (attitude * Quat(Eigen::AngleAxisd(speed * dt, rate / speed))).normalized();
  }

 private:
  // Use whole windows so a quiet instant during a turn cannot update bias.
  // The mean residual gate also rejects steady yaw with very low variance.
  struct Window {
    double duration = 0;
    Vec accel = Vec::Zero(), residual = Vec::Zero();
    double accelSquared = 0, residualSquared = 0;
  } window_;
  bool learning_ = false;

  void ClearWindow() {
    window_ = {};
    learning_ = false;
  }

  void ObserveRest(const Vec& a, const Vec& w, double dt) {
    const Vec residual = w - bias_;
    if (dt > 0.025 || residual.norm() > 0.06 || std::abs(a.norm() - 9.81) > 0.4) {
      ClearWindow();
      return;
    }
    auto& b = window_;
    b.duration += dt;
    b.accel += dt * a;
    b.residual += dt * residual;
    b.accelSquared += dt * a.squaredNorm();
    b.residualSquared += dt * residual.squaredNorm();
    if (b.duration < 2.0) return;

    const Vec mean = b.residual / b.duration;
    const double accelVar = b.accelSquared / b.duration - (b.accel / b.duration).squaredNorm();
    const double gyroVar = b.residualSquared / b.duration - mean.squaredNorm();
    // Vector RMS limits in m/s² and rad/s. Also bound total departure from
    // startup bias so repeated sub-threshold turns cannot drag it indefinitely.
    const Vec candidate = bias_ + (1 - std::exp(-b.duration / 6.0)) * mean;
    learning_ = accelVar < 0.075 * 0.075 && gyroVar < 0.012 * 0.012 &&
                mean.norm() < 0.0015 && (candidate - initialBias_).norm() < 0.003;
    if (learning_) bias_ = candidate;
    b = {};
  }

  Vec initialBias_ = Vec::Zero();
  Vec prev_ = Vec::Zero(), bias_ = Vec::Zero(), accelMean_ = Vec::Zero();
  double lastTime_ = 0, start_ = 0;
  int count_ = 0;
  bool seen_ = false;
};

}  // namespace lh
