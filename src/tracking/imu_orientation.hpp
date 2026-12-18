#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include "lh/types.hpp"
#include "inertial_tilt.hpp"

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
  const Vec& MotionBias() const { return motionBias_; }
  bool VibrationHold() const { return holdoff_ > 0; }
  bool Learning() const { return learning_; }

  void Add(const ImuSample& s, bool adaptive = true, const Eigen::Matrix3d* gyroMatrix = nullptr,
           bool motionBias = false, bool adaptiveAccel = false, bool vibrationGuard = false,
           bool splitTilt = false) {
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
    const bool disturbed = vibrationGuard && DetectVibration(a, seen_ ? dt : 0, accelClipped);
    seen_ = true;
    lastTime_ = s.time;
    const double gravityError = std::abs(a.norm() - 9.81);
    if (!ready) {
      if (disturbed || accelClipped || w.norm() > 0.06 || gravityError > 0.5 ||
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
    const bool reject = disturbed || accelClipped;
    if (adaptive && !reject) ObserveRest(a, w, dt, vibrationGuard);
    else ClearWindow();
    Vec rate = (prev_ + w) * 0.5 - bias_;
    if (gyroMatrix) rate = *gyroMatrix * rate;  // calibrated sensor axes, after raw bias removal
    prev_ = w;
    if (adaptive && motionBias) {
      ObserveMotion(a, rate, dt, reject);
      rate -= motionBias_;
    }
    if (splitTilt) {
      attitude = tilt_.Update(attitude, rate, a, dt, reject);
      return;
    }
    // Correct only tilt. The default path uses a hard angular speed limit.
    if (adaptiveAccel)
      rate += TiltCorrection(a, rate, dt, reject);
    else if (!reject && gravityError < 0.35 && rate.norm() < 0.5)
      rate += 0.8 * a.normalized().cross(attitude.conjugate() * Vec::UnitY());
    const double speed = rate.norm();
    if (speed > 1e-10)
      attitude = (attitude * Quat(Eigen::AngleAxisd(speed * dt, rate / speed))).normalized();
  }

 private:
  InertialTilt tilt_;
  // Repeated large, reversing acceleration steps indicate vibration.
  // Smooth turns have a small second difference even at high speed.
  Vec lastAccel_ = Vec::Zero(), lastStep_ = Vec::Zero();
  double jitter_ = 0, roughness_ = 0, holdoff_ = 0;
  int history_ = 0;

  bool DetectVibration(const Vec& a, double dt, bool clipped) {
    if (clipped || dt > 0.025) {
      history_ = 0;
      jitter_ = roughness_ = 0;
      holdoff_ = 0.25;
      return true;
    }
    const Vec step = a - lastAccel_;
    holdoff_ = std::max(0.0, holdoff_ - dt);
    if (history_ == 2) {
      const double k = dt / (0.08 + dt);
      jitter_ += k * (step.norm() - jitter_);
      roughness_ += k * ((step - lastStep_).norm() - roughness_);
      if (jitter_ > 0.35 && roughness_ > 1.5 * jitter_) holdoff_ = 0.25;
    } else ++history_;
    lastAccel_ = a;
    lastStep_ = step;
    return holdoff_ > 0;
  }

  // Filter in the local Y-up frame so rotating the sensor alone does not
  // look like linear acceleration. Track short bursts separately from the
  // slower gravity estimate (time constants in seconds).
  Vec up_ = 9.81 * Vec::UnitY();
  double accelPower_ = 0;

  Vec TiltCorrection(const Vec& a, const Vec& rate, double dt, bool clipped) {
    if (clipped || dt > 0.025) {
      up_ = 9.81 * Vec::UnitY();
      accelPower_ = 1;
      return Vec::Zero();
    }
    Vec world = attitude * a;
    world += (0.5 * dt) * (attitude * rate).cross(world);
    up_ += (dt / (1.0 + dt)) * (world - up_);
    accelPower_ += (dt / (0.15 + dt)) * ((world - up_).squaredNorm() - accelPower_);

    const double error = up_.norm() - 9.81;
    if (std::abs(error) > 1.5 || accelPower_ > 16 || up_.y() < 0) return Vec::Zero();
    // Half weight at 0.5 m/s² RMS variation or gravity magnitude error.
    const double weight = 1 / (1 + (accelPower_ + error * error) / 0.25);
    const Vec tilt = up_.normalized().cross(Vec::UnitY());
    return (0.25 * weight) * (attitude.conjugate() * tilt);
  }

  // Temporary bias in calibrated body axes (rad/s). Smooth acceleration
  // in world space and average the matching rotations over the same window
  // so the tilt residual maps back to the axes that produced it.
  Vec motionBias_ = Vec::Zero(), gravity_ = 9.81 * Vec::UnitY();
  Eigen::Matrix3d meanRotation_ = Eigen::Matrix3d::Zero();

  void ObserveMotion(const Vec& a, const Vec& rate, double dt, bool clipped) {
    motionBias_ *= 1 - dt * (learning_ ? 1.0 : 0.1);
    if (clipped || dt > 0.025) return;

    const Eigen::Matrix3d rotation = attitude.toRotationMatrix();
    Vec world = rotation * a;
    world += (0.5 * dt) * (rotation * rate).cross(world);
    const double k = dt / (0.3 + dt);
    gravity_ += k * (world - gravity_);
    meanRotation_ += k * (rotation - meanRotation_);
    if (learning_ || rate.norm() < 0.1 || std::abs(gravity_.norm() - 9.81) > 1.5) return;

    // Gravity constrains tilt only. Limit the effect of sustained acceleration.
    Vec tilt = gravity_.normalized().cross(Vec::UnitY());
    if (tilt.norm() > 0.25) return;
    if (tilt.norm() > 0.05) tilt *= 0.05 / tilt.norm();
    motionBias_ -= (0.01 * dt) * meanRotation_.transpose() * tilt;
    if (motionBias_.norm() > 0.0015) motionBias_ *= 0.0015 / motionBias_.norm();
  }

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

  void ObserveRest(const Vec& a, const Vec& w, double dt, bool guarded) {
    const Vec residual = w - bias_;
    if (dt > 0.025 || residual.norm() > 0.06 || std::abs(a.norm() - 9.81) > 0.4) {
      ClearWindow();
      return;
    }
    auto& b = window_;
    // Reject a slow tilt immediately, even if the window RMS is small.
    if (guarded && b.duration > 0 && (a - b.accel / b.duration).norm() > 0.14) {
      ClearWindow();
      return;
    }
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
