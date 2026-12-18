#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <optional>

namespace imu {

// Estimate a slowly varying frame offset, independently for each tracker.
// A stale or inconsistent optical stream cannot advance the calibration.
class OpticalCalibration {
  using Q = Eigen::Quaterniond;
  Q correction_ = Q::Identity(), candidate_ = Q::Identity();
  std::optional<double> last_;
  double sustained_ = 0;
  unsigned count_ = 0;

 public:
  const Q& Correction() const { return correction_; }
  unsigned Updates() const { return count_; }

  void Observe(double time, const Q& measured, const Q& estimate) {
    constexpr double rad = 0.017453292519943295;
    if (!std::isfinite(time) || (last_ && time <= *last_) ||
        std::abs(measured.squaredNorm() - 1) > 1e-4 || !measured.coeffs().allFinite() ||
        !estimate.coeffs().allFinite()) return;
    const Q offset = (measured * estimate.conjugate()).normalized();
    const double dt = last_ ? time - *last_ : 0;
    last_ = time;
    const double distance = offset.angularDistance(correction_);
    if (distance > 25 * rad || dt > 0.1 || dt == 0 ||
        offset.angularDistance(candidate_) > 2 * rad) {
      sustained_ = 0;
      candidate_ = offset;
      return;
    }
    candidate_ = candidate_.slerp(1 - std::exp(-dt / 0.06), offset).normalized();
    sustained_ += dt;
    if (sustained_ < 0.15) return;
    const double error = candidate_.angularDistance(correction_);
    if (error < 1e-9) return;
    const double fraction = std::min(1 - std::exp(-dt / 0.8), 2 * rad * dt / error);
    correction_ = correction_.slerp(fraction, candidate_).normalized();
    ++count_;
  }
};

}  // namespace imu
