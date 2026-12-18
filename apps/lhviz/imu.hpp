#pragma once

#include <chrono>
#include <deque>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include "runtime/imu_observer.hpp"
#include "optical_calibration.hpp"
#include "tracking/imu_orientation.hpp"

namespace imu {
using Q = Eigen::Quaterniond;
using Clock = std::chrono::steady_clock;
using Ref = lh::runtime::OpticalReference;
constexpr double degrees = 180.0 / 3.141592653589793;

struct AccelProfile {
  Eigen::Vector3d bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d scale = Eigen::Vector3d::Ones();

  void Apply(lh::ImuSample& sample) const {
    Eigen::Map<Eigen::Vector3d> a(sample.accel.data());
    a = (a - bias).cwiseProduct(scale);
  }
};

struct GyroProfile {
  Eigen::Matrix3d matrix;
  double delaySeconds = 0;
  std::optional<AccelProfile> accel = std::nullopt;
};

struct Track {
  lh::ImuOrientation filter;
  bool splitTilt = false, assist = false, holdout = false;
  OpticalCalibration calibration;
  Q assisted = Q::Identity(), previousCorrection = Q::Identity();
  bool withheld = false;
  std::optional<double> scoredTime;
  double assistedAngle = 0, assistedYaw = 0;
  std::optional<Eigen::Matrix3d> gyroMatrix;
  double delaySeconds = 0;
  std::optional<AccelProfile> accel = std::nullopt;
  std::deque<Ref> history;
  Q alignment = Q::Identity(), optical = Q::Identity(), matched = Q::Identity();
  Clock::time_point received;
  bool aligned = false, comparing = false;
  double start = 0, last = 0, angle = 0, yaw = 0, nextLog = 0;
  int segment = 0;
  bool manualReset = false;
  Q mean = Q::Identity();
  unsigned samples = 0;
  double lastSeen = 0;
  std::optional<double> firstReference;

  void Reset(bool manual = false) {
    calibration = {};
    previousCorrection = Q::Identity();
    scoredTime.reset();
    manualReset = manual;
    aligned = comparing = false;
    alignment = Q::Identity();
    history.clear();
    firstReference.reset();
    samples = 0;
  }

  void Add(const lh::ImuSample& s, const std::optional<Ref>& ref, bool adaptive = true,
           bool motionBias = false, bool adaptiveAccel = false, bool vibrationGuard = false) {
    received = Clock::now();
    auto corrected = s;
    if (accel) accel->Apply(corrected);
    filter.Add(corrected, adaptive, gyroMatrix ? &*gyroMatrix : nullptr, motionBias, adaptiveAccel, vibrationGuard, splitTilt);
    if (!filter.ready) {
      Reset();
      nextLog = s.time;
      return;
    }
    // A delayed sensor reports a rotation that occurred earlier. Keep the
    // original sample clock for integration and shift only the pose history.
    history.push_back({s.time - delaySeconds, filter.attitude});
    while (history.size() > 1 && history[1].time < s.time - 0.5) history.pop_front();
    comparing = false;
    if (!ref || ref->time < history.front().time || ref->time > history.back().time ||
        s.time - ref->time > 0.25) return;
    // Lighthouse processes buffered events. Interpolate in device time.
    while (history.size() > 1 && history[1].time <= ref->time) history.pop_front();
    const auto& a = history.front();
    Q q = a.worldFromImu;
    if (history.size() > 1) {
      const auto& b = history[1];
      q = q.slerp((ref->time - a.time) / (b.time - a.time), b.worldFromImu);
    }
    optical = ref->worldFromImu;
    if (!aligned) {
      // Allow the optical solver to settle before choosing the common frame.
      if (!firstReference || ref->time - lastSeen > 0.5) {
        firstReference = ref->time;
        samples = 0;
      }
      lastSeen = ref->time;
      const double age = ref->time - *firstReference;
      if (!manualReset && age < 8) return;
      // Average two seconds of frame offsets to reduce single-frame optical jitter.
      const Q offset = optical * q.conjugate();
      mean = samples ? mean.slerp(1.0 / (samples + 1), offset) : offset;
      ++samples;
      if (!manualReset && age < 10) return;
      alignment = mean.normalized();
      start = ref->time;
      aligned = true;
      ++segment;
    }
    const bool fresh = !scoredTime || ref->time > *scoredTime;
    if (fresh) scoredTime = ref->time;
    matched = alignment * q;
    last = ref->time;
    comparing = true;
    const Q error = matched * optical.conjugate();
    angle = degrees * matched.angularDistance(optical);
    yaw = std::remainder(2 * degrees * std::atan2(error.y(), error.w()), 360.);
    if (assist) {
      // Score before processing this reference. Keep raw history untouched.
      if (fresh) previousCorrection = calibration.Correction();
      assisted = previousCorrection * matched;
      withheld = holdout && std::fmod(last - start, 20.) >= 10.;
      assistedAngle = degrees * assisted.angularDistance(optical);
      const Q e = assisted * optical.conjugate();
      assistedYaw = std::remainder(2 * degrees * std::atan2(e.y(), e.w()), 360.);
      if (!withheld && fresh && s.time - last <= 0.12) calibration.Observe(last, optical, matched);
    }
  }
};

struct Comparison {
  std::mutex mutex;
  std::map<std::string, Track> tracks;
  std::map<std::string, GyroProfile> calibration;
  std::ofstream csv;
  size_t rows = 0;
  bool splitTilt = false, assist = false, holdout = false;
  bool adaptive = true, motionBias = false, adaptiveAccel = false, vibrationGuard = false;

  void Add(const std::string& id, const lh::ImuSample& s, std::optional<Ref> ref) {
    std::lock_guard lock(mutex);
    auto [it, inserted] = tracks.try_emplace(id);
    auto& t = it->second;
    if (inserted) {
      t.splitTilt = splitTilt;
      t.assist = assist;
      t.holdout = holdout;
      auto profile = calibration.find(id);
      if (profile != calibration.end()) {
        t.gyroMatrix = profile->second.matrix;
        t.delaySeconds = profile->second.delaySeconds;
        t.accel = profile->second.accel;
      }
    }
    t.Add(s, ref, adaptive, motionBias, adaptiveAccel, vibrationGuard);
    if (!csv.is_open() || !t.filter.ready || s.time < t.nextLog) return;
    t.nextLog = s.time + 0.019;
    const Q& q = t.filter.attitude;
    csv << std::setprecision(12) << id << ',' << s.time << ',' << q.w() << ',' << q.x()
        << ',' << q.y() << ',' << q.z() << ',' << t.segment;
    if (t.comparing)
      csv << ',' << t.last << ',' << t.last - t.start << ',' << t.angle << ',' << t.yaw
          << ',' << t.matched.w() << ',' << t.matched.x() << ',' << t.matched.y() << ',' << t.matched.z()
          << ',' << t.optical.w() << ',' << t.optical.x() << ',' << t.optical.y() << ',' << t.optical.z();
    else csv << ",,,,,,,,,,,,";
    const auto& bias = t.filter.Bias();
    csv << ',' << t.filter.Learning() << ',' << bias.x() << ',' << bias.y() << ',' << bias.z();
    if (motionBias) {
      const auto& b = t.filter.MotionBias();
      csv << ',' << b.x() << ',' << b.y() << ',' << b.z();
    }
    if (vibrationGuard) csv << ',' << t.filter.VibrationHold();
    if (assist) {
      if (t.comparing) csv << ',' << t.assistedAngle << ',' << t.assistedYaw;
      else csv << ",,";
      csv << ',' << t.calibration.Updates();
      if (holdout) csv << ',' << (t.comparing && t.withheld);
    }
    csv << '\n';
    ++rows;
  }
  void Draw(bool replay);
};
}  // namespace imu
