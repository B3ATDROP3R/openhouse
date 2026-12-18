#pragma once

#include <mutex>
#include "runtime/imu_observer.hpp"
#include "tracking/imu_orientation.hpp"
#include "tracking/imu_profiles.hpp"

namespace lh::openvr {

// Only the published pose is changed. Never feed a synthetic pose back into
// Lighthouse, room calibration, or the independent attitude filter.
class ImuFallback {
  using Q = Eigen::Quaterniond;
  using V = Eigen::Vector3d;
  struct Track {
    ImuOrientation filter;
    V acceleration = V::Zero();
    double spin = 0, deviceTime = 0;
    bool clipped = false;
    double received = -1, recovery = -1;
    bool light = false, anchored = false, holding = false;
    Q alignment = Q::Identity(), lastRotation = Q::Identity();
    V point = V::Zero(), lastPoint = V::Zero();
  };
  std::mutex mutex_;
  std::map<DeviceId, Track> tracks_;
  std::map<DeviceId, imu::GyroProfile> profiles_;

 public:
  ImuFallback(const std::vector<DeviceId>& ids, std::map<DeviceId, imu::GyroProfile> profiles)
      : profiles_(std::move(profiles)) {
    for (const auto& id : ids) tracks_.try_emplace(id);
  }

  void Observe(const DeviceId& id, ImuSample sample, bool light, double now) {
    std::lock_guard lock(mutex_);
    auto it = tracks_.find(id);
    if (it == tracks_.end()) return;
    auto& t = it->second;
    auto p = profiles_.find(id);
    const auto* profile = p == profiles_.end() ? nullptr : &p->second;
    if (profile && profile->accel) profile->accel->Apply(sample);
    t.filter.Add(sample, true, profile ? &profile->matrix : nullptr, false, true);
    t.acceleration = V(sample.accel.data());
    t.spin = (V(sample.gyro.data()) - t.filter.Bias()).norm();
    t.deviceTime = sample.time;
    t.clipped = sample.saturated != 0;
    t.received = now;
    t.light = light;
    if (!t.filter.ready) t.anchored = t.holding = false;
  }

  // Copy data under the observer lock. File I/O runs after releasing it.
  struct Observation {
    Q attitude;
    V acceleration;
    double spin, time;
    bool ready, light;
  };
  std::optional<Observation> Read(const DeviceId& id, double now) {
    std::lock_guard lock(mutex_);
    auto it = tracks_.find(id);
    if (it == tracks_.end()) return {};
    const auto& t = it->second;
    const bool fresh = now - t.received < 0.04;
    return Observation{t.filter.attitude, t.acceleration, t.spin, t.deviceTime,
                       fresh && t.filter.ready && !t.clipped, fresh && t.light};
  }

  // Returns the source of the output, or nullptr for an unmanaged device.
  const char* Apply(const DeviceUpdate& u, double now, DevicePose& out) {
    if (u.role != DeviceRole::Tracker && u.role != DeviceRole::Controller) return nullptr;
    std::lock_guard lock(mutex_);
    auto it = tracks_.find(u.serial);
    if (it == tracks_.end()) return nullptr;
    auto& t = it->second;
    if (!u.enabled || !u.connected || u.pose.state == TrackingState::Disconnected) {
      t = {};
      return "offline";
    }
    if (now - t.received > 0.08 || !t.filter.ready) {
      t.holding = t.anchored = false;
      t.recovery = -1;
      return "unarmed";
    }
    const auto& pose = u.pose;
    const auto& o = pose.worldFromImu.orientation;
    const Q optical(o[0], o[1], o[2], o[3]);
    const V lever(pose.imuFromHead.position.data());
    const V head = V(pose.worldFromImu.position.data()) + optical * lever;
    Q q;
    V point;
    const bool tracked = t.light && pose.valid && pose.state == TrackingState::Tracking;
    if (tracked) {
      if (t.holding) {
        t.recovery = now;
        t.holding = false;
      }
      if (t.recovery < 0 || now - t.recovery >= 0.25) {
        t.recovery = -1;
        t.point = head;
        t.alignment = optical * t.filter.attitude.conjugate();
        t.anchored = true;
        return "optical";
      }
      double a = (now - t.recovery) / 0.25;
      a = a * a * (3 - 2 * a);
      q = (t.alignment * t.filter.attitude).slerp(a, optical);
      point = t.point + a * (head - t.point);
    } else {
      if (!t.anchored) return "unarmed";
      if (t.recovery >= 0) {
        t.point = t.lastPoint;
        t.alignment = t.lastRotation * t.filter.attitude.conjugate();
        t.recovery = -1;
      }
      t.holding = true;
      q = t.alignment * t.filter.attitude;
      point = t.point;
    }
    t.lastRotation = q;
    t.lastPoint = point;
    out = pose;
    out.valid = true;
    out.result = TrackingResult::RunningOk;
    out.hostTime = now;
    out.velocity = out.acceleration = out.angularVelocity = {};
    out.worldFromImu.orientation = {q.w(), q.x(), q.y(), q.z()};
    Eigen::Map<V>(out.worldFromImu.position.data()) = point - q * lever;
    Eigen::Map<V>(out.worldFromHead.position.data()) = point;
    const auto& h = pose.imuFromHead.orientation;
    const Q grip = q * Q(h[0], h[1], h[2], h[3]);
    out.worldFromHead.orientation = {grip.w(), grip.x(), grip.y(), grip.z()};
    return tracked ? "recover" : "imu";
  }
};
}  // namespace lh::openvr
