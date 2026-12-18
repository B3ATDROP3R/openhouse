#pragma once

#include <Eigen/Geometry>
#include <functional>
#include <optional>
#include "lh/session.hpp"
#include "lh/types.hpp"

namespace lh::runtime {

// Diagnostic tap on the input thread. Do not call back into Session.
struct OpticalReference {
  double time;
  Eigen::Quaterniond worldFromImu;
};
using ImuObserver = std::function<void(const DeviceId&, const ImuSample&, std::optional<OpticalReference>)>;
std::unique_ptr<Session> CreateObservedSession(const SessionOptions&, ImuObserver);

}  // namespace lh::runtime
