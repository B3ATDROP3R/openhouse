#pragma once
#include <Eigen/Core>
#include <map>
#include <optional>
#include <nlohmann/json.hpp>
#include "lh/types.hpp"

namespace imu {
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

inline std::map<std::string, GyroProfile> ReadProfiles(std::istream& input) {
  std::map<std::string, GyroProfile> result;
  const auto profiles = nlohmann::json::parse(input);
  if (!profiles.is_object() || profiles.empty()) throw std::runtime_error("expected serial to matrix mapping");
  for (const auto& [serial, entry] : profiles.items()) {
    const auto& rows = entry.is_object() ? entry.at("matrix") : entry;
    const double delayMs = entry.is_object() ? entry.value("delay_ms", 0.0) : 0.0;
    if (!std::isfinite(delayMs) || std::abs(delayMs) > 10)
      throw std::runtime_error("gyro delay must be within 10 ms of the sample timestamp");
    if (serial.empty() || !rows.is_array() || rows.size() != 3)
      throw std::runtime_error("expected a serial and three rows");
    Eigen::Matrix3d matrix;
    for (int i = 0; i < 3; ++i) {
      if (!rows[i].is_array() || rows[i].size() != 3) throw std::runtime_error("expected three columns");
      for (int j = 0; j < 3; ++j) matrix(i,j) = rows[i][j].get<double>();
    }
    if (!matrix.allFinite() || (matrix - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() > 0.05)
      throw std::runtime_error("expected a near-identity matrix (maximum coefficient change 0.05)");
    imu::GyroProfile profile{matrix, delayMs / 1000, std::nullopt};
    if (entry.contains("acc_bias") || entry.contains("acc_scale")) {
      const auto& b = entry.at("acc_bias");
      const auto& s = entry.at("acc_scale");
      if (!b.is_array() || !s.is_array() || b.size() != 3 || s.size() != 3)
        throw std::runtime_error("expected three acceleration offsets and scales");
      auto& acc = profile.accel.emplace();
      for (int i = 0; i < 3; ++i) {
        acc.bias[i] = b.at(i).get<double>();
        acc.scale[i] = s.at(i).get<double>();
      }
      if (!acc.bias.allFinite() || !acc.scale.allFinite() || acc.bias.cwiseAbs().maxCoeff() > 1 ||
          (acc.scale.array() - 1).abs().maxCoeff() > 0.1)
        throw std::runtime_error("accelerometer calibration outside allowed range");
    }
    result.emplace(serial, profile);
  }
  return result;
}
}  // namespace imu
