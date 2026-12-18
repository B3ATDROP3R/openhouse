// Offline bridge for refine_gyro.py. Keep the numerical fit on the exact
// integration and stationary-bias path used by lhviz.
#include "tracking/imu_orientation.hpp"
#include <cstddef>

extern "C" int replay_gyro_v2(const double* input, std::size_t count, const double* coefficients, double* output,
                              int adaptiveAccel) {
  using Matrix = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
  const Eigen::Matrix3d matrix = Eigen::Map<const Matrix>(coefficients);
  lh::ImuOrientation filter;
  bool started = false;
  for (std::size_t i = 0; i < count; ++i, input += 8, output += 4) {
    filter.Add({input[0], {input[1], input[2], input[3]}, {input[4], input[5], input[6]},
                static_cast<uint32_t>(input[7])}, true, &matrix, false, adaptiveAccel != 0);
    if (started && !filter.ready) return 1;
    started = filter.ready;
    const auto& q = filter.attitude;
    output[0] = q.w();
    output[1] = q.x();
    output[2] = q.y();
    output[3] = q.z();
  }
  return started ? 0 : 1;
}
