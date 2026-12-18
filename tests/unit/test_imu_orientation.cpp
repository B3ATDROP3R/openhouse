#include <gtest/gtest.h>
#include "../../apps/lhviz/imu.hpp"

namespace {
using V = Eigen::Vector3d;
using Q = Eigen::Quaterniond;

lh::ImuSample Sample(double t, double yawRate = 0) {
  return {t, {0, 9.81, 0}, {0.01, yawRate - 0.02, 0.005}};
}

TEST(ImuOrientation, BiasAndRotationWithoutLight) {
  lh::ImuOrientation f;
  for (int i = 0; i <= 1000; ++i) f.Add(Sample(i * 0.004));
  ASSERT_TRUE(f.ready);
  EXPECT_NEAR(f.attitude.angularDistance(Q::Identity()), 0, 1e-8);
  for (int i = 1001; i <= 1250; ++i) f.Add(Sample(i * 0.004, 1));
  f.Add(Sample(5.004));
  EXPECT_NEAR(f.attitude.angularDistance(Q(Eigen::AngleAxisd(1,V::UnitY()))), 0, 1e-8);
}

TEST(ImuOrientation, MovementAndDiscontinuitiesRequireStillness) {
  lh::ImuOrientation f;
  for (int i = 0; i < 1000; ++i) f.Add(Sample(i * 0.004, 1));
  EXPECT_FALSE(f.ready);
  for (int i = 1000; i <= 2000; ++i) f.Add(Sample(i * 0.004));
  ASSERT_TRUE(f.ready);
  f.Add(Sample(8.2));
  EXPECT_FALSE(f.ready);
  for (int i = 2051; i <= 3050; ++i) f.Add(Sample(i * 0.004));
  ASSERT_TRUE(f.ready);
  auto clipped = Sample(12.204);
  clipped.saturated = 1;
  f.Add(clipped);
  EXPECT_FALSE(f.ready);
}

TEST(ImuOrientation, MatchBufferedPoseAndPreserveDriftThroughBlackout) {
  imu::Track t;
  for (int i = 0; i <= 3500; ++i) {
    double time = i * 0.004;
    t.Add(Sample(time), imu::Ref{time - 0.022,Q::Identity()});
  }
  ASSERT_TRUE(t.comparing);
  for (int i = 3501; i <= 3750; ++i) t.Add(Sample(i*0.004, 1), {});
  EXPECT_FALSE(t.comparing);
  t.Add(Sample(15.004,1),imu::Ref{14.982,Q(Eigen::AngleAxisd(0.98,V::UnitY()))});
  ASSERT_TRUE(t.comparing);
  EXPECT_NEAR(t.angle,0,1e-8);
  t.Add(Sample(15.008,1),imu::Ref{14.986,Q::Identity()});
  EXPECT_NEAR(t.yaw,0.984*imu::degrees,1e-8);
  EXPECT_EQ(t.segment,1);
  t.Reset(true);
  t.Add(Sample(15.012,1),imu::Ref{15.012,Q::Identity()});
  EXPECT_EQ(t.segment,2);
  EXPECT_NEAR(t.angle,0,1e-8);
}
}  // namespace
