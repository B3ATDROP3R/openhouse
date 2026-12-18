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
  clipped.saturated = 8;
  f.Add(clipped);
  EXPECT_FALSE(f.ready);
}

TEST(ImuOrientation, AccelClippingPreservesGyroButPreventsCalibration) {
  lh::ImuOrientation f;
  for (int i = 0; i <= 1000; ++i) {
    auto s = Sample(i * 0.004);
    s.saturated = 2;
    f.Add(s);
  }
  EXPECT_FALSE(f.ready);
  for (int i = 1001; i <= 2500; ++i) f.Add(Sample(i * 0.004));
  ASSERT_TRUE(f.Learning());
  for (int i = 2501; i <= 2750; ++i) {
    auto s = Sample(i * 0.004, 0.25);
    s.accel = {9.81, 0, 0};
    s.saturated = 1;
    f.Add(s);
  }
  ASSERT_TRUE(f.ready);
  EXPECT_FALSE(f.Learning());
  EXPECT_NEAR(f.attitude.angularDistance(Q(Eigen::AngleAxisd(0.2495, V::UnitY()))), 0, 1e-9);
}

TEST(ImuOrientation, LearnsSmallBiasWithoutChangingPastHeading) {
  lh::ImuOrientation adaptive, fixed;
  for (int i = 0; i <= 7500; ++i) {
    const auto s = Sample(i * 0.004, i > 750 ? 0.001 : 0.);
    adaptive.Add(s);
    fixed.Add(s, false);
    if (i == 1100) { EXPECT_FALSE(adaptive.Learning()); }
  }
  ASSERT_TRUE(adaptive.Learning());
  EXPECT_FALSE(fixed.Learning());
  EXPECT_NEAR(adaptive.Bias().y(), -0.019, 0.00002);
  EXPECT_NEAR(fixed.Bias().y(), -0.02, 1e-10);
  EXPECT_NEAR(fixed.attitude.angularDistance(Q::Identity()), 0.027, 0.00001);
  const double drift = adaptive.attitude.angularDistance(Q::Identity());
  EXPECT_GT(drift, 0.002);
  EXPECT_LT(drift, 0.008);
}

TEST(ImuOrientation, PreservesSlowYawAndRejectsVibration) {
  lh::ImuOrientation f;
  for (int i = 0; i <= 750; ++i) f.Add(Sample(i * 0.004));
  const V initial = f.Bias();
  // A level turn leaves the accelerometer unchanged.
  for (int i = 751; i <= 3250; ++i) f.Add(Sample(i * 0.004, 0.002));
  EXPECT_FALSE(f.Learning());
  EXPECT_NEAR(f.attitude.angularDistance(Q::Identity()), 0.020, 1e-5);
  for (int i = 3251; i <= 4750; ++i) {
    auto vibrating = Sample(i * 0.004, 0.001);
    vibrating.accel[0] = i % 2 ? 0.2 : -0.2;
    f.Add(vibrating);
  }
  EXPECT_FALSE(f.Learning());
  EXPECT_NEAR((initial - f.Bias()).norm(), 0, 1e-10);
}

TEST(ImuOrientation, MotionAndGapsDiscardPartialRestWindows) {
  lh::ImuOrientation f;
  for (int i = 0; i <= 1200; ++i) f.Add(Sample(i * 0.004));
  f.Add(Sample(4.804, 0.3));
  for (int i = 1202; i <= 1650; ++i) f.Add(Sample(i * 0.004, 0.001));
  EXPECT_FALSE(f.Learning());
  for (int i = 1660; i <= 2100; ++i) f.Add(Sample(i * 0.004, 0.001));
  EXPECT_FALSE(f.Learning());
  for (int i = 2101; i <= 2200; ++i) f.Add(Sample(i * 0.004, 0.001));
  ASSERT_TRUE(f.Learning());
  f.Add(Sample(9));
  EXPECT_FALSE(f.ready);
  EXPECT_FALSE(f.Learning());
}

TEST(ImuOrientation, GyroProfileCorrectsRatesAfterBiasOnlyForMatchingSerial) {
  imu::Comparison comparison;
  Eigen::Matrix3d matrix = Eigen::Matrix3d::Identity();
  matrix(1,1) = 1.01;
  matrix(2,1) = -0.012;
  comparison.calibration.emplace("left", imu::GyroProfile{matrix});
  for (auto id : {"left", "right"}) {
    for (int i = 0; i <= 1000; ++i) comparison.Add(id, Sample(i * 0.004), {});
    for (int i = 1001; i <= 1250; ++i) comparison.Add(id, Sample(i * 0.004, 1), {});
    comparison.Add(id, Sample(5.004), {});
  }
  const V v = matrix * V::UnitY();
  const auto& left = comparison.tracks.at("left");
  const auto& right = comparison.tracks.at("right");
  EXPECT_NEAR(left.filter.attitude.angularDistance(Q(Eigen::AngleAxisd(v.norm(), v.normalized()))), 0, 1e-8);
  EXPECT_NEAR(right.filter.attitude.angularDistance(Q(Eigen::AngleAxisd(1, V::UnitY()))), 0, 1e-8);
  EXPECT_NEAR((left.filter.Bias() - right.filter.Bias()).norm(), 0, 1e-10);
  comparison.Add("left", Sample(6), {});
  EXPECT_FALSE(left.filter.ready);
  ASSERT_TRUE(left.gyroMatrix.has_value());
  EXPECT_TRUE(left.gyroMatrix->isApprox(matrix));
}

TEST(ImuOrientation, DelayShiftsOnlyTheBufferedComparison) {
  imu::Track delayed, baseline;
  delayed.delaySeconds = 0.003;
  for (int i = 0; i <= 3750; ++i) {
    const double t = i * 0.004;
    auto s = Sample(t, i > 3500 ? 1 : 0);
    const double angle = std::max(0.0, t - 0.022 + 0.003 - 14.002);
    imu::Ref ref{t - 0.022, Q(Eigen::AngleAxisd(angle, V::UnitY()))};
    delayed.Add(s, ref);
    baseline.Add(s, ref);
  }
  ASSERT_TRUE(delayed.comparing);
  EXPECT_NEAR(delayed.angle, 0, 1e-8);
  EXPECT_NEAR(baseline.angle, 0.003 * imu::degrees, 1e-8);
  EXPECT_NEAR(delayed.filter.attitude.angularDistance(baseline.filter.attitude), 0, 1e-10);
  delayed.Add(Sample(15.004, 1), imu::Ref{15.003, Q::Identity()});
  EXPECT_FALSE(delayed.comparing);  // no extrapolation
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

TEST(ImuOrientation, MotionBiasReducesRollDriftWithoutChangingRestBias) {
  lh::ImuOrientation baseline, dynamic;
  Q truth = Q::Identity();
  for (int i = 0; i <= 6000; ++i) {
    auto s = Sample(i * 0.004);
    if (i > 1000) {
      // Ramp to 1 rad/s in one sample. Inject a 0.001 rad/s scale error.
      truth = Q(Eigen::AngleAxisd((i - 1000.5) * 0.004, V::UnitX()));
      Eigen::Map<V>(s.accel.data()) = truth.conjugate() * (9.81 * V::UnitY());
      s.gyro[0] += 1.001;
    }
    baseline.Add(s);
    dynamic.Add(s, true, nullptr, true);
    ASSERT_LE(dynamic.MotionBias().norm(), 0.00150001);
  }
  EXPECT_LT(dynamic.attitude.angularDistance(truth), baseline.attitude.angularDistance(truth));
  EXPECT_TRUE(dynamic.Bias().isApprox(baseline.Bias()));
  EXPECT_TRUE(baseline.MotionBias().isZero());
  const double peak = dynamic.MotionBias().norm();
  EXPECT_GT(peak, 0);
  for (int i = 6001; i <= 8000; ++i) dynamic.Add(Sample(i * 0.004), true, nullptr, true);
  EXPECT_LT(dynamic.MotionBias().norm(), 0.01 * peak);
  dynamic.Add(Sample(33), true, nullptr, true);
  EXPECT_FALSE(dynamic.ready);
  EXPECT_TRUE(dynamic.MotionBias().isZero());
}

TEST(ImuOrientation, MotionBiasCannotObserveLevelYawAndIgnoresClippedAccel) {
  lh::ImuOrientation f;
  for (int i = 0; i <= 4000; ++i) {
    auto s = Sample(i * 0.004, i > 1000 ? 1 : 0);
    if (i > 2000) {
      s.accel[0] = 30;
      s.saturated = 1;
    }
    f.Add(s, true, nullptr, true);
  }
  EXPECT_TRUE(f.ready);
  EXPECT_TRUE(f.MotionBias().isZero(1e-10));
}

TEST(ImuOrientation, AdaptiveAccelRejectsBriefLateralAccelerationNearOneG) {
  lh::ImuOrientation baseline, filtered;
  for (int i = 0; i <= 1050; ++i) {
    auto s = Sample(i * 0.004);
    if (i > 1000) s.accel[0] = 2;
    baseline.Add(s);
    filtered.Add(s, true, nullptr, false, true);
  }
  EXPECT_GT(baseline.attitude.angularDistance(Q::Identity()), 0.02);
  EXPECT_LT(filtered.attitude.angularDistance(Q::Identity()), 0.002);
  for (int i = 1051; i <= 5000; ++i)
    filtered.Add(Sample(i * 0.004), true, nullptr, false, true);
  EXPECT_LT(filtered.attitude.angularDistance(Q::Identity()), 0.001);
}

TEST(ImuOrientation, AdaptiveAccelRecoversTiltAndPreservesYawThroughClipping) {
  lh::ImuOrientation f;
  for (int i = 0; i <= 1000; ++i) f.Add(Sample(i * 0.004), true, nullptr, false, true);
  f.attitude = Q(Eigen::AngleAxisd(0.1, V::UnitX()));
  for (int i = 1001; i <= 5000; ++i) f.Add(Sample(i * 0.004), true, nullptr, false, true);
  EXPECT_LT(f.attitude.angularDistance(Q::Identity()), 0.002);
  const Q start = f.attitude;
  for (int i = 5001; i <= 5251; ++i) {
    auto s = Sample(i * 0.004, i <= 5250 ? 1 : 0);
    s.saturated = 1;
    s.accel[0] = 80;
    f.Add(s, true, nullptr, false, true);
  }
  EXPECT_NEAR(f.attitude.angularDistance(start), 1, 1e-8);
}

TEST(ImuOrientation, AccelProfileAppliedPerSerialBeforeStartup) {
  imu::Comparison c;
  imu::GyroProfile profile{Eigen::Matrix3d::Identity()};
  profile.accel = imu::AccelProfile{V(0.2, 0, 0), V(1, 1.02, 1)};
  c.calibration.emplace("a", profile);
  for (int i = 0; i <= 1000; ++i) {
    auto s = Sample(i * .004);
    s.accel = {0.2, 9.81 / 1.02, 0};
    for (auto id : {"a", "b"}) c.Add(id, s, std::nullopt);
  }
  EXPECT_TRUE(c.tracks.at("a").filter.ready);
  EXPECT_NEAR(c.tracks.at("a").filter.attitude.angularDistance(Q::Identity()), 0, 1e-9);
  EXPECT_GT(c.tracks.at("b").filter.attitude.angularDistance(Q::Identity()), .01);
}

TEST(ImuOrientation, VibrationGuardPreservesGyroAndResumesLearning) {
  lh::ImuOrientation f;
  for (int i = 0; i <= 1500; ++i) f.Add(Sample(i*.004), true, nullptr, false, true, true);
  ASSERT_TRUE(f.Learning());
  for (int i = 1501; i <= 2000; ++i) {
    auto s = Sample(i*.004, 1);
    s.accel[0] = i % 2 ? 2 : -2;
    f.Add(s, true, nullptr, false, true, true);
  }
  EXPECT_TRUE(f.VibrationHold());
  EXPECT_FALSE(f.Learning());
  for (int i = 2001; i <= 3000; ++i) f.Add(Sample(i*.004), true, nullptr, false, true, true);
  EXPECT_FALSE(f.VibrationHold());
  EXPECT_TRUE(f.Learning());
  EXPECT_NEAR(f.attitude.angularDistance(Q(Eigen::AngleAxisd(2,V::UnitY()))), 0, 1e-4);
}

TEST(ImuOrientation, GuardInterruptsRestOnIsolatedAcceleration) {
  lh::ImuOrientation f;
  for (int i = 0; i <= 1500; ++i) f.Add(Sample(i*.004), true, nullptr, false, true, true);
  ASSERT_TRUE(f.Learning());
  auto s = Sample(6.004);
  s.accel[2] = 0.2;
  f.Add(s, true, nullptr, false, true, true);
  EXPECT_FALSE(f.Learning());
  EXPECT_FALSE(f.VibrationHold());
  EXPECT_TRUE(f.ready);
}

TEST(ImuOrientation, SplitTiltPreservesYawAndResetsOnGap) {
  lh::ImuOrientation f;
  for (int i = 0; i <= 1251; ++i)
    f.Add(Sample(i*.004, i > 1000 && i <= 1250 ? 1 : 0), true, nullptr, false, false, false, true);
  EXPECT_NEAR(f.attitude.angularDistance(Q(Eigen::AngleAxisd(1,V::UnitY()))), 0, 1e-8);
  for (int i = 1500; i <= 2500; ++i)
    f.Add(Sample(i*.004), true, nullptr, false, false, false, true);
  EXPECT_TRUE(f.ready);
  EXPECT_NEAR(f.attitude.angularDistance(Q::Identity()), 0, 1e-8);
}

TEST(ImuOrientation, OpticalCalibrationNeedsCoherentFreshReferences) {
  imu::OpticalCalibration c;
  const Q offset(Eigen::AngleAxisd(.08, V::UnitY()));
  for (int i = 0; i < 30; ++i) c.Observe(i*.01, i%2 ? offset : Q::Identity(), Q::Identity());
  EXPECT_EQ(c.Updates(), 0u);
  for (int i = 30; i <= 900; ++i) c.Observe(i*.01, offset, Q::Identity());
  ASSERT_LT(c.Correction().angularDistance(offset), .001);
  const auto updates = c.Updates();
  c.Observe(9, Q::Identity(), Q::Identity());
  c.Observe(9.01, Q(Eigen::AngleAxisd(1.,V::UnitY())), Q::Identity());
  c.Observe(15, Q::Identity(), Q::Identity());
  EXPECT_EQ(c.Updates(), updates);
}

TEST(ImuOrientation, AssistedTrackKeepsIndependentHistoryAndFreezesOnLoss) {
  imu::Track t;
  t.assist = true;
  const Q offset(Eigen::AngleAxisd(.05, V::UnitY()));
  for (int i = 0; i <= 5500; ++i)
    t.Add(Sample(i*.004), imu::Ref{i*.004, i > 3500 ? offset : Q::Identity()});
  ASSERT_GT(t.angle, 2.);
  EXPECT_LT(t.assistedAngle, .01);
  const Q last = t.calibration.Correction();
  for (int i = 5501; i <= 6200; ++i) t.Add(Sample(i*.004), {});
  EXPECT_FALSE(t.comparing);
  EXPECT_NEAR(t.filter.attitude.angularDistance(Q::Identity()), 0, 1e-8);
  EXPECT_NEAR(t.calibration.Correction().angularDistance(last), 0, 1e-8);
  t.Reset(true);
  EXPECT_EQ(t.calibration.Updates(), 0u);
}
}  // namespace

#include "openvr/imu_fallback.hpp"

namespace {
TEST(ImuFallback, KeepTrackedPointRotateAndRecover) {
  lh::openvr::ImuFallback f({"foot"}, {});
  lh::DeviceUpdate u;
  u.connected = true;
  u.serial = "foot";
  u.pose.valid = true;
  u.pose.state = lh::TrackingState::Tracking;
  u.pose.worldFromImu.position = {1,2,3};
  u.pose.imuFromHead.position = {0.1,0,0};
  lh::DevicePose out;
  for (int i=0; i<=1000; ++i) f.Observe(u.serial, Sample(i*.004), true, i*.004);
  EXPECT_STREQ(f.Apply(u,4,out),"optical");
  EXPECT_FALSE(out.valid);
  u.pose.valid = false;
  u.pose.state = lh::TrackingState::Lost;
  for (int i=1001; i<=1250; ++i) {
    f.Observe(u.serial, Sample(i*.004,1), false, i*.004);
    ASSERT_STREQ(f.Apply(u,i*.004,out),"imu");
  }
  ASSERT_TRUE(out.valid);
  EXPECT_NEAR(out.worldFromImu.orientation[2],std::sin(.5),.003);
  EXPECT_NEAR(out.worldFromHead.position[0],1.1,1e-9);
  EXPECT_NEAR(out.worldFromImu.position[2],3+.1*std::sin(1.),.001);
  EXPECT_EQ(out.hostTime,5);
  u.pose.valid = true;
  u.pose.state = lh::TrackingState::Tracking;
  u.pose.worldFromImu.position[0] = 3;
  for (int i=1251; i<=1315; ++i) {
    f.Observe(u.serial, Sample(i*.004), true, i*.004);
    out = {};
    EXPECT_STREQ(f.Apply(u,i*.004,out),i<1314 ? "recover":"optical");
    if (i==1282) { EXPECT_NEAR(out.worldFromHead.position[0],2.1,.02); }
  }
  EXPECT_FALSE(out.valid);
  EXPECT_STREQ(f.Apply(u,6,out),"unarmed");
  f.Observe(u.serial,Sample(5.264),false,6.01);
  EXPECT_STREQ(f.Apply(u,6.01,out),"unarmed");
}

TEST(ImuFallback, RequiresFreshAnchorAndConnectedListedDevice) {
  lh::openvr::ImuFallback f({"foot"}, {});
  lh::DeviceUpdate u;
  lh::DevicePose out;
  u.serial = "other";
  EXPECT_EQ(f.Apply(u,0,out),nullptr);
  u.serial = "foot";
  u.role = lh::DeviceRole::Hmd;
  EXPECT_EQ(f.Apply(u,0,out),nullptr);
  u.role = lh::DeviceRole::Tracker;
  u.connected = true;
  u.pose.state = lh::TrackingState::Lost;
  for (int i=0;i<=1000;++i) f.Observe(u.serial,Sample(i*.004),false,i*.004);
  EXPECT_STREQ(f.Apply(u,4,out),"unarmed");
  u.connected = false;
  EXPECT_STREQ(f.Apply(u,4,out),"offline");
  EXPECT_FALSE(out.valid);
}
}  // namespace
