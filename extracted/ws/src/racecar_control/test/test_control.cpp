#include "racecar_control/control.hpp"
#include <gtest/gtest.h>
#include <array>
#include <limits>

using namespace racecar_control;
namespace {
Command run(CommandGate & gate, Source source, double v, double omega) {
  Command out;
  for (int i=0; i<60; ++i) {
    const double t = i*0.02;
    gate.receive(source, v, omega, t); out = gate.tick(t, true, true);
  }
  return out;
}
ScanResult scan(ScanProjector & projector, const std::vector<float> & values,
                double min=0, double increment=0.1, double yaw=0) {
  return projector.project(values.data(), values.size(), min, increment, 0.1, 20,
                           0.15, 0, yaw, 0.25, 0.44, 0.11);
}
}
TEST(Control, LowSpeedIsNeverBoosted) {
  CommandGate gate; const auto out = run(gate, Source::Navigation, 0.1, 0.02);
  EXPECT_DOUBLE_EQ(out.speed, .1); EXPECT_NEAR(out.steering, std::atan(.33*.02/.1), 1e-12);
}
TEST(Control, SpeedLimitPreservesCurvature) {
  CommandGate gate; const auto out = run(gate, Source::Navigation, 1., .4);
  EXPECT_DOUBLE_EQ(out.speed, .3); EXPECT_NEAR(out.steering, std::atan(.33*.4), 1e-12);
}
TEST(Control, MissingCommandStopsImmediately) {
  CommandGate gate; ASSERT_GT(run(gate, Source::Navigation, .3, 0).speed, 0);
  EXPECT_DOUBLE_EQ(gate.tick(1.5, true, true).speed, 0);
}
TEST(Control, ManualHasPriority) {
  CommandGate gate; gate.receive(Source::Navigation, .3, 0, 0); gate.receive(Source::Manual, .1, 0, 0);
  EXPECT_EQ(gate.tick(0, true, true).source, Source::Manual);
}
TEST(Control, ExpiredManualFallsBackToFreshNavigation) {
  CommandGate gate; gate.receive(Source::Manual, .1, 0, 0); gate.receive(Source::Navigation, .3, 0, .3);
  EXPECT_EQ(gate.tick(.3, true, true).source, Source::Navigation);
}
TEST(Control, DisabledClearsBufferedCommand) {
  CommandGate gate; gate.receive(Source::Navigation, .3, 0, 0);
  EXPECT_DOUBLE_EQ(gate.tick(0, false, true).speed, 0);
  EXPECT_DOUBLE_EQ(gate.tick(.02, true, true).speed, 0);
}
TEST(Control, MissingSensorClearsBufferedCommand) {
  CommandGate gate; gate.receive(Source::Navigation, .3, 0, 0);
  EXPECT_DOUBLE_EQ(gate.tick(0, true, false).speed, 0);
  EXPECT_DOUBLE_EQ(gate.tick(.02, true, true).speed, 0);
}
TEST(Control, StopAndReleaseRequireNewCommand) {
  CommandGate gate; gate.receive(Source::Navigation, .3, 0, 0);
  gate.set_stop(true); EXPECT_DOUBLE_EQ(gate.tick(0, true, true).speed, 0);
  gate.set_stop(false); EXPECT_DOUBLE_EQ(gate.tick(.02, true, true).speed, 0);
}
TEST(Control, InvalidNumbersCancelAllSources) {
  for (double invalid : {infinity, -infinity, std::numeric_limits<double>::quiet_NaN()}) {
    CommandGate gate; gate.receive(Source::Navigation, .3, 0, 0);
    EXPECT_FALSE(gate.receive(Source::Manual, invalid, 0, .01));
    EXPECT_DOUBLE_EQ(gate.tick(.02, true, true).speed, 0);
  }
}
TEST(Control, InvalidAngularRateCancelsMotion) {
  CommandGate gate; gate.receive(Source::Navigation, .3, 0, 0);
  EXPECT_FALSE(gate.receive(Source::Navigation, .3, infinity, .01));
  EXPECT_DOUBLE_EQ(gate.tick(.02, true, true).speed, 0);
}
TEST(Control, PureRotationDoesNotMoveCar) {
  CommandGate gate; EXPECT_DOUBLE_EQ(run(gate, Source::Navigation, 0, 1).speed, 0);
}
TEST(Control, NavigationNeverReverses) {
  CommandGate gate; EXPECT_DOUBLE_EQ(run(gate, Source::Navigation, -.1, 0).speed, 0);
}
TEST(Control, ReverseSteeringUsesBicycleSign) {
  CommandGate gate; const auto out = run(gate, Source::Manual, -.1, .02);
  EXPECT_DOUBLE_EQ(out.speed, -.1); EXPECT_LT(out.steering, 0);
}
TEST(Control, DirectionChangeCrossesZeroImmediately) {
  CommandGate gate; run(gate, Source::Manual, .2, .1);
  gate.receive(Source::Manual, -.1, .1, 1.2);
  EXPECT_DOUBLE_EQ(gate.tick(1.2, true, true).speed, 0);
  gate.receive(Source::Manual, -.1, .1, 1.22);
  EXPECT_LT(gate.tick(1.22, true, true).speed, 0);
}
TEST(Control, ObstacleStopsWithoutAccelerationRamp) {
  CommandGate gate; run(gate, Source::Navigation, .3, 0);
  gate.receive(Source::Navigation, .3, 0, 1.2);
  const auto out = gate.tick(1.2, true, true, .3, infinity);
  EXPECT_DOUBLE_EQ(out.speed, 0); EXPECT_EQ(out.source, Source::Obstacle);
}
TEST(Control, RearObstacleOnlyBlocksReverse) {
  CommandGate gate; gate.receive(Source::Manual, -.1, 0, 0);
  EXPECT_DOUBLE_EQ(gate.tick(0, true, true, infinity, .1).speed, 0);
  gate.receive(Source::Manual, .1, 0, .02);
  EXPECT_GT(gate.tick(.02, true, true, infinity, .1).speed, 0);
}
TEST(Control, AccelerationAndSteeringRatesAreBounded) {
  CommandGate gate; gate.receive(Source::Navigation, .3, 1, 0);
  const auto out = gate.tick(0, true, true);
  EXPECT_LE(out.speed, .35*.02+1e-12); EXPECT_LE(out.steering, .8*.02+1e-12);
}
TEST(Control, SteeringNeverExceedsConfiguredLimit) {
  CommandGate gate; EXPECT_DOUBLE_EQ(run(gate, Source::Navigation, .3, 100).steering, .42);
}
TEST(Control, FutureDatedCommandIsRejectedUntilFresh) {
  CommandGate gate; gate.receive(Source::Navigation, .3, 0, 10);
  EXPECT_DOUBLE_EQ(gate.tick(0, true, true).speed, 0);
}
TEST(Control, InvalidLimitsAreRejected) {
  Limits limits; limits.wheelbase = 0; EXPECT_THROW(CommandGate{limits}, std::invalid_argument);
  limits = {}; limits.max_steering = 2; EXPECT_THROW(CommandGate{limits}, std::invalid_argument);
  limits = {}; limits.braking = infinity; EXPECT_THROW(CommandGate{limits}, std::invalid_argument);
}
TEST(Scan, FrontCoordinatesRespectVehicleNose) {
  ScanProjector projector; const auto result = scan(projector, {1.f});
  EXPECT_TRUE(result.valid); EXPECT_NEAR(result.front, .71, 1e-12); EXPECT_EQ(result.rear, infinity);
}
TEST(Scan, RotatedLidarMapsForwardBeamToRear) {
  ScanProjector projector; const auto result = scan(projector, {1.f}, 0, .1, 3.141592653589793);
  EXPECT_TRUE(result.valid); EXPECT_EQ(result.front, infinity); EXPECT_NEAR(result.rear, .74, 1e-12);
}
TEST(Scan, InvalidRangesDoNotUnlockMotor) {
  ScanProjector projector;
  EXPECT_FALSE(scan(projector, {}).valid); EXPECT_FALSE(scan(projector, {0.f, -1.f}).valid);
  EXPECT_FALSE(scan(projector, {std::numeric_limits<float>::quiet_NaN()}).valid);
  EXPECT_FALSE(scan(projector, {-std::numeric_limits<float>::infinity()}).valid);
}
TEST(Scan, PositiveInfinityRepresentsNoReturn) {
  ScanProjector projector; const auto result = scan(projector, {std::numeric_limits<float>::infinity()});
  EXPECT_TRUE(result.valid); EXPECT_EQ(result.front, infinity); EXPECT_EQ(result.rear, infinity);
}
TEST(Scan, InvalidAngularGeometryDoesNotUnlockMotor) {
  ScanProjector projector;
  EXPECT_FALSE(scan(projector, {1.f}, infinity).valid);
  EXPECT_FALSE(scan(projector, {1.f}, 0, 0).valid);
  EXPECT_FALSE(scan(projector, {1.f}, 0, .1, infinity).valid);
}
TEST(Scan, CacheInvalidatesWhenAnglesChange) {
  ScanProjector projector; EXPECT_LT(scan(projector, {1.f}).front, infinity);
  const auto result = scan(projector, {1.f}, 3.141592653589793);
  EXPECT_EQ(result.front, infinity); EXPECT_LT(result.rear, infinity);
}
TEST(Scan, CacheResizesWhenSampleCountChanges) {
  ScanProjector projector; scan(projector, {1.f});
  EXPECT_TRUE(scan(projector, {1.f, 2.f, 3.f}).valid);
}
TEST(Scan, UnboundedInputSizeIsRejected) {
  ScanProjector projector; std::vector<float> oversized(32769, 1.f);
  EXPECT_FALSE(scan(projector, oversized).valid);
}
