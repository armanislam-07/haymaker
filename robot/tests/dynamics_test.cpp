#include "robot/sim/vehicle.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace robot::sim {
namespace {

constexpr DynamicsConfig config{100, 0.5, 2.0, 3.0, 1.0};
constexpr double tolerance = 1e-12;

TEST(Dynamics, StartsAtRestOnGround)
{
    Vehicle vehicle{config};
    ASSERT_TRUE(vehicle.step());
    ASSERT_TRUE(vehicle.step());
    const auto pose = vehicle.ground_truth();
    EXPECT_EQ(pose.sampled_at, 200U);
    EXPECT_EQ(pose.frame, Frame::property_enu);
    EXPECT_DOUBLE_EQ(pose.position_m.z, 0.0);
    EXPECT_DOUBLE_EQ(pose.velocity_mps.x, 0.0);
    EXPECT_DOUBLE_EQ(pose.body_to_property.w, 1.0);
    EXPECT_TRUE(vehicle.status().landed);
}

TEST(Dynamics, SaturatesAccelerationByVectorMagnitude)
{
    Vehicle vehicle{config, {0, 0, 1}};
    ASSERT_EQ(vehicle.submit({{1.8, 2.4, 0}, 0, 1, 300}), CommandResult::accepted);
    for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(vehicle.step());
    }
    const auto pose = vehicle.ground_truth();
    // A 3-4-5 direction and three 0.2 m/s increments give 0.6 m/s total.
    // The integrated distance is 0.1 * (0.2 + 0.4 + 0.6) = 0.12 m.
    EXPECT_NEAR(pose.velocity_mps.x, 0.36, tolerance);
    EXPECT_NEAR(pose.velocity_mps.y, 0.48, tolerance);
    EXPECT_NEAR(pose.position_m.x, 0.072, tolerance);
    EXPECT_NEAR(pose.position_m.y, 0.096, tolerance);
    EXPECT_DOUBLE_EQ(pose.position_m.z, 1.0);
}

TEST(Dynamics, MatchesDiscreteFirstOrderResponseThenBrakesAtExpiry)
{
    Vehicle vehicle{config};
    ASSERT_EQ(vehicle.submit({{0.5, 0, 0}, 0, 1, 300}), CommandResult::accepted);
    ASSERT_TRUE(vehicle.step());
    ASSERT_TRUE(vehicle.step());
    ASSERT_TRUE(vehicle.step());
    EXPECT_NEAR(vehicle.ground_truth().velocity_mps.x, 0.244, tolerance);
    EXPECT_NEAR(vehicle.ground_truth().position_m.x, 0.0524, tolerance);
    ASSERT_TRUE(vehicle.step());
    EXPECT_NEAR(vehicle.ground_truth().velocity_mps.x, 0.1952, tolerance);
    EXPECT_NEAR(vehicle.ground_truth().position_m.x, 0.07192, tolerance);
}

TEST(Dynamics, DoesNotOvershootVelocityWithShortTimeConstant)
{
    Vehicle vehicle{{100, 0.001, 100.0, 3.0, 1.0}};
    ASSERT_EQ(vehicle.submit({{1, 0, 0}, 0, 1, 200}), CommandResult::accepted);
    ASSERT_TRUE(vehicle.step());
    EXPECT_DOUBLE_EQ(vehicle.ground_truth().velocity_mps.x, 1.0);
    ASSERT_TRUE(vehicle.step());
    EXPECT_DOUBLE_EQ(vehicle.ground_truth().velocity_mps.x, 1.0);
}

TEST(Dynamics, AscentAndGroundContactChangeLandedStatus)
{
    Vehicle vehicle{config};
    ASSERT_EQ(vehicle.submit({{0, 0, 1}, 0, 1, 100}), CommandResult::accepted);
    ASSERT_TRUE(vehicle.step());
    EXPECT_FALSE(vehicle.status().landed);
    EXPECT_NEAR(vehicle.ground_truth().position_m.z, 0.02, tolerance);
    ASSERT_EQ(vehicle.submit({{0, 0, -3}, 0, 2, 500}), CommandResult::accepted);
    ASSERT_TRUE(vehicle.step());
    ASSERT_TRUE(vehicle.step());
    ASSERT_TRUE(vehicle.step());
    EXPECT_TRUE(vehicle.status().landed);
    EXPECT_DOUBLE_EQ(vehicle.ground_truth().position_m.z, 0.0);
    EXPECT_DOUBLE_EQ(vehicle.ground_truth().velocity_mps.z, 0.0);
}

TEST(Dynamics, YawTakesShortArcAndHoldsAfterExpiry)
{
    Vehicle vehicle{{100, 0.5, 2, 3, 1}};
    ASSERT_EQ(vehicle.submit({{}, 3.0, 1, 3000}), CommandResult::accepted);
    for (int i = 0; i < 30; ++i) {
        ASSERT_TRUE(vehicle.step());
    }
    ASSERT_EQ(vehicle.submit({{}, -3.0, 2, 3100}), CommandResult::accepted);
    ASSERT_TRUE(vehicle.step());
    const auto orientation = vehicle.ground_truth().body_to_property;
    EXPECT_NEAR(orientation.w, std::cos(1.55), tolerance);
    EXPECT_NEAR(orientation.z, std::sin(1.55), tolerance);
    EXPECT_DOUBLE_EQ(orientation.x, 0.0);
    EXPECT_DOUBLE_EQ(orientation.y, 0.0);
    ASSERT_TRUE(vehicle.step());
    EXPECT_DOUBLE_EQ(vehicle.ground_truth().body_to_property.z, orientation.z);
}

TEST(Dynamics, RejectsInvalidInputAndPreservesPreviousCommand)
{
    EXPECT_THROW((Vehicle{{0, 0.5, 2, 3, 1}}), std::invalid_argument);
    EXPECT_THROW((Vehicle{config, {0, 0, -1}}), std::invalid_argument);
    Vehicle vehicle{config};
    ASSERT_EQ(vehicle.submit({{1, 0, 0}, 0, 4, 200}), CommandResult::accepted);
    EXPECT_EQ(vehicle.submit({{}, 0, 4, 500}), CommandResult::rejected);
    EXPECT_EQ(vehicle.submit({{3, 3, 0}, 0, 5, 500}), CommandResult::rejected);
    EXPECT_EQ(vehicle.submit({{}, 0, 5, 0}), CommandResult::rejected);
    EXPECT_EQ(vehicle.submit({{}, std::numeric_limits<double>::quiet_NaN(), 5, 500}),
              CommandResult::rejected);
    ASSERT_TRUE(vehicle.step());
    EXPECT_NEAR(vehicle.ground_truth().velocity_mps.x, 0.2, tolerance);
}

TEST(Dynamics, CommandExpiringWithinStepDoesNotMoveVehicle)
{
    Vehicle vehicle{config};
    ASSERT_EQ(vehicle.submit({{1, 0, 0}, 1, 1, 99}), CommandResult::accepted);
    ASSERT_TRUE(vehicle.step());
    EXPECT_DOUBLE_EQ(vehicle.ground_truth().position_m.x, 0.0);
    EXPECT_DOUBLE_EQ(vehicle.ground_truth().body_to_property.z, 0.0);
}

TEST(Dynamics, NonfiniteIntegrationLeavesStateUnchanged)
{
    constexpr double largest = std::numeric_limits<double>::max();
    Vehicle vehicle{{2000, 1, largest, largest, 1}, {largest, 0, 0}};
    ASSERT_EQ(vehicle.submit({{largest, 0, 0}, 1, 1, 2000}), CommandResult::accepted);
    EXPECT_FALSE(vehicle.step());
    const auto truth = vehicle.ground_truth();
    EXPECT_EQ(truth.sampled_at, 0U);
    EXPECT_DOUBLE_EQ(truth.position_m.x, largest);
    EXPECT_DOUBLE_EQ(truth.velocity_mps.x, 0.0);
    EXPECT_DOUBLE_EQ(truth.body_to_property.z, 0.0);
}

TEST(Dynamics, ClockOverflowLeavesStateUnchanged)
{
    constexpr auto max_time = std::numeric_limits<Milliseconds>::max();
    Vehicle vehicle{{max_time, 1, 1, 1, 1}};
    ASSERT_TRUE(vehicle.step());
    EXPECT_FALSE(vehicle.step());
    EXPECT_EQ(vehicle.now(), max_time);
    EXPECT_DOUBLE_EQ(vehicle.ground_truth().position_m.x, 0.0);
}

TEST(SimLocalization, ReportsCaptureFrameAgeLossAndRecovery)
{
    Vehicle vehicle{config, {2, 3, 4}};
    Localization sensor{vehicle, 100, {0.25, -0.5, 1}};
    const ILocalization& localization = sensor;
    EXPECT_FALSE(localization.latest_pose());
    sensor.capture();
    ASSERT_TRUE(vehicle.step());
    auto estimate = localization.latest_pose();
    ASSERT_TRUE(estimate);
    EXPECT_EQ(estimate->frame, Frame::property_enu);
    EXPECT_EQ(estimate->sampled_at, 0U);
    EXPECT_EQ(estimate->health, EstimateHealth::degraded);
    EXPECT_DOUBLE_EQ(estimate->position_m.x, 2.25);
    EXPECT_DOUBLE_EQ(estimate->position_m.y, 2.5);
    EXPECT_DOUBLE_EQ(estimate->position_m.z, 5.0);
    EXPECT_DOUBLE_EQ(vehicle.ground_truth().position_m.x, 2.0);
    ASSERT_TRUE(vehicle.step());
    estimate = localization.latest_pose();
    ASSERT_TRUE(estimate);
    EXPECT_EQ(estimate->sampled_at, 0U);
    EXPECT_EQ(estimate->health, EstimateHealth::invalid);
    sensor.disconnect();
    EXPECT_FALSE(localization.latest_pose());
    sensor.capture();
    ASSERT_TRUE(localization.latest_pose());
    EXPECT_EQ(localization.latest_pose()->sampled_at, 200U);
    EXPECT_EQ(localization.latest_pose()->health, EstimateHealth::degraded);
}

TEST(DynamicsIntegration, PoseFeedbackMovesPointMassTowardGoalWithinLimits)
{
    Vehicle vehicle{config, {0, 0, 1}};
    Localization sensor{vehicle, 0};
    IFlightControl& flight = vehicle;
    const ILocalization& localization = sensor;
    for (std::uint64_t i = 1; i <= 100; ++i) {
        sensor.capture();
        const auto before = localization.latest_pose();
        ASSERT_TRUE(before);
        ASSERT_EQ(before->health, EstimateHealth::healthy);
        const double velocity = std::clamp(2.0 - before->position_m.x, -1.0, 1.0);
        ASSERT_EQ(flight.submit({{velocity, 0, 0}, 0, i, vehicle.now() + 100}),
                  CommandResult::accepted);
        ASSERT_TRUE(vehicle.step());
        const auto after = vehicle.ground_truth();
        EXPECT_LE(std::abs(after.velocity_mps.x - before->velocity_mps.x), 0.2 + tolerance);
        EXPECT_LE(std::abs(after.velocity_mps.x), 1.0 + tolerance);
        EXPECT_DOUBLE_EQ(after.position_m.z, 1.0);
        EXPECT_DOUBLE_EQ(after.position_m.y, 0.0);
    }
    EXPECT_NEAR(vehicle.ground_truth().position_m.x, 2.0, 0.01);
    EXPECT_NEAR(vehicle.ground_truth().velocity_mps.x, 0.0, 0.01);
}

}  // namespace
}  // namespace robot::sim
