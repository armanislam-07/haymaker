#include "robot/motion_controller.hpp"
#include "robot/sim/vehicle.hpp"

#include "support/mock_flight_control.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace robot {
namespace {

constexpr TrajectoryLimits limits{0.8, 1, 3, 0.9, 1.1, 0.25};
constexpr MotionConfig control{2, 1.2, 2, 0.23, 0.6, 0.025, 0.025, 0.25, 20, 30, 20};

const OccupancyGrid map{{3, 2, 0, 0, 1, 1}, {{0, 0}, {3, 2}}, 0, 42,
                        {Occupancy::free, Occupancy::free, Occupancy::occupied,
                         Occupancy::free, Occupancy::free, Occupancy::free}};

TEST(Trajectory, MatchesIndependentQuinticExtrema)
{
    // A unit segment taking 2 s reaches 15/16 m/s at the midpoint,
    // 5/(2 sqrt(3)) m/s² at (3-sqrt(3))/6, and 7.5 m/s³ at the start.
    const auto path = plan_grid_path(map, {0, 0}, {1, 0});
    ASSERT_TRUE(path.path);
    const auto trajectory = Trajectory::generate(map, *path.path, {0.9375, 2, 8, 1, 1, 0.25});
    ASSERT_TRUE(trajectory);
    EXPECT_NEAR(trajectory->duration_s(), 2, 1e-12);
    const auto initial = trajectory->sample(0);
    const auto midpoint = trajectory->sample(1);
    const auto peak = trajectory->sample(1 - 1 / std::sqrt(3.0));
    ASSERT_TRUE(initial && midpoint && peak);
    EXPECT_NEAR(initial->jerk_mps3.x, 7.5, 1e-12);
    EXPECT_NEAR(midpoint->position_m.x, 1, 1e-12);
    EXPECT_NEAR(midpoint->velocity_mps.x, 0.9375, 1e-12);
    EXPECT_NEAR(peak->acceleration_mps2.x, 2.5 / std::sqrt(3.0), 1e-12);
}

TEST(Trajectory, AccelerationAndJerkCanIndependentlySetDuration)
{
    const GridPath path{42, {{0, 0}, {1, 0}}, 1};
    const auto acceleration = Trajectory::generate(map, path, {10, 1, 100, 1, 1, 0});
    const auto jerk = Trajectory::generate(map, path, {10, 10, 1, 1, 1, 0});
    ASSERT_TRUE(acceleration && jerk);
    EXPECT_NEAR(acceleration->duration_s(), std::sqrt(10 / std::sqrt(3.0)), 1e-12);
    EXPECT_NEAR(jerk->duration_s(), std::cbrt(60.0), 1e-12);
    const auto start = jerk->sample(0);
    ASSERT_TRUE(start);
    EXPECT_NEAR(start->jerk_mps3.x, 1, 1e-12);
}

TEST(Trajectory, SamplesStayWithinLimitsAndStopAtCorner)
{
    const GridPath path{42, {{0, 0}, {1, 0}, {1, 1}}, 2};
    const auto trajectory = Trajectory::generate(map, path, limits);
    ASSERT_TRUE(trajectory);
    const auto corner = trajectory->sample(trajectory->duration_s() / 2);
    ASSERT_TRUE(corner);
    EXPECT_NEAR(corner->position_m.x, 1.5, 1e-12);
    EXPECT_NEAR(corner->position_m.y, 0.5, 1e-12);
    EXPECT_NEAR(corner->velocity_mps.x, 0, 1e-12);
    EXPECT_NEAR(corner->acceleration_mps2.y, 0, 1e-12);
    for (int i = 0; i <= 1000; ++i) {
        const auto sample = trajectory->sample(trajectory->duration_s() * i / 1000);
        ASSERT_TRUE(sample);
        EXPECT_LE(std::hypot(sample->velocity_mps.x, sample->velocity_mps.y), 0.8 + 1e-12);
        EXPECT_LE(std::hypot(sample->acceleration_mps2.x, sample->acceleration_mps2.y), 1 + 1e-12);
        EXPECT_LE(std::hypot(sample->jerk_mps3.x, sample->jerk_mps3.y), 3 + 1e-12);
        EXPECT_DOUBLE_EQ(sample->position_m.z, 1);
        EXPECT_DOUBLE_EQ(sample->yaw_rad, 0.25);
    }
}

TEST(Trajectory, RejectsBlockedStaleAndOutOfAltitudePaths)
{
    EXPECT_FALSE(Trajectory::generate(map, {42, {{1, 0}, {2, 0}}, 1}, limits));
    EXPECT_FALSE(Trajectory::generate(map, {41, {{0, 0}}, 0}, limits));
    EXPECT_FALSE(Trajectory::generate(map, {42, {{0, 0}}, 0}, {1, 1, 1, 2, 3, 0}));
    EXPECT_FALSE(Trajectory::generate(map, {42, {{0, 0}}, 0}, {0, 1, 1, 0, 3, 0}));
    const auto hold = Trajectory::generate(map, {42, {{0, 0}}, 0}, limits);
    ASSERT_TRUE(hold);
    EXPECT_DOUBLE_EQ(hold->duration_s(), 0);
    EXPECT_FALSE(hold->sample(std::numeric_limits<double>::quiet_NaN()));
}

class PoseSource final : public ILocalization {
public:
    std::optional<PoseEstimate> latest_pose() const noexcept override { return pose; }
    std::optional<PoseEstimate> pose{
        PoseEstimate{0, Frame::property_enu, {0.5, 0.5, 1}, {}, {}, EstimateHealth::healthy}};
};

class ControllerTest : public ::testing::Test {
protected:
    void start()
    {
        flight.reported = {0, FlightMode::offboard, true, false, 0.8};
        auto trajectory = Trajectory::generate(map, {42, {{0, 0}, {1, 0}}, 1}, limits);
        ASSERT_TRUE(trajectory);
        ASSERT_TRUE(controller.start(*trajectory));
    }

    test::ManualClock clock;
    PoseSource source;
    test::MockFlightControl flight{clock};
    MotionController controller{clock, source, flight, control};
};

TEST_F(ControllerTest, RejectsMovingJoin)
{
    source.pose->velocity_mps.y = 0.1;
    auto trajectory = Trajectory::generate(map, {42, {{0, 0}}, 0}, limits);
    ASSERT_TRUE(trajectory);
    EXPECT_FALSE(controller.start(*trajectory));
    EXPECT_EQ(controller.status(), MotionStatus::infeasible_join);
    EXPECT_FALSE(flight.last_accepted);
}

TEST_F(ControllerTest, MissedDeadlineFaultsWithoutDispatch)
{
    ASSERT_NO_FATAL_FAILURE(start());
    clock.time = 31;
    EXPECT_EQ(controller.tick(42), MotionStatus::timing_fault);
    EXPECT_FALSE(flight.last_accepted);
}

TEST_F(ControllerTest, DeadlineFaultDoesNotRenewPreviouslyAcceptedCommand)
{
    ASSERT_NO_FATAL_FAILURE(start());
    clock.time = 20;
    EXPECT_EQ(controller.tick(42), MotionStatus::tracking);
    ASSERT_TRUE(flight.last_accepted);
    clock.time = 51;
    EXPECT_EQ(controller.tick(42), MotionStatus::timing_fault);
    EXPECT_EQ(flight.last_accepted->sequence, 1U);
    EXPECT_LT(flight.last_accepted->expires_at, clock.time);
}

TEST_F(ControllerTest, AltitudeViolationVetoesDispatchWithinPositionTolerance)
{
    ASSERT_NO_FATAL_FAILURE(start());
    source.pose->position_m.z = 1.11;
    EXPECT_EQ(controller.tick(42), MotionStatus::tracking_error);
    EXPECT_FALSE(flight.last_accepted);
}

TEST_F(ControllerTest, ChangedMapVetoesDispatch)
{
    ASSERT_NO_FATAL_FAILURE(start());
    EXPECT_EQ(controller.tick(43), MotionStatus::stale_map);
    EXPECT_FALSE(flight.last_accepted);
}

TEST_F(ControllerTest, StalePoseFaultsEvenWhenFlightTelemetryIsFresh)
{
    ASSERT_NO_FATAL_FAILURE(start());
    clock.time = 21;
    flight.reported.sampled_at = 21;
    EXPECT_EQ(controller.tick(42), MotionStatus::invalid_pose);
    EXPECT_FALSE(flight.last_accepted);
}

TEST_F(ControllerTest, RejectsVelocityDivergenceAtCorrectPosition)
{
    ASSERT_NO_FATAL_FAILURE(start());
    source.pose->velocity_mps.z = 0.61;
    EXPECT_EQ(controller.tick(42), MotionStatus::tracking_error);
    EXPECT_FALSE(flight.last_accepted);
}

TEST_F(ControllerTest, PositionOutsideTrackingEnvelopeVetoesDispatch)
{
    ASSERT_NO_FATAL_FAILURE(start());
    source.pose->position_m.y = 0.74;
    EXPECT_EQ(controller.tick(42), MotionStatus::tracking_error);
    EXPECT_FALSE(flight.last_accepted);
}

TEST_F(ControllerTest, PositiveTickSlewsCommandAndSetsExpiry)
{
    ASSERT_NO_FATAL_FAILURE(start());
    clock.time = 20;
    source.pose->position_m.x = 0.3;
    EXPECT_EQ(controller.tick(42), MotionStatus::tracking);
    ASSERT_TRUE(flight.last_accepted);
    EXPECT_NEAR(flight.last_accepted->velocity_enu_mps.x, 0.04, 1e-12);
    EXPECT_EQ(flight.last_accepted->expires_at, 40U);
    EXPECT_EQ(controller.tick(42), MotionStatus::tracking);
    EXPECT_EQ(flight.last_accepted->sequence, 1U);
}

TEST_F(ControllerTest, LinkLossVetoesDispatch)
{
    ASSERT_NO_FATAL_FAILURE(start());
    flight.reported.connected = false;
    EXPECT_EQ(controller.tick(42), MotionStatus::invalid_flight_status);
    EXPECT_FALSE(flight.last_accepted);
}

TEST_F(ControllerTest, RejectedCommandLatchesFault)
{
    ASSERT_NO_FATAL_FAILURE(start());
    clock.time = 20;
    flight.response = CommandResult::timed_out;
    EXPECT_EQ(controller.tick(42), MotionStatus::command_failed);
    flight.response = CommandResult::accepted;
    EXPECT_EQ(controller.tick(42), MotionStatus::command_failed);
    EXPECT_FALSE(flight.last_accepted);
}

TEST(ControlIntegration, FollowsPlannedDetourWithSimulatedLocalization)
{
    const auto path = plan_grid_path(map, {0, 0}, {2, 1});
    ASSERT_TRUE(path.path);
    const auto trajectory = Trajectory::generate(map, *path.path, limits);
    ASSERT_TRUE(trajectory);
    sim::Vehicle vehicle{{20, 0.12, 4, 1.2, 1}, {0.5, 0.5, 1}};
    sim::Localization localization{vehicle, 0};
    MotionController controller{vehicle, localization, vehicle, control};
    localization.capture();
    ASSERT_TRUE(controller.start(*trajectory));

    for (int i = 0; i < 1000 && controller.status() == MotionStatus::tracking; ++i) {
        localization.capture();
        const auto reference = trajectory->sample(vehicle.now() / 1000.0);
        ASSERT_TRUE(reference);
        const auto actual = vehicle.ground_truth();
        EXPECT_LE(std::hypot(actual.position_m.x - reference->position_m.x,
                             actual.position_m.y - reference->position_m.y), 0.23);
        EXPECT_LE(std::hypot(actual.velocity_mps.x, actual.velocity_mps.y), 1.2 + 1e-12);
        EXPECT_TRUE(actual.position_m.x < 2.0 || actual.position_m.y >= 1.0);
        const auto state = controller.tick(map.revision());
        ASSERT_TRUE(state == MotionStatus::tracking || state == MotionStatus::arrived)
            << "time " << vehicle.now() << ", status " << static_cast<int>(state);
        if (state == MotionStatus::tracking) {
            ASSERT_TRUE(vehicle.step());
        }
    }
    EXPECT_EQ(controller.status(), MotionStatus::arrived);
    const auto actual = vehicle.ground_truth();
    EXPECT_LE(std::hypot(actual.position_m.x - 2.5, actual.position_m.y - 1.5), 0.025);
    EXPECT_LE(std::hypot(actual.velocity_mps.x, actual.velocity_mps.y), 0.025);
}

}  // namespace
}  // namespace robot
