#include "robot/lidar_navigation.hpp"
#include "robot/sim/vehicle.hpp"

#include "support/mock_flight_control.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace robot {
namespace {

class ScriptedLidar final : public ILidarSource {
public:
    ScanStatus poll(PointCloud& output) override
    {
        if (fail_read) {
            throw std::runtime_error("scripted read failure");
        }
        if (status == ScanStatus::available) {
            output = cloud;
        }
        return status;
    }

    ScanStatus status{ScanStatus::no_data};
    PointCloud cloud;
    bool fail_read{};
};

class PoseSource final : public ILocalization {
public:
    std::optional<PoseEstimate> latest_pose() const noexcept override { return sample; }
    std::optional<PoseEstimate> sample{
        PoseEstimate{0, Frame::property_enu, {0.5, 1.5, 1}, {}, {}, EstimateHealth::healthy}};
};

class LidarTest : public ::testing::Test {
protected:
    void publish(Milliseconds time, std::vector<Vector3> points)
    {
        clock.time = time;
        pose.sample->sampled_at = time;
        lidar.status = ScanStatus::available;
        lidar.cloud = {time, ++sequence, Frame::lidar_sensor, std::move(points)};
    }

    test::ManualClock clock;
    ScriptedLidar lidar;
    PoseSource pose;
    std::uint64_t sequence{};
    const GridGeometry geometry{5, 3, 0, 0, 1, 1};
    const GridFence fence{{0, 0}, {5, 3}};
    const LidarMappingConfig config{{}, {}, 0.05, 10, 0.25, 0, 30, 0, 8};
    const std::vector<Occupancy> prior = std::vector<Occupancy>(15, Occupancy::free);
    LidarNavigation nav{clock, pose, lidar, geometry, fence, 0, 10, prior, config};
};

TEST_F(LidarTest, TransformsWithBothRotationsAndSensorTranslation)
{
    const double half = std::sqrt(0.5);
    auto extrinsics = config;
    extrinsics.sensor_to_body = {half, 0, 0, half};
    extrinsics.sensor_origin_body_m = {1, 0, 0};
    LidarNavigation rotated{clock, pose, lidar, geometry, fence, 0, 10, prior, extrinsics};
    pose.sample->position_m = {3.5, 0.5, 1};
    pose.sample->body_to_property = {half, 0, 0, half};
    // (2,0,0) -> (0,2,0) -> (1,2,0) -> (-2,1,0) -> (1.5,1.5,1).
    publish(10, {{2, 0, 0}, {1, 0, 0.5}});
    ASSERT_EQ(rotated.poll(), LidarHealth::healthy);
    const auto* map = rotated.fresh_map();
    ASSERT_NE(map, nullptr);
    EXPECT_FALSE(map->traversable({1, 1}));
    EXPECT_TRUE(map->traversable({2, 1}));
    EXPECT_TRUE(map->traversable({1, 0}));
}

TEST_F(LidarTest, BoundaryHitMarksBothAdjacentCells)
{
    publish(10, {{1.5, 0, 0}});
    ASSERT_EQ(nav.poll(), LidarHealth::healthy);
    ASSERT_NE(nav.fresh_map(), nullptr);
    EXPECT_FALSE(nav.fresh_map()->traversable({1, 1}));
    EXPECT_FALSE(nav.fresh_map()->traversable({2, 1}));
    EXPECT_TRUE(nav.fresh_map()->traversable({3, 1}));
}

TEST_F(LidarTest, InvalidCloudIsAtomicAndHealthyDataCanRecover)
{
    publish(10, {{2, 0, 0}, {std::numeric_limits<double>::quiet_NaN(), 0, 0}});
    EXPECT_EQ(nav.poll(), LidarHealth::invalid_scan);
    EXPECT_EQ(nav.fresh_map(), nullptr);
    publish(11, {{2, 0, 2}});
    ASSERT_EQ(nav.poll(), LidarHealth::healthy);
    ASSERT_NE(nav.fresh_map(), nullptr);
    EXPECT_EQ(nav.fresh_map()->revision(), 10U);
    EXPECT_TRUE(nav.fresh_map()->traversable({2, 1}));
}

TEST_F(LidarTest, RejectsFrameTimestampSequenceAndPoseMismatches)
{
    publish(10, {{2, 0, 0}});
    lidar.cloud.frame = Frame::body_flu;
    EXPECT_EQ(nav.poll(), LidarHealth::invalid_scan);
    publish(11, {{2, 0, 0}});
    lidar.cloud.captured_at = 12;
    EXPECT_EQ(nav.poll(), LidarHealth::invalid_scan);
    publish(12, {{2, 0, 0}});
    --pose.sample->sampled_at;
    EXPECT_EQ(nav.poll(), LidarHealth::invalid_pose);
    publish(13, {{2, 0, 0}});
    pose.sample->body_to_property = {0, 0, 0, 0};
    EXPECT_EQ(nav.poll(), LidarHealth::invalid_pose);
    pose.sample->body_to_property = {};
    publish(14, {{2, 0, 0}});
    ASSERT_EQ(nav.poll(), LidarHealth::healthy);
    EXPECT_EQ(nav.poll(), LidarHealth::invalid_scan);
}

TEST_F(LidarTest, FreshnessIsMeasuredFromCaptureAndLossVetoesPlanning)
{
    EXPECT_EQ(nav.poll(), LidarHealth::awaiting_scan);
    EXPECT_FALSE(nav.replan({0, 1}, {4, 1}));
    publish(10, {{2, 0, 2}});
    ASSERT_EQ(nav.poll(), LidarHealth::healthy);
    lidar.status = ScanStatus::no_data;
    clock.time = 40;
    EXPECT_EQ(nav.poll(), LidarHealth::healthy);
    clock.time = 41;
    EXPECT_EQ(nav.poll(), LidarHealth::stale);
    EXPECT_FALSE(nav.replan({0, 1}, {4, 1}));
    lidar.status = ScanStatus::disconnected;
    EXPECT_EQ(nav.poll(), LidarHealth::disconnected);
    publish(42, {{2, 0, 2}});
    ASSERT_EQ(nav.poll(), LidarHealth::healthy);
    lidar.fail_read = true;
    EXPECT_EQ(nav.poll(), LidarHealth::invalid_scan);
    EXPECT_EQ(nav.fresh_map(), nullptr);
}

TEST_F(LidarTest, UnknownCellsStayUnknownAndHitsUseConfiguredInflation)
{
    const GridGeometry larger{9, 9, 0, 0, 1, 1};
    auto cells = std::vector<Occupancy>(81, Occupancy::free);
    cells[60] = Occupancy::unknown; // (6,6)
    LidarNavigation inflated{clock, pose, lidar, larger, {{0, 0}, {9, 9}}, 0.2, 10,
                             cells, config};
    publish(10, {{3, 2, 0}}); // (3.5,3.5) in ENU
    ASSERT_EQ(inflated.poll(), LidarHealth::healthy);
    ASSERT_NE(inflated.fresh_map(), nullptr);
    EXPECT_FALSE(inflated.fresh_map()->traversable({3, 3}));
    EXPECT_FALSE(inflated.fresh_map()->traversable({4, 4}));
    EXPECT_FALSE(inflated.fresh_map()->traversable({6, 6}));
    EXPECT_TRUE(inflated.fresh_map()->traversable({5, 3}));
}

TEST_F(LidarTest, RevisionExhaustionPreventsReusingAnOldSnapshot)
{
    LidarNavigation exhausted{clock, pose, lidar, geometry, fence, 0,
        std::numeric_limits<std::uint64_t>::max(), prior, config};
    publish(10, {{2, 0, 2}});
    ASSERT_EQ(exhausted.poll(), LidarHealth::healthy);
    publish(11, {{2, 0, 0}});
    EXPECT_EQ(exhausted.poll(), LidarHealth::revision_exhausted);
    EXPECT_EQ(exhausted.fresh_map(), nullptr);
    lidar.status = ScanStatus::no_data;
    EXPECT_EQ(exhausted.poll(), LidarHealth::revision_exhausted);
    publish(12, {{2, 0, 2}});
    EXPECT_EQ(exhausted.poll(), LidarHealth::revision_exhausted);
    EXPECT_EQ(exhausted.fresh_map(), nullptr);
}

TEST_F(LidarTest, ChangedCorridorCanDetourThenBecomeUnreachable)
{
    publish(10, {{2, 0, 2}});
    ASSERT_EQ(nav.poll(), LidarHealth::healthy);
    const auto old = nav.replan({0, 1}, {4, 1});
    ASSERT_TRUE(old && old->path);
    EXPECT_DOUBLE_EQ(old->path->cost_m, 4);
    publish(11, {{2, 0, 0}});
    ASSERT_EQ(nav.poll(), LidarHealth::healthy);
    EXPECT_FALSE(validate_grid_path(*nav.fresh_map(), *old->path));
    const auto detour = nav.replan({0, 1}, {4, 1});
    ASSERT_TRUE(detour && detour->path);
    EXPECT_DOUBLE_EQ(detour->path->cost_m, 6);
    publish(12, {{2, -1, 0}, {2, 1, 0}});
    ASSERT_EQ(nav.poll(), LidarHealth::healthy);
    const auto blocked = nav.replan({0, 1}, {4, 1});
    ASSERT_TRUE(blocked);
    EXPECT_EQ(blocked->status, PlanStatus::unreachable);
    EXPECT_FALSE(blocked->path);
}

TEST_F(LidarTest, ControllerWaitsForExpiryAndRestBeforeReplacement)
{
    test::MockFlightControl flight{clock};
    MotionController controller{clock, pose, flight,
        {2, 1.2, 2, 0.23, 0.6, 0.025, 0.025, 0.25, 20, 30, 20}};
    const TrajectoryLimits limits{0.8, 1, 3, 0.9, 1.1, 0};
    publish(1, {{2, 0, 2}});
    ASSERT_EQ(nav.poll(), LidarHealth::healthy);
    const auto original = nav.replan({0, 1}, {4, 1});
    ASSERT_TRUE(original && original->path);
    const auto initial = Trajectory::generate(*nav.fresh_map(), *original->path, limits);
    ASSERT_TRUE(initial && controller.start(*initial));

    clock.time = 10;
    flight.reported = {10, FlightMode::offboard, true, false, 0.8};
    EXPECT_EQ(nav.tick(controller), MotionStatus::tracking);
    ASSERT_TRUE(flight.last_accepted);
    EXPECT_EQ(flight.last_accepted->expires_at, 30U);
    publish(12, {{2, 0, 0}});
    ASSERT_EQ(nav.poll(), LidarHealth::healthy);
    EXPECT_EQ(nav.tick(controller), MotionStatus::stale_map);
    const auto new_plan = nav.replan({0, 1}, {4, 1});
    ASSERT_TRUE(new_plan && new_plan->path);
    const auto replacement = Trajectory::generate(*nav.fresh_map(), *new_plan->path, limits);
    ASSERT_TRUE(replacement);
    EXPECT_FALSE(controller.start(*replacement));
    clock.time = 30;
    pose.sample->velocity_mps.x = 0.1;
    EXPECT_FALSE(controller.start(*replacement));
    pose.sample->velocity_mps.x = 0;
    ASSERT_TRUE(controller.start(*replacement));
    clock.time = 31;
    flight.reported.sampled_at = 31;
    EXPECT_EQ(nav.tick(controller), MotionStatus::tracking);
    ASSERT_TRUE(flight.last_accepted);
    EXPECT_EQ(flight.last_accepted->sequence, 2U);
    lidar.status = ScanStatus::disconnected;
    EXPECT_EQ(nav.poll(), LidarHealth::disconnected);
    EXPECT_EQ(nav.tick(controller), MotionStatus::inhibited);
    EXPECT_EQ(flight.last_accepted->sequence, 2U);
}

TEST(LidarIntegration, MovingVehicleBrakesThenTracksReplannedDetour)
{
    sim::Vehicle vehicle{{20, 0.12, 4, 1.2, 1}, {0.5, 1.5, 1}};
    sim::Localization localization{vehicle, 0};
    ScriptedLidar lidar;
    lidar.status = ScanStatus::available;
    LidarNavigation nav{vehicle, localization, lidar, {5, 3, 0, 0, 1, 1},
                        {{0, 0}, {5, 3}}, 0, 10,
                        std::vector<Occupancy>(15, Occupancy::free),
                        {{}, {}, 0.05, 10, 0.25, 0, 30, 0, 8}};
    MotionController controller{vehicle, localization, vehicle,
        {2, 1.2, 2, 0.23, 0.6, 0.025, 0.025, 0.25, 20, 30, 20}};
    constexpr TrajectoryLimits limits{0.8, 1, 3, 0.9, 1.1, 0};
    const auto scan = [&](bool obstacle) {
        localization.capture();
        const auto position = vehicle.ground_truth().position_m;
        lidar.cloud = {vehicle.now(), lidar.cloud.sequence + 1, Frame::lidar_sensor,
                       {{2.5 - position.x, 1.5 - position.y, obstacle ? 0.0 : 2.0}}};
        return nav.poll();
    };

    ASSERT_EQ(scan(false), LidarHealth::healthy);
    const auto route = nav.replan({0, 1}, {4, 1});
    ASSERT_TRUE(route && route->path);
    const auto initial = Trajectory::generate(*nav.fresh_map(), *route->path, limits);
    ASSERT_TRUE(initial && controller.start(*initial));
    ASSERT_EQ(nav.tick(controller), MotionStatus::tracking);
    for (int i = 0; i < 13; ++i) {
        ASSERT_TRUE(vehicle.step());
        ASSERT_EQ(scan(false), LidarHealth::healthy);
        ASSERT_EQ(nav.tick(controller), MotionStatus::tracking);
    }
    ASSERT_TRUE(vehicle.step());
    ASSERT_EQ(scan(true), LidarHealth::healthy);
    ASSERT_GT(vehicle.ground_truth().velocity_mps.x, 0.025);
    ASSERT_EQ(nav.tick(controller), MotionStatus::stale_map);

    const auto detour = nav.replan({0, 1}, {4, 1});
    ASSERT_TRUE(detour && detour->path);
    EXPECT_DOUBLE_EQ(detour->path->cost_m, 6);
    const auto replacement = Trajectory::generate(*nav.fresh_map(), *detour->path, limits);
    ASSERT_TRUE(replacement);
    EXPECT_FALSE(controller.start(*replacement));
    for (int i = 0; i < 10; ++i) {
        ASSERT_TRUE(vehicle.step());
        ASSERT_EQ(scan(true), LidarHealth::healthy);
        ASSERT_EQ(nav.tick(controller), MotionStatus::stale_map);
    }
    ASSERT_TRUE(controller.start(*replacement));

    for (int i = 0; i < 1000 && controller.status() == MotionStatus::tracking; ++i) {
        ASSERT_TRUE(vehicle.step());
        ASSERT_EQ(scan(true), LidarHealth::healthy);
        const auto state = nav.tick(controller);
        ASSERT_TRUE(state == MotionStatus::tracking || state == MotionStatus::arrived)
            << "time " << vehicle.now() << ", state " << static_cast<int>(state);
        const auto position = vehicle.ground_truth().position_m;
        EXPECT_TRUE(position.x < 2 || position.x >= 3 || position.y < 1 || position.y >= 2);
    }
    EXPECT_EQ(controller.status(), MotionStatus::arrived);
    const auto position = vehicle.ground_truth().position_m;
    EXPECT_LE(std::hypot(position.x - 4.5, position.y - 1.5), 0.025);
}

}  // namespace
}  // namespace robot
