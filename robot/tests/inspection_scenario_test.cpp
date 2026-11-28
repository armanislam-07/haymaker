#include "robot/sim/inspection_scenario.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace robot::sim {
namespace {

class CollectScans final : public IAIScanConsumer {
public:
    void consume(const InspectionScan& scan) override { scans.push_back(scan); }
    std::vector<InspectionScan> scans;
};

TEST(InspectionScenario, CompletesInspectionWithReplanAndLandsAtHome)
{
    CollectScans consumer;
    const auto report = run_inspection_scenario(default_inspection_route(), consumer);
    ASSERT_EQ(report.stop, ScenarioStop::completed);
    EXPECT_EQ(report.state, MissionState::completed);
    EXPECT_EQ(report.mission_fault, MissionFault::none);
    EXPECT_EQ(report.replans, 1U);
    EXPECT_FALSE(report.occupied_cell_entered);
    EXPECT_GE(report.min_clearance_m, 0.1);
    EXPECT_TRUE(report.landed);
    EXPECT_NEAR(report.final_pose.position_m.x, 1.5, 0.04);
    EXPECT_NEAR(report.final_pose.position_m.y, 1.5, 0.04);
    EXPECT_DOUBLE_EQ(report.final_pose.position_m.z, 0);
    EXPECT_EQ(report.commands_at_stop, report.commands_after_settling);
    EXPECT_EQ(report.scans_queued, 3U);
    EXPECT_EQ(report.scan_stats.delivered, 3U);
    ASSERT_EQ(consumer.scans.size(), 3U);
    constexpr Vector3 expected[]{{7.5, 1.5, 1}, {7.5, 7.5, 1}, {1.5, 7.5, 1}};
    constexpr Milliseconds dwell[] {200, 300, 100};
    Milliseconds previous = 0;
    for (std::size_t i = 0; i < 3; ++i) {
        const auto& scan = consumer.scans[i];
        EXPECT_EQ(scan.metadata.scan_id, i + 1);
        EXPECT_EQ(scan.metadata.mission_id, 1U);
        EXPECT_EQ(scan.cloud.captured_at, scan.metadata.pose.sampled_at);
        EXPECT_GE(scan.cloud.captured_at - previous, dwell[i]);
        EXPECT_EQ(scan.cloud.frame, Frame::lidar_sensor);
        const auto p = scan.metadata.pose.position_m;
        EXPECT_LE(std::hypot(p.x - expected[i].x, p.y - expected[i].y, p.z - expected[i].z), 0.04);
        previous = scan.cloud.captured_at;
    }
    ASSERT_EQ(report.diagnostics.size(), 2U);
    EXPECT_EQ(report.diagnostics.back().severity, DiagnosticSeverity::info);
}

TEST(InspectionScenario, SupportsAlternateRouteAndRejectsInvalidTarget)
{
    CollectScans consumer;
    const auto rejected = run_inspection_scenario({{{0, 1}, 0}}, consumer);
    EXPECT_EQ(rejected.stop, ScenarioStop::invalid_route);
    EXPECT_TRUE(consumer.scans.empty());
    const auto completed = run_inspection_scenario({{{1, 7}, 80}}, consumer);
    EXPECT_EQ(completed.stop, ScenarioStop::completed);
    ASSERT_EQ(consumer.scans.size(), 1U);
    EXPECT_NEAR(consumer.scans.front().metadata.pose.position_m.y, 7.5, 0.04);
}

TEST(InspectionScenario, ScanCaptureReflectsConfiguredDwell)
{
    CollectScans immediate;
    CollectScans delayed;
    ASSERT_EQ(run_inspection_scenario({{{1, 1}, 0}}, immediate).stop, ScenarioStop::completed);
    ASSERT_EQ(run_inspection_scenario({{{1, 1}, 400}}, delayed).stop, ScenarioStop::completed);
    ASSERT_EQ(immediate.scans.size(), 1U);
    ASSERT_EQ(delayed.scans.size(), 1U);
    EXPECT_EQ(delayed.scans[0].cloud.captured_at, immediate.scans[0].cloud.captured_at + 400);
}

struct FaultCase {
    const char* name;
    ScenarioFault injection;
    ScenarioStop stop;
    MissionFault fault;
};

class InspectionFaultTest : public ::testing::TestWithParam<FaultCase> {};

TEST_P(InspectionFaultTest, StopsDispatchAndReportsConcreteCause)
{
    const auto test = GetParam();
    CollectScans consumer;
    const auto report = run_inspection_scenario(default_inspection_route(), consumer, test.injection);
    EXPECT_EQ(report.stop, test.stop);
    EXPECT_EQ(report.mission_fault, test.fault);
    EXPECT_EQ(report.state, test.stop == ScenarioStop::cancelled
                                ? MissionState::cancelled : MissionState::faulted);
    EXPECT_FALSE(report.landed);
    EXPECT_FALSE(report.occupied_cell_entered);
    EXPECT_GT(report.commands_at_stop, 0U);
    EXPECT_EQ(report.commands_at_stop, report.commands_after_settling);
    EXPECT_TRUE(consumer.scans.empty());
    ASSERT_FALSE(report.diagnostics.empty());
    EXPECT_EQ(report.diagnostics.back().severity, DiagnosticSeverity::fault);
}

INSTANTIATE_TEST_SUITE_P(InjectedFaults, InspectionFaultTest, ::testing::Values(
    FaultCase{"LocalizationLoss", ScenarioFault::localization_loss, ScenarioStop::localization, MissionFault::execution_failed},
    FaultCase{"LidarDisconnect", ScenarioFault::lidar_disconnect, ScenarioStop::lidar, MissionFault::execution_failed},
    FaultCase{"LidarSilence", ScenarioFault::lidar_silence, ScenarioStop::lidar, MissionFault::execution_failed},
    FaultCase{"DeadlineOverrun", ScenarioFault::deadline_overrun, ScenarioStop::mission_fault, MissionFault::deadline_missed},
    FaultCase{"GeofenceViolation", ScenarioFault::geofence_violation, ScenarioStop::geofence, MissionFault::execution_failed},
    FaultCase{"LowBattery", ScenarioFault::low_battery, ScenarioStop::mission_fault, MissionFault::low_battery},
    FaultCase{"LinkLoss", ScenarioFault::link_loss, ScenarioStop::mission_fault, MissionFault::link_lost},
    FaultCase{"Cancellation", ScenarioFault::cancellation, ScenarioStop::cancelled, MissionFault::none},
    FaultCase{"BlockedRoute", ScenarioFault::blocked_route, ScenarioStop::no_route, MissionFault::execution_failed}),
    [](const ::testing::TestParamInfo<FaultCase>& info) { return info.param.name; });

}  // namespace
}  // namespace robot::sim
