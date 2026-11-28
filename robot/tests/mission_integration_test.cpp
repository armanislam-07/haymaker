#include "robot/mission_manager.hpp"

#include "support/mock_flight_control.hpp"

#include <gtest/gtest.h>

namespace robot::test {
namespace {

class MissionIntegration : public ::testing::Test {
protected:
    void tick(Milliseconds time)
    {
        clock.time = time;
        flight.reported.sampled_at = time;
        mission.tick();
    }

    ManualClock clock;
    MockFlightControl flight{clock};
    MissionManager mission{clock, flight, {5, 30, 0.25}};
    MissionRequest repeat{7, 100, 10, {{{2, 3, 4}, 50}}};

    void SetUp() override
    {
        flight.reported = {0, FlightMode::offboard, true, true, 0.8};
        ASSERT_EQ(mission.schedule(repeat), RequestResult::accepted);
    }
};

TEST_F(MissionIntegration, CompletesAndRepeatsWithoutReplayingMissedSlots)
{
    tick(99);
    EXPECT_EQ(mission.state(), MissionState::scheduled);
    tick(100);
    ASSERT_TRUE(mission.active_run());
    const auto first = *mission.active_run();
    EXPECT_EQ(first.request_id, 7U);
    EXPECT_EQ(first.slot, 0U);
    EXPECT_FALSE(mission.advance(first, MissionEvent::return_complete));
    flight.reported.landed = false;
    tick(111);
    EXPECT_TRUE(mission.advance(first, MissionEvent::inspection_complete));
    EXPECT_EQ(mission.state(), MissionState::returning);
    EXPECT_FALSE(mission.advance(first, MissionEvent::inspection_complete));
    EXPECT_FALSE(mission.advance(first, MissionEvent::return_complete));

    tick(124);
    flight.reported.landed = true;
    EXPECT_TRUE(mission.advance(first, MissionEvent::return_complete));
    EXPECT_EQ(mission.state(), MissionState::completed);
    EXPECT_FALSE(mission.active_run());
    tick(129);
    EXPECT_EQ(mission.state(), MissionState::completed);
    tick(135);
    ASSERT_TRUE(mission.active_run());
    EXPECT_EQ(mission.active_run()->slot, 3U);
    EXPECT_FALSE(mission.advance(first, MissionEvent::execution_failed));
    EXPECT_EQ(mission.state(), MissionState::inspecting);
    EXPECT_FALSE(flight.last_accepted);
}

TEST_F(MissionIntegration, FaultsOnLinkLossDuringReturnAndRequiresNewRequest)
{
    tick(100);
    ASSERT_TRUE(mission.active_run());
    const auto run = *mission.active_run();
    ASSERT_TRUE(mission.advance(run, MissionEvent::inspection_complete));
    flight.reported.connected = false;
    tick(102);
    EXPECT_EQ(mission.state(), MissionState::faulted);
    EXPECT_EQ(mission.fault(), MissionFault::link_lost);
    flight.reported.connected = true;
    tick(110);
    EXPECT_EQ(mission.state(), MissionState::faulted);
    EXPECT_EQ(mission.schedule(repeat), RequestResult::duplicate_or_old);
    ++repeat.id;
    EXPECT_EQ(mission.schedule(repeat), RequestResult::accepted);
    tick(111);
    ASSERT_TRUE(mission.active_run());
    EXPECT_EQ(mission.active_run()->request_id, 8U);
    EXPECT_FALSE(mission.advance(run, MissionEvent::return_complete));
}

TEST_F(MissionIntegration, RejectsManualModeAndLowBatteryAtStart)
{
    flight.reported.mode = FlightMode::manual;
    tick(100);
    EXPECT_EQ(mission.fault(), MissionFault::flight_mode);
    ++repeat.id;
    ASSERT_EQ(mission.schedule(repeat), RequestResult::accepted);
    flight.reported.mode = FlightMode::offboard;
    flight.reported.battery_fraction = 0.24;
    tick(101);
    EXPECT_EQ(mission.fault(), MissionFault::low_battery);
}

TEST_F(MissionIntegration, CancelsActiveRequestAndIgnoresLateCompletion)
{
    tick(100);
    ASSERT_TRUE(mission.active_run());
    const auto run = *mission.active_run();
    EXPECT_TRUE(mission.cancel(7));
    EXPECT_EQ(mission.state(), MissionState::cancelled);
    EXPECT_FALSE(mission.advance(run, MissionEvent::inspection_complete));
    EXPECT_FALSE(mission.cancel(7));
    tick(125);
    EXPECT_FALSE(mission.active_run());
    EXPECT_EQ(mission.state(), MissionState::cancelled);
}

TEST_F(MissionIntegration, CancellationAfterCompletionDisablesRecurrence)
{
    tick(100);
    ASSERT_TRUE(mission.active_run());
    const auto run = *mission.active_run();
    ASSERT_TRUE(mission.advance(run, MissionEvent::inspection_complete));
    ASSERT_TRUE(mission.advance(run, MissionEvent::return_complete));
    EXPECT_TRUE(mission.cancel(7));
    tick(110);
    EXPECT_EQ(mission.state(), MissionState::cancelled);
}

TEST_F(MissionIntegration, ExecutorFailureStopsFurtherOccurrences)
{
    tick(100);
    ASSERT_TRUE(mission.active_run());
    EXPECT_TRUE(mission.advance(*mission.active_run(), MissionEvent::execution_failed));
    tick(110);
    EXPECT_EQ(mission.state(), MissionState::faulted);
    EXPECT_EQ(mission.fault(), MissionFault::execution_failed);
    EXPECT_FALSE(mission.active_run());
}

}  // namespace
}  // namespace robot::test
