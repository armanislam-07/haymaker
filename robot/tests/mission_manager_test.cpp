#include "robot/mission_manager.hpp"

#include "support/mock_flight_control.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace robot::test {
namespace {

class MissionTest : public ::testing::Test {
protected:
    void set_time(Milliseconds time)
    {
        clock.time = time;
        flight.reported = {time, FlightMode::offboard, true, true, 0.5};
    }

    ManualClock clock;
    MockFlightControl flight{clock};
    MissionManager mission{clock, flight, {5, 20, 0.25}};
    MissionRequest request{1, 100, std::nullopt, {{{1, 2, 3}, 10}}};
};

TEST_F(MissionTest, RejectsInvalidRequestsAndLimits)
{
    EXPECT_EQ(mission.state(), MissionState::idle);
    EXPECT_EQ(mission.schedule({0, 0, {}, request.targets}), RequestResult::invalid);
    EXPECT_EQ(mission.schedule({1, 0, 0, request.targets}), RequestResult::invalid);
    EXPECT_EQ(mission.schedule({1, 0, {}, {}}), RequestResult::invalid);
    request.targets.front().position_enu_m.z = std::numeric_limits<double>::infinity();
    EXPECT_EQ(mission.schedule(request), RequestResult::invalid);
    EXPECT_EQ(mission.request(), nullptr);
    EXPECT_THROW((MissionManager{clock, flight, {5, 0, 0.25}}), std::invalid_argument);
    EXPECT_THROW((MissionManager{clock, flight, {5, 20, -0.1}}), std::invalid_argument);
}

TEST_F(MissionTest, RejectsReplayAndPreservesPendingRequest)
{
    ASSERT_EQ(mission.schedule(request), RequestResult::accepted);
    EXPECT_EQ(mission.schedule(request), RequestResult::duplicate_or_old);
    auto newer = request;
    newer.id = 2;
    newer.targets.front().dwell = 50;
    EXPECT_EQ(mission.schedule(newer), RequestResult::busy);
    EXPECT_EQ(mission.request()->targets.front().dwell, 10U);
    EXPECT_FALSE(mission.cancel(2));
    EXPECT_TRUE(mission.cancel(1));
    EXPECT_EQ(mission.schedule(newer), RequestResult::accepted);
    EXPECT_EQ(mission.schedule(request), RequestResult::duplicate_or_old);
}

TEST_F(MissionTest, CannotStartFromAirborneTelemetry)
{
    ASSERT_EQ(mission.schedule(request), RequestResult::accepted);
    set_time(100);
    flight.reported.landed = false;
    mission.tick();
    EXPECT_EQ(mission.state(), MissionState::faulted);
    EXPECT_EQ(mission.fault(), MissionFault::not_landed);
    EXPECT_FALSE(mission.active_run());
}

TEST_F(MissionTest, FlightStatusFreshnessIncludesExactBoundary)
{
    ASSERT_EQ(mission.schedule(request), RequestResult::accepted);
    set_time(100);
    flight.reported.sampled_at = 95;
    flight.reported.battery_fraction = 0.25;
    mission.tick();
    ASSERT_EQ(mission.state(), MissionState::inspecting);
    clock.time = 101;
    mission.tick();
    EXPECT_EQ(mission.fault(), MissionFault::invalid_flight_status);
}

TEST_F(MissionTest, RejectsFutureStatusAndNonfiniteBattery)
{
    ASSERT_EQ(mission.schedule(request), RequestResult::accepted);
    set_time(100);
    flight.reported.sampled_at = 101;
    mission.tick();
    EXPECT_EQ(mission.fault(), MissionFault::invalid_flight_status);
    ++request.id;
    ASSERT_EQ(mission.schedule(request), RequestResult::accepted);
    set_time(101);
    flight.reported.battery_fraction = std::numeric_limits<double>::quiet_NaN();
    mission.tick();
    EXPECT_EQ(mission.fault(), MissionFault::invalid_flight_status);
}

TEST_F(MissionTest, FaultsOnRegressedClockAndDoesNotAutoResume)
{
    request.repeat_period = 10;
    ASSERT_EQ(mission.schedule(request), RequestResult::accepted);
    set_time(100);
    mission.tick();
    ASSERT_TRUE(mission.active_run());
    set_time(99);
    mission.tick();
    EXPECT_EQ(mission.fault(), MissionFault::clock_regressed);
    set_time(110);
    mission.tick();
    EXPECT_EQ(mission.state(), MissionState::faulted);
    EXPECT_FALSE(mission.active_run());
}

TEST_F(MissionTest, ProgressEventsCannotMaskMissingControlTick)
{
    ASSERT_EQ(mission.schedule(request), RequestResult::accepted);
    set_time(100);
    mission.tick();
    ASSERT_TRUE(mission.active_run());
    const auto run = *mission.active_run();
    set_time(120);
    EXPECT_TRUE(mission.advance(run, MissionEvent::inspection_complete));
    set_time(121);
    EXPECT_FALSE(mission.advance(run, MissionEvent::return_complete));
    EXPECT_EQ(mission.fault(), MissionFault::deadline_missed);
}

TEST_F(MissionTest, OneShotStaysCompleteAndAllowsNewRequest)
{
    ASSERT_EQ(mission.schedule(request), RequestResult::accepted);
    set_time(100);
    mission.tick();
    ASSERT_TRUE(mission.active_run());
    const auto run = *mission.active_run();
    EXPECT_TRUE(mission.advance(run, MissionEvent::inspection_complete));
    EXPECT_TRUE(mission.advance(run, MissionEvent::return_complete));
    set_time(200);
    mission.tick();
    EXPECT_EQ(mission.state(), MissionState::completed);
    EXPECT_FALSE(mission.active_run());
    EXPECT_FALSE(mission.cancel(request.id));
    ++request.id;
    EXPECT_EQ(mission.schedule(request), RequestResult::accepted);
}

TEST_F(MissionTest, FreshButInvalidModePreventsProgressBeforeNextTick)
{
    ASSERT_EQ(mission.schedule(request), RequestResult::accepted);
    set_time(100);
    mission.tick();
    ASSERT_TRUE(mission.active_run());
    const auto run = *mission.active_run();
    set_time(101);
    flight.reported.mode = FlightMode::failsafe;
    EXPECT_FALSE(mission.advance(run, MissionEvent::inspection_complete));
    EXPECT_EQ(mission.fault(), MissionFault::flight_mode);
    EXPECT_FALSE(mission.active_run());
}

TEST_F(MissionTest, LastRepresentableTimeHasNoScheduleOverflow)
{
    constexpr auto max_time = std::numeric_limits<Milliseconds>::max();
    request.first_due = max_time - 2;
    request.repeat_period = 2;
    ASSERT_EQ(mission.schedule(request), RequestResult::accepted);
    set_time(max_time);
    mission.tick();
    ASSERT_TRUE(mission.active_run());
    EXPECT_EQ(mission.active_run()->slot, 1U);
    const auto run = *mission.active_run();
    EXPECT_TRUE(mission.advance(run, MissionEvent::inspection_complete));
    EXPECT_TRUE(mission.advance(run, MissionEvent::return_complete));
    mission.tick();
    EXPECT_EQ(mission.state(), MissionState::completed);
}

}  // namespace
}  // namespace robot::test
