#include "support/mock_flight_control.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace robot::test {
namespace {

TEST(MockFlightControlTest, ExposesCommandOutcomesThroughFlightInterface)
{
    ManualClock clock;
    clock.time = 10;
    MockFlightControl mock{clock};
    IFlightControl& flight = mock;
    const VelocitySetpoint command{{1, 2, 0}, 0.2, 1, 11};

    EXPECT_EQ(flight.submit(command), CommandResult::disconnected);
    mock.reported = {10, FlightMode::manual, true, false, 0.5};
    EXPECT_EQ(flight.submit(command), CommandResult::rejected);
    mock.reported.mode = FlightMode::offboard;
    mock.response = CommandResult::timed_out;
    EXPECT_EQ(flight.submit(command), CommandResult::timed_out);
    EXPECT_FALSE(mock.last_accepted);

    mock.response = CommandResult::accepted;
    EXPECT_EQ(flight.submit(command), CommandResult::accepted);
    ASSERT_TRUE(mock.last_accepted);
    EXPECT_EQ(mock.last_accepted->velocity_enu_mps.y, 2);
    EXPECT_EQ(mock.last_accepted->expires_at, 11U);
    EXPECT_EQ(flight.submit(command), CommandResult::rejected);
    EXPECT_EQ(flight.status().sampled_at, 10U);
}

TEST(MockFlightControlTest, RejectsExpiredAndMalformedCommands)
{
    ManualClock clock;
    clock.time = 20;
    MockFlightControl flight{clock};
    flight.reported = {20, FlightMode::offboard, true, false, 0.5};
    VelocitySetpoint command{{0, 0, 0}, 0, 1, 20};
    EXPECT_EQ(flight.submit(command), CommandResult::rejected);
    command.expires_at = 21;
    command.velocity_enu_mps.x = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(flight.submit(command), CommandResult::rejected);
    command.velocity_enu_mps.x = 0;
    command.sequence = 0;
    EXPECT_EQ(flight.submit(command), CommandResult::rejected);
    EXPECT_FALSE(flight.last_accepted);
}

}  // namespace
}  // namespace robot::test
