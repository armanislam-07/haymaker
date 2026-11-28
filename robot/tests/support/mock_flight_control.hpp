#ifndef ROBOT_TEST_MOCK_FLIGHT_CONTROL_HPP
#define ROBOT_TEST_MOCK_FLIGHT_CONTROL_HPP

#include "robot/vehicle_interfaces.hpp"

#include <cmath>

namespace robot::test {

class ManualClock final : public IClock {
public:
    Milliseconds now() const noexcept override { return time; }
    Milliseconds time{};
};

class MockFlightControl final : public IFlightControl {
public:
    explicit MockFlightControl(const IClock& clock) : clock_(clock) {}

    FlightStatus status() const noexcept override { return reported; }

    CommandResult submit(const VelocitySetpoint& setpoint) noexcept override
    {
        if (!reported.connected) {
            return CommandResult::disconnected;
        }
        const auto& v = setpoint.velocity_enu_mps;
        if (reported.mode != FlightMode::offboard || setpoint.expires_at <= clock_.now() ||
            setpoint.sequence == 0 ||
            (last_accepted && setpoint.sequence <= last_accepted->sequence) ||
            !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
            !std::isfinite(setpoint.yaw_enu_rad)) {
            return CommandResult::rejected;
        }
        if (response == CommandResult::accepted) {
            last_accepted = setpoint;
        }
        return response;
    }

    FlightStatus reported;
    CommandResult response{CommandResult::accepted};
    std::optional<VelocitySetpoint> last_accepted;

private:
    const IClock& clock_;
};

}  // namespace robot::test

#endif
