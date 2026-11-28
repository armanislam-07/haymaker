#ifndef ROBOT_ADAPTERS_PX4_SITL_HPP
#define ROBOT_ADAPTERS_PX4_SITL_HPP

#include "robot/vehicle_interfaces.hpp"

#include <memory>

namespace robot {

struct Px4SitlConfig {
    std::uint16_t local_port{14540};
    std::uint16_t peer_port{14580};
    std::uint8_t system_id{1};
    Milliseconds telemetry_age{2000};
    Milliseconds stream_gap{200};
    double max_speed_mps{1};
};

struct Px4LocalPosition {
    Milliseconds received_at{};
    Vector3 position_enu_m;
    Vector3 velocity_enu_mps;
};

// Single-threaded, nonblocking IPv4 loopback adapter for PX4 SITL.
class Px4SitlFlightControl final : public IFlightControl {
public:
    Px4SitlFlightControl(const IClock& clock, Px4SitlConfig config = {});
    ~Px4SitlFlightControl() override;

    bool poll() noexcept;
    FlightStatus status() const noexcept override;
    std::optional<Px4LocalPosition> local_position() const noexcept;
    CommandResult prime() noexcept;
    CommandResult submit(const VelocitySetpoint& command) noexcept override;

private:
    class Link;
    std::unique_ptr<Link> link_;
};

}  // namespace robot

#endif
