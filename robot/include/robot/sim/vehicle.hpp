#ifndef ROBOT_SIM_VEHICLE_HPP
#define ROBOT_SIM_VEHICLE_HPP

#include "robot/vehicle_interfaces.hpp"

namespace robot::sim {

struct DynamicsConfig {
    Milliseconds step_ms;
    double velocity_time_constant_s;
    double max_acceleration_mps2;
    double max_speed_mps;
    double max_yaw_rate_radps;
};

// Deterministic point mass on a flat ground plane at ENU z = 0.
class Vehicle final : public IClock, public IFlightControl {
public:
    explicit Vehicle(DynamicsConfig config, Vector3 initial_position_m = {});

    Vehicle(const Vehicle&) = delete;
    Vehicle& operator=(const Vehicle&) = delete;

    Milliseconds now() const noexcept override { return time_; }
    FlightStatus status() const noexcept override;
    CommandResult submit(const VelocitySetpoint& setpoint) noexcept override;
    PoseEstimate ground_truth() const noexcept;
    bool step() noexcept;

private:
    DynamicsConfig config_;
    Milliseconds time_{};
    Vector3 position_;
    Vector3 velocity_;
    double yaw_{};
    std::optional<VelocitySetpoint> command_;
};

class Localization final : public ILocalization {
public:
    Localization(const Vehicle& vehicle, Milliseconds max_age, Vector3 position_bias_m = {});
    void capture() noexcept;
    void disconnect() noexcept;
    std::optional<PoseEstimate> latest_pose() const noexcept override;

private:
    const Vehicle& vehicle_;
    Milliseconds max_age_;
    Vector3 bias_;
    std::optional<PoseEstimate> sample_;
};

}  // namespace robot::sim

#endif
