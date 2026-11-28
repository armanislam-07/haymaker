#ifndef ROBOT_MOTION_CONTROLLER_HPP
#define ROBOT_MOTION_CONTROLLER_HPP

#include "robot/trajectory.hpp"

namespace robot {

struct MotionConfig {
    double position_gain_per_s;
    double max_command_speed_mps;
    double max_command_acceleration_mps2;
    double max_position_error_m;
    double max_velocity_error_mps;
    double arrival_position_m;
    double arrival_speed_mps;
    double min_battery_fraction;
    Milliseconds max_input_age;
    Milliseconds max_tick_gap;
    Milliseconds command_ttl;
};

enum class MotionStatus {
    idle, tracking, arrived, invalid_pose, invalid_flight_status, stale_map,
    inhibited, infeasible_join, timing_fault, tracking_error, command_failed
};

class MotionController {
public:
    MotionController(const IClock& clock, const ILocalization& localization, IFlightControl& flight,
                     MotionConfig config);

    MotionController(const MotionController&) = delete;
    MotionController& operator=(const MotionController&) = delete;

    bool start(Trajectory trajectory);
    MotionStatus inhibit() noexcept;
    MotionStatus tick(std::uint64_t current_map_revision) noexcept;
    MotionStatus status() const noexcept { return status_; }

private:
    std::optional<PoseEstimate> pose_at(Milliseconds now) const noexcept;
    bool flight_ready(Milliseconds now) const noexcept;

    const IClock& clock_;
    const ILocalization& localization_;
    IFlightControl& flight_;
    MotionConfig config_;
    std::optional<Trajectory> trajectory_;
    Milliseconds started_at_{};
    Milliseconds last_tick_{};
    Milliseconds command_expires_at_{};
    std::uint64_t sequence_{};
    Vector3 last_command_{};
    MotionStatus status_{MotionStatus::idle};
};

}  // namespace robot

#endif
