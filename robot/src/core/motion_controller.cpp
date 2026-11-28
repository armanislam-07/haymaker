#include "robot/motion_controller.hpp"

#include "motion_math.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace robot {
using namespace motion_math;

namespace {

bool fraction(double value) noexcept
{
    return std::isfinite(value) && value >= 0 && value <= 1;
}

Vector3 limit_norm(Vector3 value, double ceiling) noexcept
{
    const double magnitude = norm(value);
    return magnitude > ceiling ? scale(value, ceiling / magnitude) : value;
}

}  // namespace

MotionController::MotionController(const IClock& clock, const ILocalization& localization,
                                   IFlightControl& flight, MotionConfig config)
    : clock_(clock), localization_(localization), flight_(flight), config_(config)
{
    if (!positive(config.position_gain_per_s) || !positive(config.max_command_speed_mps) ||
        !positive(config.max_command_acceleration_mps2) || !positive(config.max_position_error_m) ||
        !positive(config.max_velocity_error_mps) || !positive(config.arrival_position_m) ||
        !positive(config.arrival_speed_mps) || config.arrival_position_m > config.max_position_error_m ||
        config.arrival_speed_mps > config.max_velocity_error_mps ||
        config.max_command_speed_mps > std::numeric_limits<double>::max() / 4 ||
        !fraction(config.min_battery_fraction) || config.max_tick_gap == 0 ||
        config.command_ttl == 0 || config.command_ttl > config.max_tick_gap) {
        throw std::invalid_argument("invalid motion controller configuration");
    }
}

std::optional<PoseEstimate> MotionController::pose_at(Milliseconds now) const noexcept
{
    const auto pose = localization_.latest_pose();
    if (!pose || pose->sampled_at > now || now - pose->sampled_at > config_.max_input_age ||
        pose->health != EstimateHealth::healthy || pose->frame != Frame::property_enu ||
        !finite(pose->position_m) || !finite(pose->velocity_mps)) {
        return std::nullopt;
    }
    return pose;
}

bool MotionController::flight_ready(Milliseconds now) const noexcept
{
    const auto flight = flight_.status();
    return flight.connected && flight.mode == FlightMode::offboard && flight.sampled_at <= now &&
           now - flight.sampled_at <= config_.max_input_age && flight.battery_fraction &&
           fraction(*flight.battery_fraction) && *flight.battery_fraction >= config_.min_battery_fraction;
}

bool MotionController::start(Trajectory trajectory)
{
    const bool replacement = status_ == MotionStatus::inhibited || status_ == MotionStatus::stale_map;
    if (status_ != MotionStatus::idle && status_ != MotionStatus::arrived && !replacement) {
        return false;
    }
    const auto now = clock_.now();
    if (status_ != MotionStatus::idle && now < last_tick_) {
        status_ = MotionStatus::timing_fault;
        return false;
    }
    if (replacement && now < command_expires_at_) {
        return false;
    }
    const auto pose = pose_at(now);
    if (!pose) {
        if (!replacement) {
            status_ = MotionStatus::invalid_pose;
        }
        return false;
    }
    const auto initial = trajectory.sample(0);
    if (!initial || !trajectory.altitude_allowed(pose->position_m.z) ||
        norm(subtract(initial->position_m, pose->position_m)) >
            std::min(config_.arrival_position_m, trajectory.tracking_radius_m()) ||
        norm(pose->velocity_mps) > config_.arrival_speed_mps) {
        if (!replacement) {
            status_ = MotionStatus::infeasible_join;
        }
        return false;
    }
    if (replacement) {
        last_command_ = {};
    }
    trajectory_ = std::move(trajectory);
    started_at_ = last_tick_ = now;
    status_ = MotionStatus::tracking;
    return true;
}

MotionStatus MotionController::inhibit() noexcept
{
    if (status_ == MotionStatus::tracking) {
        status_ = MotionStatus::inhibited;
    }
    return status_;
}

MotionStatus MotionController::tick(std::uint64_t current_map_revision) noexcept
{
    if (status_ != MotionStatus::tracking) {
        return status_;
    }

    const auto now = clock_.now();
    if (now < last_tick_ || now - last_tick_ > config_.max_tick_gap ||
        config_.command_ttl > std::numeric_limits<Milliseconds>::max() - now ||
        sequence_ == std::numeric_limits<std::uint64_t>::max()) {
        return status_ = MotionStatus::timing_fault;
    }
    if (current_map_revision != trajectory_->map_revision()) {
        return status_ = MotionStatus::stale_map;
    }
    const auto pose = pose_at(now);
    if (!pose) {
        return status_ = MotionStatus::invalid_pose;
    }
    if (!flight_ready(now)) {
        return status_ = MotionStatus::invalid_flight_status;
    }
    const double elapsed = static_cast<double>(now - started_at_) / 1000.0;
    const auto reference = trajectory_->sample(elapsed);
    if (!reference) {
        return status_ = MotionStatus::tracking_error;
    }
    const auto error = subtract(reference->position_m, pose->position_m);
    const double distance = norm(error);
    if (!trajectory_->altitude_allowed(pose->position_m.z) ||
        distance > std::min(config_.max_position_error_m, trajectory_->tracking_radius_m()) ||
        norm(subtract(reference->velocity_mps, pose->velocity_mps)) > config_.max_velocity_error_mps) {
        return status_ = MotionStatus::tracking_error;
    }
    if (elapsed >= trajectory_->duration_s() && distance <= config_.arrival_position_m &&
        norm(pose->velocity_mps) <= config_.arrival_speed_mps) {
        last_tick_ = now;
        return status_ = MotionStatus::arrived;
    }
    if (now == last_tick_) {
        return status_;
    }

    const auto desired = add(reference->velocity_mps, scale(error, config_.position_gain_per_s));
    if (!std::isfinite(norm(desired))) {
        return status_ = MotionStatus::tracking_error;
    }
    const auto bounded = limit_norm(desired, config_.max_command_speed_mps);
    const double dt = static_cast<double>(now - last_tick_) / 1000.0;
    const auto command = limit_norm(add(last_command_, limit_norm(subtract(bounded, last_command_),
                      config_.max_command_acceleration_mps2 * dt)), config_.max_command_speed_mps);
    if (flight_.submit({command, reference->yaw_rad, ++sequence_, now + config_.command_ttl}) !=
        CommandResult::accepted) {
        return status_ = MotionStatus::command_failed;
    }
    last_command_ = command;
    command_expires_at_ = now + config_.command_ttl;
    last_tick_ = now;
    return status_;
}

}  // namespace robot
