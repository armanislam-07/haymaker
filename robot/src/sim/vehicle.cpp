#include "robot/sim/vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace robot::sim {
namespace {

constexpr double pi = 3.14159265358979323846;

bool finite(Vector3 v) noexcept
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool positive(double value) noexcept
{
    return std::isfinite(value) && value > 0.0;
}

double norm(Vector3 v) noexcept
{
    return std::hypot(v.x, v.y, v.z);
}

}  // namespace

Vehicle::Vehicle(DynamicsConfig config, Vector3 initial_position_m)
    : config_(config), position_(initial_position_m)
{
    if (config.step_ms == 0 || !positive(config.velocity_time_constant_s) ||
        !positive(config.max_acceleration_mps2) || !positive(config.max_speed_mps) ||
        !positive(config.max_yaw_rate_radps) || !finite(position_) || position_.z < 0.0) {
        throw std::invalid_argument("invalid simulated vehicle configuration");
    }
}

FlightStatus Vehicle::status() const noexcept
{
    return {time_, FlightMode::offboard, true, position_.z == 0.0, 1.0};
}

CommandResult Vehicle::submit(const VelocitySetpoint& setpoint) noexcept
{
    if (setpoint.sequence == 0 || (command_ && setpoint.sequence <= command_->sequence) ||
        setpoint.expires_at <= time_ || !std::isfinite(setpoint.yaw_enu_rad) ||
        norm(setpoint.velocity_enu_mps) > config_.max_speed_mps ||
        !finite(setpoint.velocity_enu_mps)) {
        return CommandResult::rejected;
    }
    command_ = setpoint;
    return CommandResult::accepted;
}

PoseEstimate Vehicle::ground_truth() const noexcept
{
    return {time_, Frame::property_enu, position_,
            {std::cos(yaw_ / 2.0), 0.0, 0.0, std::sin(yaw_ / 2.0)},
            velocity_, EstimateHealth::healthy};
}

bool Vehicle::step() noexcept
{
    if (config_.step_ms > std::numeric_limits<Milliseconds>::max() - time_) {
        return false;
    }
    const auto end = time_ + config_.step_ms;
    const double dt = static_cast<double>(config_.step_ms) / 1000.0;
    const bool commanded = command_ && command_->expires_at >= end;
    const auto target = commanded ? command_->velocity_enu_mps : Vector3{};
    const Vector3 error{target.x - velocity_.x, target.y - velocity_.y, target.z - velocity_.z};
    const double distance = norm(error);
    if (!std::isfinite(distance)) {
        return false;
    }
    const double response = std::min(1.0, dt / config_.velocity_time_constant_s);
    const double fraction = distance == 0.0
                                ? 0.0
                                : std::min(response, config_.max_acceleration_mps2 * dt / distance);
    Vector3 velocity{velocity_.x + fraction * error.x,
                     velocity_.y + fraction * error.y,
                     velocity_.z + fraction * error.z};
    Vector3 position{position_.x + velocity.x * dt,
                     position_.y + velocity.y * dt,
                     position_.z + velocity.z * dt};
    if (!finite(velocity) || !finite(position)) {
        return false;
    }
    if (position.z <= 0.0) {
        position.z = 0.0;
        velocity.z = 0.0;
    }

    if (commanded) {
        const double target_yaw = std::remainder(command_->yaw_enu_rad, 2.0 * pi);
        const double error_yaw = std::remainder(target_yaw - yaw_, 2.0 * pi);
        const double bound = config_.max_yaw_rate_radps * dt;
        yaw_ = std::remainder(yaw_ + std::clamp(error_yaw, -bound, bound), 2.0 * pi);
    }
    position_ = position;
    velocity_ = velocity;
    time_ = end;
    return true;
}

Localization::Localization(const Vehicle& vehicle, Milliseconds max_age, Vector3 position_bias_m)
    : vehicle_(vehicle), max_age_(max_age), bias_(position_bias_m)
{
    if (!finite(bias_)) {
        throw std::invalid_argument("invalid simulated localization bias");
    }
}

void Localization::capture() noexcept
{
    sample_ = vehicle_.ground_truth();
    auto& point = sample_->position_m;
    point = {point.x + bias_.x, point.y + bias_.y, point.z + bias_.z};
    if (!finite(point)) {
        sample_->health = EstimateHealth::invalid;
        point = {};
    } else if (bias_.x != 0.0 || bias_.y != 0.0 || bias_.z != 0.0) {
        sample_->health = EstimateHealth::degraded;
    }
}

void Localization::disconnect() noexcept
{
    sample_.reset();
}

std::optional<PoseEstimate> Localization::latest_pose() const noexcept
{
    auto result = sample_;
    if (result && vehicle_.now() - result->sampled_at > max_age_) {
        result->health = EstimateHealth::invalid;
    }
    return result;
}

}  // namespace robot::sim
