#include "robot/mission_manager.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace robot {
namespace {

bool valid_fraction(double value) noexcept
{
    return std::isfinite(value) && value >= 0.0 && value <= 1.0;
}

bool valid_target(const InspectionTarget& target) noexcept
{
    const auto& point = target.position_enu_m;
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

}  // namespace

MissionManager::MissionManager(const IClock& clock, const IFlightControl& flight,
                               MissionLimits limits)
    : clock_(clock), flight_(flight), limits_(limits)
{
    if (limits.max_tick_gap == 0 || !valid_fraction(limits.min_battery_fraction)) {
        throw std::invalid_argument("invalid mission supervision limits");
    }
}

RequestResult MissionManager::schedule(MissionRequest request)
{
    if (request.id == 0 || (request.repeat_period && *request.repeat_period == 0) ||
        request.targets.empty() ||
        !std::all_of(request.targets.begin(), request.targets.end(), valid_target)) {
        return RequestResult::invalid;
    }
    if (request_ && request.id <= request_->id) {
        return RequestResult::duplicate_or_old;
    }
    if (state_ == MissionState::scheduled || active_run() ||
        (state_ == MissionState::completed && request_->repeat_period)) {
        return RequestResult::busy;
    }
    request_ = std::move(request);
    fault_ = MissionFault::none;
    state_ = MissionState::scheduled;
    return RequestResult::accepted;
}

std::optional<MissionRun> MissionManager::active_run() const noexcept
{
    if (state_ == MissionState::inspecting || state_ == MissionState::returning) {
        return MissionRun{request_->id, slot_};
    }
    return std::nullopt;
}

MissionFault MissionManager::check_flight(const FlightStatus& status,
                                          Milliseconds now) const noexcept
{
    if (!status.connected) {
        return MissionFault::link_lost;
    }
    if (status.sampled_at > now || now - status.sampled_at > limits_.max_status_age ||
        !status.battery_fraction || !valid_fraction(*status.battery_fraction)) {
        return MissionFault::invalid_flight_status;
    }
    if (status.mode != FlightMode::offboard) {
        return MissionFault::flight_mode;
    }
    if (*status.battery_fraction < limits_.min_battery_fraction) {
        return MissionFault::low_battery;
    }
    return MissionFault::none;
}

void MissionManager::fail(MissionFault reason) noexcept
{
    fault_ = reason;
    state_ = MissionState::faulted;
}

bool MissionManager::check_time(Milliseconds now) noexcept
{
    if (last_observation_ && now < *last_observation_) {
        fail(MissionFault::clock_regressed);
        return false;
    }
    last_observation_ = now;
    if (active_run() && now - *last_tick_ > limits_.max_tick_gap) {
        fail(MissionFault::deadline_missed);
        return false;
    }
    return true;
}

void MissionManager::tick() noexcept
{
    const bool active = active_run().has_value();
    const bool recurring = state_ == MissionState::completed && request_->repeat_period;
    if (!active && !recurring && state_ != MissionState::scheduled) {
        return;
    }

    const auto now = clock_.now();
    if (!check_time(now)) {
        return;
    }
    last_tick_ = now;
    if (!active && now < request_->first_due) {
        return;
    }
    const auto slot = request_->repeat_period
                          ? (now - request_->first_due) / *request_->repeat_period
                          : 0;
    if (recurring && slot <= slot_) {
        return;
    }

    const auto status = flight_.status();
    const auto health = check_flight(status, now);
    if (health != MissionFault::none) {
        fail(health);
    } else if (!active && !status.landed) {
        fail(MissionFault::not_landed);
    } else if (!active) {
        slot_ = slot;
        state_ = MissionState::inspecting;
    }
}

bool MissionManager::advance(MissionRun run, MissionEvent event) noexcept
{
    const auto active = active_run();
    if (!active || active->request_id != run.request_id || active->slot != run.slot) {
        return false;
    }
    if (event == MissionEvent::execution_failed) {
        fail(MissionFault::execution_failed);
        return true;
    }
    const auto now = clock_.now();
    if (!check_time(now)) {
        return false;
    }
    const auto status = flight_.status();
    const auto health = check_flight(status, now);
    if (health != MissionFault::none) {
        fail(health);
        return false;
    }
    if (state_ == MissionState::inspecting && event == MissionEvent::inspection_complete) {
        state_ = MissionState::returning;
        return true;
    }
    if (state_ == MissionState::returning && event == MissionEvent::return_complete && status.landed) {
        state_ = MissionState::completed;
        // A slot elapsed during execution is skipped, including the slot containing completion.
        if (request_->repeat_period) {
            slot_ = (now - request_->first_due) / *request_->repeat_period;
        }
        return true;
    }
    return false;
}

bool MissionManager::cancel(std::uint64_t request_id) noexcept
{
    if (!request_ || request_->id != request_id) {
        return false;
    }
    if (state_ == MissionState::scheduled || active_run() ||
        (state_ == MissionState::completed && request_->repeat_period)) {
        state_ = MissionState::cancelled;
        return true;
    }
    return false;
}

}  // namespace robot
