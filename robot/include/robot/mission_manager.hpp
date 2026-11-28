#ifndef ROBOT_MISSION_MANAGER_HPP
#define ROBOT_MISSION_MANAGER_HPP

#include "robot/vehicle_interfaces.hpp"

namespace robot {

struct InspectionTarget {
    Vector3 position_enu_m;
    Milliseconds dwell{};
};

struct MissionRequest {
    std::uint64_t id{};
    Milliseconds first_due{};
    std::optional<Milliseconds> repeat_period;
    std::vector<InspectionTarget> targets;
};

struct MissionLimits {
    Milliseconds max_status_age;
    Milliseconds max_tick_gap;
    double min_battery_fraction;
};

struct MissionRun {
    std::uint64_t request_id{};
    std::uint64_t slot{};
};

enum class MissionState { idle, scheduled, inspecting, returning, completed, cancelled, faulted };
enum class MissionFault {
    none, clock_regressed, deadline_missed, link_lost, invalid_flight_status,
    flight_mode, not_landed, low_battery, execution_failed
};
enum class RequestResult { accepted, invalid, duplicate_or_old, busy };
enum class MissionEvent { inspection_complete, return_complete, execution_failed };

class MissionManager {
public:
    MissionManager(const IClock& clock, const IFlightControl& flight, MissionLimits limits);

    MissionManager(const MissionManager&) = delete;
    MissionManager& operator=(const MissionManager&) = delete;

    RequestResult schedule(MissionRequest request);
    void tick() noexcept;
    bool advance(MissionRun run, MissionEvent event) noexcept;
    bool cancel(std::uint64_t request_id) noexcept;

    MissionState state() const noexcept { return state_; }
    MissionFault fault() const noexcept { return fault_; }
    std::optional<MissionRun> active_run() const noexcept;
    const MissionRequest* request() const noexcept { return request_ ? &*request_ : nullptr; }

private:
    MissionFault check_flight(const FlightStatus& status, Milliseconds now) const noexcept;
    bool check_time(Milliseconds now) noexcept;
    void fail(MissionFault reason) noexcept;

    const IClock& clock_;
    const IFlightControl& flight_;
    const MissionLimits limits_;
    std::optional<MissionRequest> request_;
    std::optional<Milliseconds> last_observation_;
    std::optional<Milliseconds> last_tick_;
    std::uint64_t slot_{};
    MissionState state_{MissionState::idle};
    MissionFault fault_{MissionFault::none};
};

}  // namespace robot

#endif
