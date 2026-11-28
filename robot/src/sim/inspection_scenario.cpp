#include "robot/sim/inspection_scenario.hpp"

#include "robot/lidar_navigation.hpp"
#include "robot/sim/vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robot::sim {
namespace {

constexpr GridGeometry geometry{9, 9, 0, 0, 1, 1};
constexpr GridFence fence{{0, 0}, {9, 9}};
constexpr GridCell home{1, 1};
constexpr double clearance = 0.1;
constexpr Milliseconds step_ms = 20;
constexpr Milliseconds obstacle_delay = 280;
constexpr Milliseconds time_limit = 180000;
constexpr TrajectoryLimits trajectory_limits{0.8, 1, 3, 0.96, 1.04, 0};
constexpr Vector3 house{4.5, 4.5, 1};
constexpr Vector3 temporary_obstacle{4.5, 1.5, 1};

std::vector<Occupancy> property_prior()
{
    std::vector<Occupancy> cells(81, Occupancy::free);
    cells[40] = Occupancy::occupied;
    return cells;
}

double distance_to_square(Vector3 position, Vector3 center)
{
    return std::hypot(std::max(0.0, std::abs(position.x - center.x) - 0.5),
                      std::max(0.0, std::abs(position.y - center.y) - 0.5));
}

class ScenarioFlight final : public IFlightControl {
public:
    explicit ScenarioFlight(Vehicle& vehicle) : vehicle_(vehicle) {}

    FlightStatus status() const noexcept override
    {
        auto status = vehicle_.status();
        status.connected = connected;
        status.battery_fraction = battery;
        return status;
    }

    CommandResult submit(const VelocitySetpoint& command) noexcept override
    {
        if (!connected) {
            return CommandResult::disconnected;
        }
        auto forwarded = command;
        forwarded.sequence = accepted + 1;
        const auto result = vehicle_.submit(forwarded);
        if (result == CommandResult::accepted) {
            ++accepted;
        }
        return result;
    }

    bool vertical(double velocity)
    {
        return submit({{0, 0, velocity}, 0, 0, vehicle_.now() + step_ms}) ==
               CommandResult::accepted;
    }

    bool connected{true};
    double battery{1};
    std::uint64_t accepted{};

private:
    Vehicle& vehicle_;
};

class PropertyLidar final : public ILidarSource {
public:
    explicit PropertyLidar(const Vehicle& vehicle) : vehicle_(vehicle) {}

    ScanStatus poll(PointCloud& output) override
    {
        if (!connected) {
            return ScanStatus::disconnected;
        }
        if (silent) {
            return ScanStatus::no_data;
        }
        output = capture();
        return ScanStatus::available;
    }

    PointCloud capture()
    {
        const auto p = vehicle_.ground_truth().position_m;
        PointCloud output{vehicle_.now(), ++sequence_, Frame::lidar_sensor, {}};
        const auto add = [&](Vector3 obstacle) {
            output.points_m.push_back({obstacle.x - p.x, obstacle.y - p.y, obstacle.z - p.z});
        };
        add(house);
        if (obstacle_visible) {
            add(temporary_obstacle);
        }
        if (wall_visible) {
            for (int row = 2; row < 9; ++row) {
                add({4.5, row + 0.5, 1});
            }
        }
        return output;
    }

    bool connected{true};
    bool silent{};
    bool obstacle_visible{};
    bool wall_visible{};

private:
    const Vehicle& vehicle_;
    std::uint64_t sequence_{};
};

class ScenarioPose final : public ILocalization {
public:
    explicit ScenarioPose(const ILocalization& source) : source_(source) {}
    std::optional<PoseEstimate> latest_pose() const noexcept override
    {
        auto pose = source_.latest_pose();
        if (pose && outside) {
            pose->position_m.x = -1;
        }
        return pose;
    }
    bool outside{};

private:
    const ILocalization& source_;
};

enum class Phase { takeoff, plan, track, dwell, land };

}  // namespace

std::vector<ScenarioTarget> default_inspection_route()
{
    return {{{7, 1}, 200}, {{7, 7}, 300}, {{1, 7}, 100}};
}

ScenarioReport run_inspection_scenario(const std::vector<ScenarioTarget>& route,
                                       IAIScanConsumer& consumer, ScenarioFault fault)
{
    ScenarioReport report;
    const OccupancyGrid prior{geometry, fence, clearance, 1, property_prior()};
    MissionRequest request{1, 0, std::nullopt, {}};
    for (const auto& target : route) {
        if (!prior.traversable(target.cell) || target.dwell > time_limit) {
            return report;
        }
        request.targets.push_back({*prior.center(target.cell), target.dwell});
    }
    const auto home_position = *prior.center(home);
    Vehicle vehicle{{step_ms, 0.12, 4, 1.2, 1}, {home_position.x, home_position.y, 0}};
    Localization localization{vehicle, 0};
    ScenarioPose pose{localization};
    ScenarioFlight flight{vehicle};
    PropertyLidar sensor{vehicle};
    LidarNavigation navigation{vehicle, pose, sensor, geometry, fence, clearance, 1,
                               property_prior(), {{}, {}, 0.05, 15, 0.25, 0, 40, 0, 16}};
    MissionManager mission{vehicle, flight, {20, 30, 0.25}};
    MotionController control{vehicle, pose, flight,
                             {2, 1.2, 2, 0.23, 0.6, 0.025, 0.025, 0.25, 20, 30, 20}};
    if (mission.schedule(std::move(request)) != RequestResult::accepted) {
        return report;
    }
    ScanHandoff handoff{consumer, route.size(), 16, 0};
    DiagnosticBuffer diagnostics{16};
    report.min_clearance_m = std::numeric_limits<double>::infinity();
    report.stop = ScenarioStop::time_limit;
    Phase phase = Phase::takeoff;
    GridCell current = home;
    std::size_t target_index = 0;
    Milliseconds dwell_started = 0;
    std::optional<Milliseconds> initial_track;
    bool injected = false;
    bool replacement = false;

    const auto log = [&](DiagnosticSeverity severity, std::uint32_t reason) {
        diagnostics.try_emit({vehicle.now(), 1, DiagnosticComponent::mission, severity, reason});
    };
    const auto stop = [&](ScenarioStop reason) {
        control.inhibit();
        if (const auto run = mission.active_run()) {
            mission.advance(*run, MissionEvent::execution_failed);
        }
        report.stop = reason;
    };
    const auto audit = [&] {
        const auto p = vehicle.ground_truth().position_m;
        double distance = std::min({p.x, p.y, 9 - p.x, 9 - p.y, distance_to_square(p, house)});
        if (sensor.obstacle_visible) {
            distance = std::min(distance, distance_to_square(p, temporary_obstacle));
        }
        if (sensor.wall_visible) {
            for (int row = 2; row < 9; ++row) {
                distance = std::min(distance, distance_to_square(p, {4.5, row + 0.5, 1}));
            }
        }
        report.min_clearance_m = std::min(report.min_clearance_m, distance);
        report.occupied_cell_entered |= distance <= 0;
    };

    while (vehicle.now() < time_limit) {
        const auto now = vehicle.now();
        if (!injected && initial_track && now - *initial_track >= obstacle_delay) {
            injected = true;
            switch (fault) {
            case ScenarioFault::none: sensor.obstacle_visible = true; break;
            case ScenarioFault::blocked_route:
                sensor.obstacle_visible = sensor.wall_visible = true;
                break;
            case ScenarioFault::localization_loss: break;
            case ScenarioFault::lidar_disconnect: sensor.connected = false; break;
            case ScenarioFault::lidar_silence: sensor.silent = true; break;
            case ScenarioFault::geofence_violation: pose.outside = true; break;
            case ScenarioFault::low_battery: flight.battery = 0.1; break;
            case ScenarioFault::link_loss: flight.connected = false; break;
            case ScenarioFault::cancellation: mission.cancel(1); break;
            case ScenarioFault::deadline_overrun:
                if (!vehicle.step() || !vehicle.step()) {
                    stop(ScenarioStop::motion);
                    break;
                }
                continue;
            }
        }
        if (report.stop != ScenarioStop::time_limit) {
            break;
        }
        if (injected && fault == ScenarioFault::localization_loss) {
            localization.disconnect();
        } else {
            localization.capture();
        }
        mission.tick();
        if (mission.state() == MissionState::cancelled || mission.state() == MissionState::faulted) {
            stop(mission.state() == MissionState::cancelled ? ScenarioStop::cancelled
                                                            : ScenarioStop::mission_fault);
            break;
        }
        const auto sample = pose.latest_pose();
        if (!sample) {
            stop(ScenarioStop::localization);
            break;
        }
        const auto& p = sample->position_m;
        if (std::min({p.x, p.y, 9 - p.x, 9 - p.y}) <= clearance) {
            stop(ScenarioStop::geofence);
            break;
        }
        if (navigation.poll() != LidarHealth::healthy) {
            stop(ScenarioStop::lidar);
            break;
        }
        audit();
        const auto run = mission.active_run();
        const bool returning = mission.state() == MissionState::returning;
        const auto goal = returning ? home : route[target_index].cell;

        switch (phase) {
        case Phase::takeoff:
            // Simulation-only departure within the home column.
            if (!navigation.fresh_map()->traversable(home)) {
                stop(ScenarioStop::no_route);
            } else if (std::abs(p.z - 1) <= 0.015 && std::abs(sample->velocity_mps.z) <= 0.025) {
                phase = Phase::plan;
            } else if (!flight.vertical(std::clamp(1.6 * (1 - p.z), -0.5, 0.5))) {
                stop(ScenarioStop::motion);
            }
            break;
        case Phase::plan: {
            const auto result = navigation.replan(current, goal);
            if (!result || !result->path) {
                stop(ScenarioStop::no_route);
                break;
            }
            auto trajectory = Trajectory::generate(*navigation.fresh_map(), *result->path,
                                                   trajectory_limits);
            if (!trajectory) {
                stop(ScenarioStop::no_route);
            } else if (control.start(std::move(*trajectory))) {
                phase = Phase::track;
                if (!initial_track) {
                    initial_track = now;
                }
                if (replacement) {
                    ++report.replans;
                    replacement = false;
                    log(DiagnosticSeverity::info, 1);
                }
            } else if (!replacement) {
                stop(ScenarioStop::motion);
            }
            break;
        }
        case Phase::track: {
            const auto status = navigation.tick(control);
            if (status == MotionStatus::stale_map) {
                current = {static_cast<int>(std::floor(p.x)), static_cast<int>(std::floor(p.y))};
                phase = Phase::plan;
                replacement = true;
            } else if (status == MotionStatus::arrived) {
                current = goal;
                dwell_started = now + step_ms;
                phase = returning ? Phase::land : Phase::dwell;
            } else if (status != MotionStatus::tracking) {
                stop(ScenarioStop::motion);
            }
            break;
        }
        case Phase::dwell:
            if (now - dwell_started >= mission.request()->targets[target_index].dwell) {
                const auto scan_id = target_index + 1;
                if (handoff.try_submit(sensor.capture(), {1, scan_id, 1, *sample, std::nullopt}) !=
                    ScanSubmitResult::queued) {
                    stop(ScenarioStop::motion);
                    break;
                }
                ++report.scans_queued;
                ++target_index;
                if (target_index == route.size() &&
                    (!run || !mission.advance(*run, MissionEvent::inspection_complete))) {
                    stop(ScenarioStop::mission_fault);
                }
                phase = Phase::plan;
            }
            break;
        case Phase::land:
            if (!navigation.fresh_map()->traversable(home)) {
                stop(ScenarioStop::no_route);
            } else if (flight.status().landed) {
                if (run && mission.advance(*run, MissionEvent::return_complete)) {
                    report.stop = ScenarioStop::completed;
                } else {
                    stop(ScenarioStop::mission_fault);
                }
            } else if (!flight.vertical(-0.35)) {
                stop(ScenarioStop::motion);
            }
            break;
        }
        if (report.stop != ScenarioStop::time_limit) {
            break;
        }
        if (!vehicle.step()) {
            stop(ScenarioStop::motion);
            break;
        }
    }
    if (report.stop == ScenarioStop::time_limit) {
        stop(ScenarioStop::time_limit);
    }
    log(report.stop == ScenarioStop::completed ? DiagnosticSeverity::info : DiagnosticSeverity::fault,
        100 + static_cast<std::uint32_t>(report.stop));
    report.commands_at_stop = flight.accepted;
    for (int i = 0; i < 25; ++i) {
        navigation.tick(control);
        if (!vehicle.step()) {
            break;
        }
        audit();
    }
    report.commands_after_settling = flight.accepted;
    report.final_pose = vehicle.ground_truth();
    report.landed = flight.status().landed;
    report.state = mission.state();
    report.mission_fault = mission.fault();
    while (const auto event = diagnostics.try_pop()) {
        report.diagnostics.push_back(*event);
    }
    handoff.close();
    report.scan_stats = handoff.stats();
    return report;
}

}  // namespace robot::sim
