#ifndef ROBOT_SIM_INSPECTION_SCENARIO_HPP
#define ROBOT_SIM_INSPECTION_SCENARIO_HPP

#include "robot/diagnostics.hpp"
#include "robot/grid_planner.hpp"
#include "robot/mission_manager.hpp"
#include "robot/scan_handoff.hpp"

namespace robot::sim {

struct ScenarioTarget {
    GridCell cell;
    Milliseconds dwell;
};

enum class ScenarioFault { none, localization_loss, lidar_disconnect, lidar_silence, deadline_overrun,
                           geofence_violation, low_battery, link_loss, cancellation, blocked_route };

enum class ScenarioStop { completed, cancelled, mission_fault, localization, lidar, geofence,
                          no_route, motion, time_limit, invalid_route };

struct ScenarioReport {
    ScenarioStop stop{ScenarioStop::invalid_route};
    MissionState state{MissionState::idle};
    MissionFault mission_fault{MissionFault::none};
    PoseEstimate final_pose;
    bool landed{};
    bool occupied_cell_entered{};
    double min_clearance_m{};
    std::size_t replans{};
    std::size_t scans_queued{};
    std::uint64_t commands_at_stop{};
    std::uint64_t commands_after_settling{};
    ScanHandoffStats scan_stats{};
    std::vector<DiagnosticEvent> diagnostics;
};

std::vector<ScenarioTarget> default_inspection_route();
ScenarioReport run_inspection_scenario(const std::vector<ScenarioTarget>& route,
                                       IAIScanConsumer& consumer,
                                       ScenarioFault fault = ScenarioFault::none);

}  // namespace robot::sim

#endif
