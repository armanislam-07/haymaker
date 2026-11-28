#ifndef ROBOT_GRID_PLANNER_HPP
#define ROBOT_GRID_PLANNER_HPP

#include "robot/vehicle_interfaces.hpp"

namespace robot {

struct GridCell {
    int column{};
    int row{};
};

enum class Occupancy { unknown, free, occupied };

// Inclusive lower and exclusive upper cell indices.
struct GridFence {
    GridCell lower;
    GridCell upper;
};

struct GridGeometry {
    int columns;
    int rows;
    double west_m;
    double south_m;
    double resolution_m;
    double altitude_m;
};

class OccupancyGrid {
public:
    OccupancyGrid(GridGeometry geometry, GridFence fence, double clearance_m,
                  std::uint64_t revision, std::vector<Occupancy> row_major);

    OccupancyGrid(const OccupancyGrid&) = default;
    OccupancyGrid& operator=(const OccupancyGrid&) = delete;

    bool traversable(GridCell cell) const noexcept;
    std::optional<Vector3> center(GridCell cell) const noexcept;
    int columns() const noexcept { return geometry_.columns; }
    int rows() const noexcept { return geometry_.rows; }
    double resolution_m() const noexcept { return geometry_.resolution_m; }
    std::uint64_t revision() const noexcept { return revision_; }

private:
    bool contains(GridCell cell) const noexcept;
    GridGeometry geometry_;
    std::uint64_t revision_;
    std::vector<bool> traversable_;
};

enum class PlanStatus { found, invalid_start, invalid_goal, unreachable };

struct GridPath {
    std::uint64_t map_revision{};
    std::vector<GridCell> cells;
    double cost_m{};
};

struct PlanResult {
    PlanStatus status;
    std::optional<GridPath> path;
};

PlanResult plan_grid_path(const OccupancyGrid& map, GridCell start, GridCell goal);
bool validate_grid_path(const OccupancyGrid& map, const GridPath& path) noexcept;

}  // namespace robot

#endif
