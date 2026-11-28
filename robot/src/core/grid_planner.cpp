#include "robot/grid_planner.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace robot {
namespace {

constexpr int max_cells = 1'000'000;
constexpr GridCell neighbors[]{{1, 0}, {0, 1}, {-1, 0}, {0, -1}};

std::size_t index(GridCell cell, int columns) noexcept
{
    return static_cast<std::size_t>(cell.row * columns + cell.column);
}

bool axis_representable(double origin, int count, double resolution) noexcept
{
    const double first = origin + 0.5 * resolution;
    const double last = origin + (count - 0.5) * resolution;
    const double edge = origin + count * resolution;
    const double extent = std::max(std::abs(origin), std::abs(edge));
    const double spacing = std::nextafter(extent, std::numeric_limits<double>::infinity()) - extent;
    return origin < first && last < edge && spacing / resolution < 0.25;
}

int manhattan(GridCell a, GridCell b) noexcept
{
    return std::abs(a.column - b.column) + std::abs(a.row - b.row);
}

struct Candidate {
    int rank;
    int steps;
    std::size_t index;

    bool operator>(const Candidate& other) const noexcept
    {
        return std::tie(rank, steps, index) > std::tie(other.rank, other.steps, other.index);
    }
};

}  // namespace

OccupancyGrid::OccupancyGrid(GridGeometry geometry, GridFence fence, double clearance_m,
                             std::uint64_t revision, std::vector<Occupancy> row_major)
    : geometry_(geometry), revision_(revision)
{
    const auto [columns, rows, west, south, resolution, altitude] = geometry;
    if (columns <= 0 || rows <= 0 || columns > max_cells / rows ||
        row_major.size() != static_cast<std::size_t>(columns * rows) ||
        !std::isfinite(resolution) || resolution <= 0.0 ||
        !std::isfinite(resolution * max_cells) || !std::isfinite(altitude) ||
        !axis_representable(west, columns, resolution) ||
        !axis_representable(south, rows, resolution) ||
        !std::isfinite(clearance_m) || clearance_m < 0.0 ||
        !contains(fence.lower) || fence.upper.column > columns || fence.upper.row > rows ||
        fence.upper.column <= fence.lower.column || fence.upper.row <= fence.lower.row) {
        throw std::invalid_argument("invalid occupancy grid or geofence");
    }

    traversable_.resize(row_major.size());
    const long double clearance = static_cast<long double>(clearance_m) / resolution;
    for (int row = fence.lower.row; row < fence.upper.row; ++row) {
        for (int col = fence.lower.column; col < fence.upper.column; ++col) {
            const auto i = index({col, row}, columns);
            const int edge_gap = std::min({col - fence.lower.column, fence.upper.column - col - 1,
                                           row - fence.lower.row, fence.upper.row - row - 1});
            traversable_[i] = row_major[i] == Occupancy::free &&
                              (clearance_m == 0.0 || edge_gap > clearance);
        }
    }
    if (clearance_m == 0.0 ||
        std::none_of(traversable_.begin(), traversable_.end(), [](bool free) { return free; })) {
        return;
    }

    // The closed squares of cells one index apart touch. An extra index on each
    // axis therefore covers every cell whose square can lie within clearance.
    const long double clearance_squared = clearance * clearance;
    const int radius = static_cast<int>(std::floor(clearance)) + 1;
    for (int row = fence.lower.row; row < fence.upper.row; ++row) {
        for (int col = fence.lower.column; col < fence.upper.column; ++col) {
            if (row_major[index({col, row}, columns)] == Occupancy::free) {
                continue;
            }
            for (int y = std::max(fence.lower.row, row - radius);
                 y < std::min(fence.upper.row, row + radius + 1); ++y) {
                for (int x = std::max(fence.lower.column, col - radius);
                     x < std::min(fence.upper.column, col + radius + 1); ++x) {
                    const int dx = std::max(0, std::abs(x - col) - 1);
                    const int dy = std::max(0, std::abs(y - row) - 1);
                    if (static_cast<long double>(dx) * dx +
                            static_cast<long double>(dy) * dy <= clearance_squared) {
                        traversable_[index({x, y}, columns)] = false;
                    }
                }
            }
        }
    }
}

bool OccupancyGrid::contains(GridCell cell) const noexcept
{
    return cell.column >= 0 && cell.column < columns() && cell.row >= 0 && cell.row < rows();
}

bool OccupancyGrid::traversable(GridCell cell) const noexcept
{
    return contains(cell) && traversable_[index(cell, columns())];
}

std::optional<Vector3> OccupancyGrid::center(GridCell cell) const noexcept
{
    if (!contains(cell)) {
        return std::nullopt;
    }
    return Vector3{geometry_.west_m + (cell.column + 0.5) * resolution_m(),
                   geometry_.south_m + (cell.row + 0.5) * resolution_m(),
                   geometry_.altitude_m};
}

PlanResult plan_grid_path(const OccupancyGrid& map, GridCell start, GridCell goal)
{
    if (!map.traversable(start)) {
        return {PlanStatus::invalid_start, std::nullopt};
    }
    if (!map.traversable(goal)) {
        return {PlanStatus::invalid_goal, std::nullopt};
    }

    const int width = map.columns();
    const auto count = static_cast<std::size_t>(width * map.rows());
    const auto source = index(start, width);
    const auto destination = index(goal, width);
    std::vector<int> steps(count, std::numeric_limits<int>::max());
    std::vector<std::size_t> parent(count, count);
    std::priority_queue<Candidate, std::vector<Candidate>, std::greater<Candidate>> frontier;
    steps[source] = 0;
    frontier.push({manhattan(start, goal), 0, source});
    const auto cell_at = [width](std::size_t i) {
        return GridCell{static_cast<int>(i % width), static_cast<int>(i / width)};
    };

    while (!frontier.empty()) {
        const auto current = frontier.top();
        frontier.pop();
        if (current.steps != steps[current.index]) {
            continue;
        }
        if (current.index == destination) {
            GridPath path{map.revision(), {}, current.steps * map.resolution_m()};
            for (auto node = destination; node != count; node = parent[node]) {
                path.cells.push_back(cell_at(node));
            }
            std::reverse(path.cells.begin(), path.cells.end());
            return {PlanStatus::found, std::move(path)};
        }
        const auto cell = cell_at(current.index);
        for (const auto offset : neighbors) {
            const GridCell next{cell.column + offset.column, cell.row + offset.row};
            if (!map.traversable(next)) {
                continue;
            }
            const auto next_index = index(next, width);
            const int candidate_steps = current.steps + 1;
            if (candidate_steps < steps[next_index]) {
                steps[next_index] = candidate_steps;
                parent[next_index] = current.index;
                frontier.push({candidate_steps + manhattan(next, goal), candidate_steps, next_index});
            }
        }
    }
    return {PlanStatus::unreachable, std::nullopt};
}

bool validate_grid_path(const OccupancyGrid& map, const GridPath& path) noexcept
{
    if (path.map_revision != map.revision() || path.cells.empty() ||
        path.cost_m != (path.cells.size() - 1) * map.resolution_m()) {
        return false;
    }
    for (std::size_t i = 0; i < path.cells.size(); ++i) {
        if (!map.traversable(path.cells[i]) ||
            (i != 0 && manhattan(path.cells[i - 1], path.cells[i]) != 1)) {
            return false;
        }
    }
    return true;
}

}  // namespace robot
