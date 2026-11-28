#include "robot/grid_planner.hpp"

#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <stdexcept>

namespace robot {
namespace {

OccupancyGrid open_grid(int columns, int rows, double resolution)
{
    return {{columns, rows, -3, 7, resolution, 5}, {{0, 0}, {columns, rows}}, 0, 1,
            std::vector<Occupancy>(columns * rows, Occupancy::free)};
}

TEST(GridPlanner, OpenGridCostMatchesManhattanDistanceInMetres)
{
    const auto map = open_grid(5, 4, 0.5);
    const auto result = plan_grid_path(map, {0, 0}, {4, 3});
    ASSERT_EQ(result.status, PlanStatus::found);
    ASSERT_TRUE(result.path);
    ASSERT_EQ(result.path->cells.size(), 8U);
    EXPECT_DOUBLE_EQ(result.path->cost_m, 3.5);
    const auto first = map.center(result.path->cells.front());
    const auto last = map.center(result.path->cells.back());
    ASSERT_TRUE(first);
    ASSERT_TRUE(last);
    EXPECT_DOUBLE_EQ(first->x, -2.75);
    EXPECT_DOUBLE_EQ(first->y, 7.25);
    EXPECT_DOUBLE_EQ(last->x, -0.75);
    EXPECT_DOUBLE_EQ(last->y, 8.75);
    EXPECT_DOUBLE_EQ(last->z, 5);
    EXPECT_TRUE(validate_grid_path(map, *result.path));
}

TEST(GridPlanner, SameCellRequiresNoMotion)
{
    const auto map = open_grid(1, 1, 1);
    const auto result = plan_grid_path(map, {0, 0}, {0, 0});
    ASSERT_TRUE(result.path);
    EXPECT_EQ(result.path->cells.size(), 1U);
    EXPECT_DOUBLE_EQ(result.path->cost_m, 0);
    EXPECT_TRUE(validate_grid_path(map, *result.path));
}

TEST(GridPlanner, BlockedUnknownAndOutOfBoundsEndpointsHaveTypedErrors)
{
    const OccupancyGrid map{{3, 1, 0, 0, 1, 4}, {{0, 0}, {3, 1}}, 0, 1,
                            {Occupancy::occupied, Occupancy::free, Occupancy::unknown}};
    EXPECT_EQ(plan_grid_path(map, {0, 0}, {1, 0}).status, PlanStatus::invalid_start);
    EXPECT_EQ(plan_grid_path(map, {1, 0}, {0, 0}).status, PlanStatus::invalid_goal);
    EXPECT_EQ(plan_grid_path(map, {1, 0}, {2, 0}).status, PlanStatus::invalid_goal);
    EXPECT_EQ(plan_grid_path(map, {2, 0}, {1, 0}).status, PlanStatus::invalid_start);
    EXPECT_EQ(plan_grid_path(map, {-1, 0}, {1, 0}).status, PlanStatus::invalid_start);
    EXPECT_FALSE(map.center({3, 0}));
}

TEST(GridPlanner, NewMapRevisionForcesRevalidationAndPlanning)
{
    const auto before = open_grid(5, 3, 1);
    const auto original = plan_grid_path(before, {0, 1}, {4, 1});
    ASSERT_TRUE(original.path);
    EXPECT_DOUBLE_EQ(original.path->cost_m, 4);
    std::vector<Occupancy> cells(15, Occupancy::free);
    cells[7] = Occupancy::occupied;
    const OccupancyGrid detour{{5, 3, -3, 7, 1, 5}, {{0, 0}, {5, 3}}, 0, 2, cells};
    EXPECT_FALSE(validate_grid_path(detour, *original.path));
    auto relabeled = *original.path;
    relabeled.map_revision = 2;
    EXPECT_FALSE(validate_grid_path(detour, relabeled));
    const auto alternative = plan_grid_path(detour, {0, 1}, {4, 1});
    ASSERT_TRUE(alternative.path);
    EXPECT_DOUBLE_EQ(alternative.path->cost_m, 6);
    EXPECT_TRUE(validate_grid_path(detour, *alternative.path));

    cells[2] = cells[12] = Occupancy::unknown;
    const OccupancyGrid blocked{{5, 3, -3, 7, 1, 5}, {{0, 0}, {5, 3}}, 0, 3, cells};
    const auto unreachable = plan_grid_path(blocked, {0, 1}, {4, 1});
    EXPECT_EQ(unreachable.status, PlanStatus::unreachable);
    EXPECT_FALSE(unreachable.path);
}

TEST(OccupancyGrid, UsesClosedSquareDistanceForClearance)
{
    std::vector<Occupancy> cells(121, Occupancy::free);
    cells[60] = Occupancy::occupied;
    const GridGeometry geometry{11, 11, 0, 0, 1, 4};
    const GridFence fence{{0, 0}, {11, 11}};
    const OccupancyGrid near{geometry, fence, 1, 1, cells};
    // The occupied cell ends at x=6. The square at column 7 starts at x=7.
    EXPECT_FALSE(near.traversable({7, 5}));
    EXPECT_TRUE(near.traversable({7, 7}));  // Diagonal separation sqrt(2).
    EXPECT_TRUE(near.traversable({8, 5}));
    EXPECT_FALSE(near.traversable({6, 6}));  // Corner contact.
    cells[60] = Occupancy::unknown;
    const OccupancyGrid unknown{geometry, fence, 1.5, 2, cells};
    EXPECT_FALSE(unknown.traversable({7, 7}));
    EXPECT_TRUE(unknown.traversable({8, 5}));
}

TEST(OccupancyGrid, FenceAndClearanceExcludeBoundaryAndOutsideCells)
{
    const GridGeometry geometry{9, 9, 0, 0, 1, 4};
    const GridFence fence{{1, 1}, {8, 8}};
    const std::vector<Occupancy> cells(81, Occupancy::free);
    const OccupancyGrid exact{geometry, fence, 0, 1, cells};
    EXPECT_FALSE(exact.traversable({0, 4}));
    EXPECT_TRUE(exact.traversable({1, 4}));
    EXPECT_TRUE(exact.traversable({7, 4}));
    EXPECT_FALSE(exact.traversable({8, 4}));
    const OccupancyGrid inset{geometry, fence, 1, 2, cells};
    EXPECT_FALSE(inset.traversable({2, 4}));
    EXPECT_TRUE(inset.traversable({3, 4}));
    EXPECT_TRUE(inset.traversable({5, 4}));
    EXPECT_FALSE(inset.traversable({6, 4}));
    EXPECT_EQ(plan_grid_path(inset, {4, 4}, {8, 4}).status, PlanStatus::invalid_goal);
    const OccupancyGrid empty{geometry, fence, std::numeric_limits<double>::max(), 3, cells};
    EXPECT_FALSE(empty.traversable({4, 4}));
}

TEST(OccupancyGrid, RejectsInvalidGeometryFenceAndOccupancySize)
{
    const GridGeometry geometry{1, 1, 0, 0, 1, 0};
    const GridFence fence{{0, 0}, {1, 1}};
    EXPECT_THROW((OccupancyGrid{geometry, fence, 0, 0, {}}), std::invalid_argument);
    EXPECT_THROW((OccupancyGrid{geometry, {{0, 0}, {2, 1}}, 0, 0, {Occupancy::free}}),
                 std::invalid_argument);
    EXPECT_THROW((OccupancyGrid{geometry, fence, -1, 0, {Occupancy::free}}),
                 std::invalid_argument);
    EXPECT_THROW((OccupancyGrid{{1, 1, 1e30, 0, 1, 0}, fence, 0, 0, {Occupancy::free}}),
                 std::invalid_argument);
    EXPECT_THROW((OccupancyGrid{{999999, 2, 0, 0, 1, 0}, fence, 0, 0, {}}),
                 std::invalid_argument);
}

TEST(GridPlanner, ValidationRejectsJumpsDiagonalsAndWrongCosts)
{
    const auto map = open_grid(3, 3, 1);
    EXPECT_FALSE(validate_grid_path(map, {1, {}, 0}));
    EXPECT_FALSE(validate_grid_path(map, {1, {{0, 0}, {2, 0}}, 1}));
    EXPECT_FALSE(validate_grid_path(map, {1, {{0, 0}, {1, 1}}, 1}));
    EXPECT_FALSE(validate_grid_path(map, {1, {{0, 0}, {1, 0}}, 2}));
    EXPECT_FALSE(validate_grid_path(map, {1, {{0, 0}, {1, 0}},
                                         std::numeric_limits<double>::quiet_NaN()}));
}

TEST(GridPlanner, ExhaustiveSmallMapsMatchIndependentBreadthFirstOracle)
{
    // Adjacency table is written independently of the planner and grid indexing code.
    constexpr int edges[9][4]{{1, 3, -1, -1}, {0, 2, 4, -1}, {1, 5, -1, -1},
                              {0, 4, 6, -1}, {1, 3, 5, 7}, {2, 4, 8, -1},
                              {3, 7, -1, -1}, {4, 6, 8, -1}, {5, 7, -1, -1}};
    for (unsigned mask = 0; mask < 512; mask += 2) {
        if (mask & 256U) {
            continue;
        }
        SCOPED_TRACE(mask);
        std::vector<Occupancy> cells(9, Occupancy::free);
        for (int i = 0; i < 9; ++i) {
            if (mask & (1U << i)) {
                cells[i] = Occupancy::occupied;
            }
        }
        std::array<int, 9> distance;
        distance.fill(-1);
        distance[0] = 0;
        std::vector<int> queue{0};
        for (std::size_t i = 0; i < queue.size(); ++i) {
            for (const int neighbor : edges[queue[i]]) {
                if (neighbor >= 0 && distance[neighbor] == -1 &&
                    cells[neighbor] == Occupancy::free) {
                    distance[neighbor] = distance[queue[i]] + 1;
                    queue.push_back(neighbor);
                }
            }
        }
        const OccupancyGrid map{{3, 3, 0, 0, 1, 2}, {{0, 0}, {3, 3}}, 0, 0, cells};
        const auto plan = plan_grid_path(map, {0, 0}, {2, 2});
        if (distance[8] == -1) {
            EXPECT_EQ(plan.status, PlanStatus::unreachable);
            EXPECT_FALSE(plan.path);
        } else {
            ASSERT_TRUE(plan.path);
            EXPECT_DOUBLE_EQ(plan.path->cost_m, distance[8]);
            EXPECT_TRUE(validate_grid_path(map, *plan.path));
        }
    }
}

}  // namespace
}  // namespace robot
