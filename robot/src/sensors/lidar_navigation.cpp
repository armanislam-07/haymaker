#include "robot/lidar_navigation.hpp"

#include "../core/motion_math.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace robot {
using namespace motion_math;

namespace {

std::optional<Quaternion> unit(Quaternion q) noexcept
{
    const double length = std::hypot(std::hypot(q.w, q.x), std::hypot(q.y, q.z));
    if (!std::isfinite(length) || std::abs(length - 1) > 1e-6) {
        return std::nullopt;
    }
    return Quaternion{q.w / length, q.x / length, q.y / length, q.z / length};
}

Vector3 cross(Vector3 a, Vector3 b) noexcept
{
    return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}

Vector3 rotate(Quaternion q, Vector3 v) noexcept
{
    const Vector3 axis{q.x, q.y, q.z};
    const auto twice_cross = scale(cross(axis, v), 2);
    return add(v, add(scale(twice_cross, q.w), cross(axis, twice_cross)));
}

struct CellInterval {
    int first;
    int last;
};

std::optional<CellInterval> hit_cells(double point, double origin, double resolution,
                                      double margin, int size) noexcept
{
    const double lower = ((point - origin) - margin) / resolution;
    const double upper = ((point - origin) + margin) / resolution;
    if (upper < 0 || lower > size) {
        return std::nullopt;
    }
    const double low_cell = std::ceil(lower) - 1;
    return CellInterval{static_cast<int>(std::clamp(low_cell, 0.0, size - 1.0)),
                        static_cast<int>(std::clamp(std::floor(upper), 0.0, size - 1.0))};
}

}  // namespace

LidarNavigation::LidarNavigation(const IClock& clock, const ILocalization& localization,
                                 ILidarSource& source, GridGeometry geometry, GridFence fence,
                                 double clearance_m, std::uint64_t initial_revision,
                                 std::vector<Occupancy> prior, LidarMappingConfig config)
    : clock_(clock), localization_(localization), source_(source), geometry_(geometry), fence_(fence),
      clearance_m_(clearance_m), config_(config), occupancy_(std::move(prior))
{
    const auto rotation = unit(config.sensor_to_body);
    if (!rotation || !finite(config.sensor_origin_body_m) ||
        !std::isfinite(config.min_range_m) || config.min_range_m < 0 ||
        !positive(config.max_range_m) || config.max_range_m <= config.min_range_m ||
        !positive(config.altitude_half_band_m) || !std::isfinite(config.hit_margin_m) ||
        config.hit_margin_m < 0 || config.hit_margin_m > geometry.resolution_m ||
        config.max_points == 0) {
        throw std::invalid_argument("invalid LiDAR mapping configuration");
    }
    config_.sensor_to_body = *rotation;
    map_ = std::make_unique<OccupancyGrid>(geometry_, fence_, clearance_m_,
                                           initial_revision, occupancy_);
}

LidarHealth LidarNavigation::poll()
{
    if (health_ == LidarHealth::revision_exhausted) {
        return health_;
    }
    PointCloud cloud;
    ScanStatus status;
    try {
        status = source_.poll(cloud);
    } catch (...) {
        return health_ = LidarHealth::invalid_scan;
    }
    switch (status) {
    case ScanStatus::no_data:
        return health();
    case ScanStatus::disconnected:
        return health_ = LidarHealth::disconnected;
    case ScanStatus::invalid:
    default:
        return health_ = LidarHealth::invalid_scan;
    case ScanStatus::available:
        break;
    }

    // Until an entire scan is accepted, even an exception leaves this pipeline inhibited.
    health_ = LidarHealth::invalid_scan;
    const auto now = clock_.now();
    if (cloud.frame != Frame::lidar_sensor || cloud.sequence == 0 ||
        cloud.sequence <= scan_sequence_ || cloud.points_m.empty() ||
        cloud.points_m.size() > config_.max_points || cloud.captured_at > now ||
        (captured_at_ && cloud.captured_at <= *captured_at_)) {
        return health_;
    }
    if (now - cloud.captured_at > config_.max_scan_age) {
        return health_ = LidarHealth::stale;
    }

    const auto pose = localization_.latest_pose();
    if (!pose || pose->frame != Frame::property_enu || pose->health != EstimateHealth::healthy ||
        pose->sampled_at > now || !finite(pose->position_m)) {
        return health_ = LidarHealth::invalid_pose;
    }
    const auto skew = std::max(pose->sampled_at, cloud.captured_at) -
                      std::min(pose->sampled_at, cloud.captured_at);
    const auto orientation = unit(pose->body_to_property);
    if (!orientation || skew > config_.max_pose_skew) {
        return health_ = LidarHealth::invalid_pose;
    }

    auto updated = occupancy_;
    bool changed = false;
    for (const auto point : cloud.points_m) {
        const double range = norm(point);
        if (!finite(point) || !std::isfinite(range) ||
            range < config_.min_range_m || range > config_.max_range_m || range == 0) {
            return health_;
        }
        const auto body = add(rotate(config_.sensor_to_body, point), config_.sensor_origin_body_m);
        const auto world = add(rotate(*orientation, body), pose->position_m);
        if (!finite(world)) {
            return health_;
        }
        if (std::abs(world.z - geometry_.altitude_m) > config_.altitude_half_band_m) {
            continue;
        }
        const auto columns = hit_cells(world.x, geometry_.west_m, geometry_.resolution_m,
                                       config_.hit_margin_m, geometry_.columns);
        const auto rows = hit_cells(world.y, geometry_.south_m, geometry_.resolution_m,
                                    config_.hit_margin_m, geometry_.rows);
        if (!columns || !rows) {
            continue;
        }
        for (int y = rows->first; y <= rows->last; ++y) {
            for (int x = columns->first; x <= columns->last; ++x) {
                auto& cell = updated[static_cast<std::size_t>(y * geometry_.columns + x)];
                changed |= cell != Occupancy::occupied;
                cell = Occupancy::occupied;
            }
        }
    }
    if (changed) {
        if (map_->revision() == std::numeric_limits<std::uint64_t>::max()) {
            return health_ = LidarHealth::revision_exhausted;
        }
        auto next = std::make_unique<OccupancyGrid>(geometry_, fence_, clearance_m_,
                                                    map_->revision() + 1, updated);
        map_ = std::move(next);
        occupancy_ = std::move(updated);
    }
    scan_sequence_ = cloud.sequence;
    captured_at_ = cloud.captured_at;
    return health_ = LidarHealth::healthy;
}

LidarHealth LidarNavigation::health() const noexcept
{
    if (health_ == LidarHealth::healthy) {
        const auto now = clock_.now();
        if (now < *captured_at_ || now - *captured_at_ > config_.max_scan_age) {
            return LidarHealth::stale;
        }
    }
    return health_;
}

const OccupancyGrid* LidarNavigation::fresh_map() const noexcept
{
    return health() == LidarHealth::healthy ? map_.get() : nullptr;
}

std::optional<PlanResult> LidarNavigation::replan(GridCell start, GridCell goal) const
{
    const auto* map = fresh_map();
    return map ? std::optional<PlanResult>{plan_grid_path(*map, start, goal)} : std::nullopt;
}

MotionStatus LidarNavigation::tick(MotionController& controller) const noexcept
{
    const auto* map = fresh_map();
    return map ? controller.tick(map->revision()) : controller.inhibit();
}

}  // namespace robot
