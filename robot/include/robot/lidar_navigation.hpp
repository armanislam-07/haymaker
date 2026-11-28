#ifndef ROBOT_LIDAR_NAVIGATION_HPP
#define ROBOT_LIDAR_NAVIGATION_HPP

#include "robot/motion_controller.hpp"

#include <memory>

namespace robot {

struct LidarMappingConfig {
    Quaternion sensor_to_body;
    Vector3 sensor_origin_body_m;
    double min_range_m;
    double max_range_m;
    double altitude_half_band_m;
    double hit_margin_m;
    Milliseconds max_scan_age;
    Milliseconds max_pose_skew;
    std::size_t max_points;
};

enum class LidarHealth { awaiting_scan, healthy, stale, disconnected, invalid_scan, invalid_pose,
                         revision_exhausted };

class LidarNavigation {
public:
    LidarNavigation(const IClock& clock, const ILocalization& localization, ILidarSource& source,
                    GridGeometry geometry, GridFence fence, double clearance_m,
                    std::uint64_t initial_revision, std::vector<Occupancy> prior,
                    LidarMappingConfig config);

    LidarHealth poll();
    LidarHealth health() const noexcept;
    // Borrowed snapshot, valid until the next occupancy-changing poll.
    const OccupancyGrid* fresh_map() const noexcept;
    std::optional<PlanResult> replan(GridCell start, GridCell goal) const;
    MotionStatus tick(MotionController& controller) const noexcept;

private:
    const IClock& clock_;
    const ILocalization& localization_;
    ILidarSource& source_;
    GridGeometry geometry_;
    GridFence fence_;
    double clearance_m_;
    LidarMappingConfig config_;
    std::vector<Occupancy> occupancy_;
    std::unique_ptr<OccupancyGrid> map_;
    std::optional<Milliseconds> captured_at_;
    std::uint64_t scan_sequence_{};
    LidarHealth health_{LidarHealth::awaiting_scan};
};

}  // namespace robot

#endif
