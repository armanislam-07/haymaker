#ifndef ROBOT_TRAJECTORY_HPP
#define ROBOT_TRAJECTORY_HPP

#include "robot/grid_planner.hpp"

namespace robot {

struct TrajectoryLimits {
    double max_speed_mps;
    double max_acceleration_mps2;
    double max_jerk_mps3;
    double min_altitude_m;
    double max_altitude_m;
    double yaw_rad;
};

struct TrajectorySample {
    Vector3 position_m;
    Vector3 velocity_mps;
    Vector3 acceleration_mps2;
    Vector3 jerk_mps3;
    double yaw_rad;
};

class Trajectory {
public:
    static std::optional<Trajectory> generate(const OccupancyGrid& map, const GridPath& path,
                                              TrajectoryLimits limits);
    // Seconds relative to trajectory start. Samples outside its duration hold an endpoint.
    std::optional<TrajectorySample> sample(double seconds) const noexcept;
    double duration_s() const noexcept;
    double tracking_radius_m() const noexcept { return tracking_radius_; }
    bool altitude_allowed(double altitude) const noexcept
    {
        return altitude >= min_altitude_ && altitude <= max_altitude_;
    }
    std::uint64_t map_revision() const noexcept { return revision_; }

private:
    struct Segment {
        Vector3 start;
        Vector3 delta;
        double begin;
        double end;
    };
    Trajectory() = default;
    std::vector<Segment> segments_;
    Vector3 first_;
    Vector3 last_;
    double yaw_{};
    double min_altitude_{};
    double max_altitude_{};
    double tracking_radius_{};
    std::uint64_t revision_{};
};

}  // namespace robot

#endif
