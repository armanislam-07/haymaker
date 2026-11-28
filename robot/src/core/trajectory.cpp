#include "robot/trajectory.hpp"

#include "motion_math.hpp"

#include <algorithm>
#include <limits>

namespace robot {
using namespace motion_math;

std::optional<Trajectory> Trajectory::generate(const OccupancyGrid& map, const GridPath& path,
                                               TrajectoryLimits limits)
{
    if (!validate_grid_path(map, path) || !positive(limits.max_speed_mps) ||
        !positive(limits.max_acceleration_mps2) || !positive(limits.max_jerk_mps3) ||
        !std::isfinite(limits.min_altitude_m) || !std::isfinite(limits.max_altitude_m) ||
        limits.min_altitude_m > limits.max_altitude_m || !std::isfinite(limits.yaw_rad)) {
        return std::nullopt;
    }
    Trajectory trajectory;
    trajectory.first_ = *map.center(path.cells.front());
    trajectory.last_ = *map.center(path.cells.back());
    trajectory.yaw_ = std::remainder(limits.yaw_rad, 6.28318530717958647692);
    trajectory.min_altitude_ = limits.min_altitude_m;
    trajectory.max_altitude_ = limits.max_altitude_m;
    trajectory.revision_ = map.revision();
    // Account for floating-point rounding of exported ENU centers.
    trajectory.tracking_radius_ = map.resolution_m() * 0.25;
    if (!positive(trajectory.tracking_radius_) || trajectory.first_.z < limits.min_altitude_m ||
        trajectory.first_.z > limits.max_altitude_m) {
        return std::nullopt;
    }
    double begin = 0;
    auto start = trajectory.first_;
    for (std::size_t i = 1; i < path.cells.size(); ++i) {
        const auto next = *map.center(path.cells[i]);
        const auto delta = subtract(next, start);
        const double length = norm(delta);
        // Extrema of the first three derivatives of the unit quintic.
        const double seconds = std::max({
            (length / limits.max_speed_mps) * 1.875,
            std::sqrt(length / limits.max_acceleration_mps2) * std::sqrt(10.0 / std::sqrt(3.0)),
            std::cbrt(length / limits.max_jerk_mps3) * std::cbrt(60.0)});
        const double end = std::nextafter(begin + seconds, std::numeric_limits<double>::infinity());
        if (!positive(length) || !positive(seconds) || !std::isfinite(end) ||
            end - begin < seconds || !std::isfinite(60.0 / seconds / seconds / seconds)) {
            return std::nullopt;
        }
        trajectory.segments_.push_back({start, delta, begin, end});
        begin = end;
        start = next;
    }
    return trajectory;
}

double Trajectory::duration_s() const noexcept
{
    return segments_.empty() ? 0 : segments_.back().end;
}

std::optional<TrajectorySample> Trajectory::sample(double seconds) const noexcept
{
    if (!std::isfinite(seconds)) {
        return std::nullopt;
    }
    if (seconds < 0 || segments_.empty()) {
        return TrajectorySample{first_, {}, {}, {}, yaw_};
    }
    if (seconds >= duration_s()) {
        return TrajectorySample{last_, {}, {}, {}, yaw_};
    }
    const auto segment = std::upper_bound(segments_.begin(), segments_.end(), seconds,
        [](double time, const Segment& value) { return time < value.end; });
    const double duration = segment->end - segment->begin;
    const double s = (seconds - segment->begin) / duration;
    const double shape = std::clamp(s*s*s * (10 + s * (-15 + 6*s)), 0.0, 1.0);
    const double velocity = 30*s*s*(1-s)*(1-s) / duration;
    const double acceleration = 60*s*(1-s)*(1-2*s) / duration / duration;
    const double jerk = (60 + s*(-360 + 360*s)) / duration / duration / duration;
    const TrajectorySample result{add(segment->start, scale(segment->delta, shape)),
                            scale(segment->delta, velocity),
                            scale(segment->delta, acceleration),
                            scale(segment->delta, jerk), yaw_};
    if (!finite(result.position_m) || !finite(result.velocity_mps) ||
        !finite(result.acceleration_mps2) || !finite(result.jerk_mps3)) {
        return std::nullopt;
    }
    return result;
}

}  // namespace robot
