#ifndef ROBOT_MOTION_MATH_HPP
#define ROBOT_MOTION_MATH_HPP

#include "robot/vehicle_interfaces.hpp"

#include <cmath>

namespace robot::motion_math {

inline bool positive(double value) noexcept { return std::isfinite(value) && value > 0; }

inline bool finite(Vector3 v) noexcept
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline double norm(Vector3 v) noexcept { return std::hypot(v.x, v.y, v.z); }
inline Vector3 add(Vector3 a, Vector3 b) noexcept { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vector3 subtract(Vector3 a, Vector3 b) noexcept { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vector3 scale(Vector3 v, double k) noexcept { return {v.x * k, v.y * k, v.z * k}; }

}  // namespace robot::motion_math

#endif
