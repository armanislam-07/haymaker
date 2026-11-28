#ifndef ROBOT_VEHICLE_INTERFACES_HPP
#define ROBOT_VEHICLE_INTERFACES_HPP

#include <cstdint>
#include <optional>
#include <vector>

namespace robot {

using Milliseconds = std::uint64_t;

struct Vector3 {
    double x{};
    double y{};
    double z{};
};

struct Quaternion {
    double w{1.0};
    double x{};
    double y{};
    double z{};
};

enum class Frame { property_enu, body_flu, lidar_sensor };

class IClock {
public:
    virtual ~IClock() = default;
    virtual Milliseconds now() const noexcept = 0;
};

enum class FlightMode { standby, offboard, manual, failsafe };
enum class CommandResult { accepted, rejected, disconnected, timed_out };

struct FlightStatus {
    Milliseconds sampled_at{};
    FlightMode mode{FlightMode::standby};
    bool connected{};
    bool landed{};
    std::optional<double> battery_fraction;
};

struct VelocitySetpoint {
    Vector3 velocity_enu_mps;
    double yaw_enu_rad{};
    std::uint64_t sequence{};
    Milliseconds expires_at{};
};

class IFlightControl {
public:
    virtual ~IFlightControl() = default;
    // Implementations expose a snapshot and return without waiting on transport I/O.
    virtual FlightStatus status() const noexcept = 0;
    // Submit returns the immediate disposition. Acceptance is not execution.
    virtual CommandResult submit(const VelocitySetpoint& setpoint) noexcept = 0;
};

enum class EstimateHealth { healthy, degraded, invalid };

struct PoseEstimate {
    Milliseconds sampled_at{};
    Frame frame{Frame::property_enu};
    Vector3 position_m;
    Quaternion body_to_property;
    Vector3 velocity_mps;
    EstimateHealth health{EstimateHealth::invalid};
};

class ILocalization {
public:
    virtual ~ILocalization() = default;
    virtual std::optional<PoseEstimate> latest_pose() const noexcept = 0;
};

struct PointCloud {
    Milliseconds captured_at{};
    std::uint64_t sequence{};
    Frame frame{Frame::lidar_sensor};
    std::vector<Vector3> points_m;
};

enum class ScanStatus { available, no_data, disconnected, invalid };

class ILidarSource {
public:
    virtual ~ILidarSource() = default;
    // Only available transfers a new cloud into output.
    virtual ScanStatus poll(PointCloud& output) = 0;
};

}  // namespace robot

#endif
