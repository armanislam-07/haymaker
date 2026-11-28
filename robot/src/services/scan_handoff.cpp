#include "robot/scan_handoff.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace robot {
namespace {

static_assert(std::atomic<std::uint64_t>::is_always_lock_free, "counters must be lock-free");
static_assert(std::atomic<bool>::is_always_lock_free, "close flag must be lock-free");

bool finite(Vector3 value) noexcept
{
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

}  // namespace

ScanHandoff::ScanHandoff(IAIScanConsumer& consumer, std::size_t capacity, std::size_t max_points,
                         Milliseconds max_pose_skew)
    : consumer_(consumer), max_points_(max_points), max_pose_skew_(max_pose_skew), queue_(capacity)
{
    if (max_points == 0) {
        throw std::invalid_argument("scan handoff requires a positive point limit");
    }
    queue_.initialize([max_points](InspectionScan& scan) {
        scan.cloud.points_m.reserve(max_points);
    });
    worker_ = std::thread(&ScanHandoff::run, this);
}

ScanHandoff::~ScanHandoff()
{
    close();
}

bool ScanHandoff::valid(const PointCloud& cloud, const InspectionScanMetadata& metadata) const noexcept
{
    const auto& pose = metadata.pose;
    const auto& q = pose.body_to_property;
    const auto skew = std::max(pose.sampled_at, cloud.captured_at) -
                      std::min(pose.sampled_at, cloud.captured_at);
    const auto orientation_norm = std::hypot(std::hypot(q.w, q.x), std::hypot(q.y, q.z));
    return metadata.mission_id != 0 && metadata.scan_id != 0 && metadata.calibration_id != 0 &&
           cloud.sequence != 0 && cloud.frame == Frame::lidar_sensor &&
           !cloud.points_m.empty() && cloud.points_m.size() <= max_points_ &&
           pose.frame == Frame::property_enu && pose.health == EstimateHealth::healthy &&
           skew <= max_pose_skew_ && finite(pose.position_m) && finite(pose.velocity_mps) &&
           std::isfinite(orientation_norm) && std::abs(orientation_norm - 1) <= 1e-6 &&
           std::all_of(cloud.points_m.begin(), cloud.points_m.end(), finite);
}

ScanSubmitResult ScanHandoff::try_submit(const PointCloud& cloud,
                                        const InspectionScanMetadata& metadata) noexcept
{
    if (closed_.load(std::memory_order_acquire)) {
        return ScanSubmitResult::closed;
    }
    if (!valid(cloud, metadata)) {
        rejected_invalid_.fetch_add(1, std::memory_order_relaxed);
        return ScanSubmitResult::invalid;
    }
    if (!queue_.try_write([&](InspectionScan& scan) {
            scan.metadata = metadata;
            scan.cloud.captured_at = cloud.captured_at;
            scan.cloud.sequence = cloud.sequence;
            scan.cloud.frame = cloud.frame;
            scan.cloud.points_m.resize(cloud.points_m.size());
            std::copy(cloud.points_m.begin(), cloud.points_m.end(), scan.cloud.points_m.begin());
        })) {
        dropped_full_.fetch_add(1, std::memory_order_relaxed);
        return ScanSubmitResult::full;
    }
    queued_.fetch_add(1, std::memory_order_relaxed);
    return ScanSubmitResult::queued;
}

ScanHandoffStats ScanHandoff::stats() const noexcept
{
    return {queued_.load(std::memory_order_relaxed), dropped_full_.load(std::memory_order_relaxed),
            rejected_invalid_.load(std::memory_order_relaxed),
            delivered_.load(std::memory_order_relaxed), consumer_errors_.load(std::memory_order_relaxed)};
}

void ScanHandoff::close()
{
    closed_.store(true, std::memory_order_release);
    if (worker_.joinable()) {
        worker_.join();
    }
}

void ScanHandoff::run() noexcept
{
    for (;;) {
        // Observe closure before checking the queue. The producer has stopped at that point.
        const bool closing = closed_.load(std::memory_order_acquire);
        if (queue_.try_read([this](const InspectionScan& scan) {
                try {
                    consumer_.consume(scan);
                    delivered_.fetch_add(1, std::memory_order_relaxed);
                } catch (...) {
                    consumer_errors_.fetch_add(1, std::memory_order_relaxed);
                }
            })) {
            continue;
        }
        if (closing) {
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

}  // namespace robot
