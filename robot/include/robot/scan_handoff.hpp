#ifndef ROBOT_SCAN_HANDOFF_HPP
#define ROBOT_SCAN_HANDOFF_HPP

#include "robot/detail/spsc_queue.hpp"
#include "robot/vehicle_interfaces.hpp"

#include <thread>

namespace robot {

struct InspectionScanMetadata {
    std::uint64_t mission_id{};
    std::uint64_t scan_id{};
    std::uint64_t calibration_id{};
    PoseEstimate pose;
    std::optional<std::int64_t> capture_utc_ms;
};

struct InspectionScan {
    InspectionScanMetadata metadata;
    PointCloud cloud;
};

class IAIScanConsumer {
public:
    virtual ~IAIScanConsumer() = default;
    // The record is borrowed and immutable for the duration of the callback.
    // Do not retain references or pointers to its storage.
    virtual void consume(const InspectionScan& scan) = 0;
};

enum class ScanSubmitResult { queued, full, invalid, closed };

struct ScanHandoffStats {
    std::uint64_t queued;
    std::uint64_t dropped_full;
    std::uint64_t rejected_invalid;
    std::uint64_t delivered;
    std::uint64_t consumer_errors;
};

class ScanHandoff {
public:
    ScanHandoff(IAIScanConsumer& consumer, std::size_t capacity, std::size_t max_points,
                Milliseconds max_pose_skew);
    ~ScanHandoff();

    // Single acquisition producer. Copies into preallocated storage on success.
    ScanSubmitResult try_submit(const PointCloud& cloud,
                                const InspectionScanMetadata& metadata) noexcept;
    ScanHandoffStats stats() const noexcept;

    // The lifecycle owner calls this after the producer stops. Drains and joins.
    // Consumer callbacks must return and cannot call close().
    void close();

private:
    bool valid(const PointCloud& cloud, const InspectionScanMetadata& metadata) const noexcept;
    void run() noexcept;

    IAIScanConsumer& consumer_;
    std::size_t max_points_;
    Milliseconds max_pose_skew_;
    detail::SpscQueue<InspectionScan> queue_;
    std::atomic<bool> closed_{false};
    std::atomic<std::uint64_t> queued_{0};
    std::atomic<std::uint64_t> dropped_full_{0};
    std::atomic<std::uint64_t> rejected_invalid_{0};
    std::atomic<std::uint64_t> delivered_{0};
    std::atomic<std::uint64_t> consumer_errors_{0};
    std::thread worker_;
};

}  // namespace robot

#endif
