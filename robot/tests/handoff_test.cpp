#include "robot/diagnostics.hpp"
#include "robot/scan_handoff.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <limits>
#include <mutex>

namespace robot {
namespace {

class MockScanConsumer final : public IAIScanConsumer {
public:
    explicit MockScanConsumer(bool stall = false) : stall_(stall) {}

    void consume(const InspectionScan& scan) override
    {
        {
            std::unique_lock<std::mutex> lock(mutex_);
            entered_ = true;
            entered_cv_.notify_one();
            release_cv_.wait(lock, [this] { return !stall_; });
        }
        if (scan.metadata.scan_id == throw_on_id) {
            throw std::runtime_error("scripted consumer failure");
        }
        records.push_back(scan);
        worker_id = std::this_thread::get_id();
    }

    bool wait_until_entered()
    {
        std::unique_lock<std::mutex> lock(mutex_);
        return entered_cv_.wait_for(lock, std::chrono::seconds(2), [this] { return entered_; });
    }

    void release()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stall_ = false;
        release_cv_.notify_one();
    }

    std::uint64_t throw_on_id{};
    std::vector<InspectionScan> records;
    std::thread::id worker_id;

private:
    std::mutex mutex_;
    std::condition_variable entered_cv_;
    std::condition_variable release_cv_;
    bool stall_;
    bool entered_{};
};

struct ReleaseConsumer {
    MockScanConsumer& consumer;
    ~ReleaseConsumer() { consumer.release(); }
};

PointCloud cloud()
{
    return {100, 7, Frame::lidar_sensor, {{1, 2, 3}}};
}

InspectionScanMetadata metadata(std::uint64_t scan_id = 3)
{
    return {2, scan_id, 4,
            {98, Frame::property_enu, {4, 5, 6}, {}, {0.25, 0, 0}, EstimateHealth::healthy},
            123456789};
}

TEST(ScanHandoff, PreservesProvenanceAndOwnsQueuedCopy)
{
    MockScanConsumer consumer{true};
    ScanHandoff handoff{consumer, 1, 5, 2};
    const ReleaseConsumer release{consumer};
    auto points = cloud();
    auto provenance = metadata();
    ASSERT_EQ(handoff.try_submit(points, provenance), ScanSubmitResult::queued);
    ASSERT_TRUE(consumer.wait_until_entered());
    points.points_m[0].x = 99;
    provenance.pose.position_m.z = 99;
    consumer.release();
    handoff.close();

    ASSERT_EQ(consumer.records.size(), 1U);
    EXPECT_NE(consumer.worker_id, std::this_thread::get_id());
    const auto& scan = consumer.records.front();
    EXPECT_EQ(scan.metadata.mission_id, 2U);
    EXPECT_EQ(scan.metadata.scan_id, 3U);
    EXPECT_EQ(scan.metadata.calibration_id, 4U);
    EXPECT_EQ(scan.metadata.capture_utc_ms, 123456789);
    EXPECT_EQ(scan.metadata.pose.sampled_at, 98U);
    EXPECT_EQ(scan.metadata.pose.frame, Frame::property_enu);
    EXPECT_DOUBLE_EQ(scan.metadata.pose.position_m.z, 6);
    EXPECT_DOUBLE_EQ(scan.metadata.pose.velocity_mps.x, 0.25);
    EXPECT_EQ(scan.cloud.captured_at, 100U);
    EXPECT_EQ(scan.cloud.frame, Frame::lidar_sensor);
    EXPECT_EQ(scan.cloud.sequence, 7U);
    ASSERT_EQ(scan.cloud.points_m.size(), 1U);
    EXPECT_DOUBLE_EQ(scan.cloud.points_m[0].x, 1);
}

TEST(ScanHandoff, StalledConsumerDropsNewestAndLeavesDiagnosticsUsable)
{
    MockScanConsumer consumer{true};
    ScanHandoff handoff{consumer, 2, 1, 2};
    DiagnosticBuffer diagnostics{1};
    const ReleaseConsumer release{consumer};
    ASSERT_EQ(handoff.try_submit(cloud(), metadata(1)), ScanSubmitResult::queued);
    ASSERT_TRUE(consumer.wait_until_entered());
    ASSERT_EQ(handoff.try_submit(cloud(), metadata(2)), ScanSubmitResult::queued);
    EXPECT_EQ(handoff.try_submit(cloud(), metadata(3)), ScanSubmitResult::full);
    EXPECT_TRUE(diagnostics.try_emit({101, 2, DiagnosticComponent::scan_handoff,
                                      DiagnosticSeverity::warning, 42}));
    ASSERT_TRUE(diagnostics.try_pop());
    EXPECT_EQ(handoff.stats().dropped_full, 1U);
    consumer.release();
    handoff.close();
    handoff.close();
    EXPECT_EQ(handoff.try_submit(cloud(), metadata(4)), ScanSubmitResult::closed);
    const auto stats = handoff.stats();
    EXPECT_EQ(stats.queued, 2U);
    EXPECT_EQ(stats.delivered, 2U);
    ASSERT_EQ(consumer.records.size(), 2U);
    EXPECT_EQ(consumer.records[0].metadata.scan_id, 1U);
    EXPECT_EQ(consumer.records[1].metadata.scan_id, 2U);
}

TEST(ScanHandoff, RejectsOversizeMalformedAndUnassociatedRecords)
{
    MockScanConsumer consumer;
    EXPECT_THROW((ScanHandoff{consumer, 0, 1, 0}), std::invalid_argument);
    EXPECT_THROW((ScanHandoff{consumer, 1, 0, 0}), std::invalid_argument);
    ScanHandoff handoff{consumer, 1, 1, 2};
    auto malformed = cloud();
    malformed.points_m.push_back({4, 5, 6});
    EXPECT_EQ(handoff.try_submit(malformed, metadata()), ScanSubmitResult::invalid);
    malformed = cloud();
    malformed.points_m[0].z = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(handoff.try_submit(malformed, metadata()), ScanSubmitResult::invalid);
    malformed = cloud();
    malformed.frame = Frame::body_flu;
    EXPECT_EQ(handoff.try_submit(malformed, metadata()), ScanSubmitResult::invalid);
    auto association = metadata();
    association.pose.sampled_at = 97;
    EXPECT_EQ(handoff.try_submit(cloud(), association), ScanSubmitResult::invalid);
    association = metadata();
    association.pose.health = EstimateHealth::degraded;
    EXPECT_EQ(handoff.try_submit(cloud(), association), ScanSubmitResult::invalid);
    handoff.close();
    EXPECT_EQ(handoff.stats().rejected_invalid, 5U);
    EXPECT_EQ(handoff.stats().queued, 0U);
    EXPECT_TRUE(consumer.records.empty());
}

TEST(ScanHandoff, DestructorDrainsAndConsumerFailureDoesNotStopWorker)
{
    MockScanConsumer consumer;
    consumer.throw_on_id = 1;
    {
        ScanHandoff handoff{consumer, 2, 1, 2};
        ASSERT_EQ(handoff.try_submit(cloud(), metadata(1)), ScanSubmitResult::queued);
        ASSERT_EQ(handoff.try_submit(cloud(), metadata(2)), ScanSubmitResult::queued);
    }
    ASSERT_EQ(consumer.records.size(), 1U);
    EXPECT_EQ(consumer.records[0].metadata.scan_id, 2U);
}

TEST(ScanHandoff, ReusedSlotsReplacePointsAndOptionalMetadata)
{
    MockScanConsumer consumer;
    ScanHandoff handoff{consumer, 1, 2, 2};
    for (std::uint64_t id = 1; id <= 6; ++id) {
        auto input = cloud();
        auto provenance = metadata(id);
        if (id <= 2) {
            input.points_m.push_back({4, 5, 6});
        } else {
            provenance.capture_utc_ms.reset();
        }
        input.points_m.front().x = static_cast<double>(id);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        auto result = handoff.try_submit(input, provenance);
        while (result == ScanSubmitResult::full && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::yield();
            result = handoff.try_submit(input, provenance);
        }
        ASSERT_EQ(result, ScanSubmitResult::queued);
    }
    handoff.close();
    ASSERT_EQ(consumer.records.size(), 6U);
    for (std::size_t i = 0; i < consumer.records.size(); ++i) {
        const auto& record = consumer.records[i];
        EXPECT_EQ(record.metadata.scan_id, i + 1);
        EXPECT_EQ(record.metadata.capture_utc_ms.has_value(), i < 2);
        ASSERT_EQ(record.cloud.points_m.size(), i < 2 ? 2U : 1U);
        EXPECT_DOUBLE_EQ(record.cloud.points_m.front().x, static_cast<double>(i + 1));
    }
}

TEST(ScanHandoff, CountsConsumerErrorsSeparatelyFromDelivery)
{
    MockScanConsumer consumer;
    consumer.throw_on_id = 3;
    ScanHandoff handoff{consumer, 1, 1, 2};
    ASSERT_EQ(handoff.try_submit(cloud(), metadata()), ScanSubmitResult::queued);
    handoff.close();
    EXPECT_EQ(handoff.stats().consumer_errors, 1U);
    EXPECT_EQ(handoff.stats().delivered, 0U);
}

TEST(DiagnosticBuffer, DropsNewestAndPreservesStructuredEventsAcrossWrap)
{
    DiagnosticBuffer buffer{2};
    IDiagnosticSink& sink = buffer;
    EXPECT_FALSE(buffer.try_pop());
    EXPECT_TRUE(sink.try_emit({10, 80, DiagnosticComponent::motion, DiagnosticSeverity::fault, 7}));
    EXPECT_TRUE(sink.try_emit({11, 80, DiagnosticComponent::lidar, DiagnosticSeverity::warning, 8}));
    EXPECT_FALSE(sink.try_emit({12, 80, DiagnosticComponent::mission, DiagnosticSeverity::info, 9}));
    const auto first = buffer.try_pop();
    ASSERT_TRUE(first);
    EXPECT_EQ(first->timestamp, 10U);
    EXPECT_EQ(first->mission_id, 80U);
    EXPECT_EQ(first->component, DiagnosticComponent::motion);
    EXPECT_EQ(first->severity, DiagnosticSeverity::fault);
    EXPECT_EQ(first->reason, 7U);
    EXPECT_TRUE(sink.try_emit({13, 80, DiagnosticComponent::mission, DiagnosticSeverity::info, 10}));
    const auto second = buffer.try_pop();
    const auto third = buffer.try_pop();
    ASSERT_TRUE(second && third);
    EXPECT_EQ(second->reason, 8U);
    EXPECT_EQ(third->reason, 10U);
    EXPECT_FALSE(buffer.try_pop());
    EXPECT_EQ(buffer.dropped(), 1U);
}

TEST(DiagnosticBuffer, ConcurrentProducerAndConsumerPreserveOrderAcrossManyWraps)
{
    DiagnosticBuffer buffer{7};
    constexpr std::uint32_t count = 10000;
    std::thread producer([&] {
        for (std::uint32_t i = 0; i < count; ++i) {
            while (!buffer.try_emit({i, 1, DiagnosticComponent::mission,
                                     DiagnosticSeverity::info, i})) {
                std::this_thread::yield();
            }
        }
    });
    for (std::uint32_t i = 0; i < count;) {
        const auto event = buffer.try_pop();
        if (event) {
            EXPECT_EQ(event->reason, i);
            EXPECT_EQ(event->timestamp, i);
            ++i;
        } else {
            std::this_thread::yield();
        }
    }
    producer.join();
    EXPECT_FALSE(buffer.try_pop());
}

}  // namespace
}  // namespace robot
