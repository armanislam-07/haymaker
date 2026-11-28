#ifndef ROBOT_DIAGNOSTICS_HPP
#define ROBOT_DIAGNOSTICS_HPP

#include "robot/detail/spsc_queue.hpp"
#include "robot/vehicle_interfaces.hpp"

namespace robot {

enum class DiagnosticComponent { mission, motion, lidar, scan_handoff };
enum class DiagnosticSeverity { info, warning, fault };

struct DiagnosticEvent {
    Milliseconds timestamp{};
    std::uint64_t mission_id{};
    DiagnosticComponent component{};
    DiagnosticSeverity severity{};
    std::uint32_t reason{}; // Component-specific event code.
};

class IDiagnosticSink {
public:
    virtual ~IDiagnosticSink() = default;
    virtual bool try_emit(DiagnosticEvent event) noexcept = 0;
};

class DiagnosticBuffer final : public IDiagnosticSink {
public:
    explicit DiagnosticBuffer(std::size_t capacity) : queue_(capacity) {}

    bool try_emit(DiagnosticEvent event) noexcept override;
    std::optional<DiagnosticEvent> try_pop() noexcept;
    std::uint64_t dropped() const noexcept { return dropped_.load(std::memory_order_relaxed); }

private:
    detail::SpscQueue<DiagnosticEvent> queue_;
    std::atomic<std::uint64_t> dropped_{0};
};

}  // namespace robot

#endif
