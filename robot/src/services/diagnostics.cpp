#include "robot/diagnostics.hpp"

namespace robot {

static_assert(std::atomic<std::uint64_t>::is_always_lock_free, "counters must be lock-free");

bool DiagnosticBuffer::try_emit(DiagnosticEvent event) noexcept
{
    if (queue_.try_write([event](DiagnosticEvent& slot) { slot = event; })) {
        return true;
    }
    dropped_.fetch_add(1, std::memory_order_relaxed);
    return false;
}

std::optional<DiagnosticEvent> DiagnosticBuffer::try_pop() noexcept
{
    std::optional<DiagnosticEvent> event;
    queue_.try_read([&event](const DiagnosticEvent& slot) { event = slot; });
    return event;
}

}  // namespace robot
