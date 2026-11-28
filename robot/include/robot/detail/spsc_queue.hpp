#ifndef ROBOT_DETAIL_SPSC_QUEUE_HPP
#define ROBOT_DETAIL_SPSC_QUEUE_HPP

#include <atomic>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace robot::detail {

// One producer and one consumer. A slot stays owned by the consumer until its callback returns.
template <typename Value>
class SpscQueue {
public:
    explicit SpscQueue(std::size_t capacity) : slots_(storage_size(capacity)) {}

    template <typename Initialize>
    void initialize(Initialize initialize_slot)
    {
        for (auto& slot : slots_) {
            initialize_slot(slot);
        }
    }

    template <typename Write>
    bool try_write(Write write) noexcept
    {
        const auto tail = tail_.load(std::memory_order_relaxed);
        const auto next = advance(tail);
        if (next == head_.load(std::memory_order_acquire)) {
            return false;
        }
        write(slots_[tail]);
        tail_.store(next, std::memory_order_release);
        return true;
    }

    template <typename Read>
    bool try_read(Read read) noexcept
    {
        const auto head = head_.load(std::memory_order_relaxed);
        if (head == tail_.load(std::memory_order_acquire)) {
            return false;
        }
        read(static_cast<const Value&>(slots_[head]));
        head_.store(advance(head), std::memory_order_release);
        return true;
    }

private:
    static std::size_t storage_size(std::size_t capacity)
    {
        if (capacity == 0 || capacity == std::numeric_limits<std::size_t>::max()) {
            throw std::invalid_argument("invalid queue capacity");
        }
        return capacity + 1;
    }

    std::size_t advance(std::size_t index) const noexcept
    {
        ++index;
        return index == slots_.size() ? 0 : index;
    }

    static_assert(std::atomic<std::size_t>::is_always_lock_free, "queue requires lock-free indices");
    std::vector<Value> slots_;
    std::atomic<std::size_t> head_{0};
    std::atomic<std::size_t> tail_{0};
};

}  // namespace robot::detail

#endif
