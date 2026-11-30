#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace wire {

// Lock-free Single-Producer Single-Consumer (SPSC) static ring buffer.
// Producer calls push() exclusively (e.g., UART RX ISR); consumer calls pop().
template <typename T, size_t Capacity>
class RingBuffer {
    static_assert(Capacity >= 2u, "RingBuffer capacity must be at least 2");
    static_assert((Capacity & (Capacity - 1u)) == 0u,
                  "RingBuffer capacity must be a power of two");
    static_assert(Capacity <= (size_t{1} << 30),
                  "RingBuffer capacity exceeds 32-bit index headroom");

public:
    static constexpr size_t CAPACITY = Capacity;

    constexpr RingBuffer() noexcept = default;

    bool push(const T& item) noexcept {
        const uint32_t head = head_.load(std::memory_order_relaxed);
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        if (static_cast<uint32_t>(head - tail) >= static_cast<uint32_t>(Capacity)) {
            const uint32_t ovf = overflow_count_.load(std::memory_order_relaxed);
            overflow_count_.store(ovf + 1u, std::memory_order_release);
            return false;
        }
        buffer_[static_cast<size_t>(head) & MASK] = item;
        head_.store(head + 1u, std::memory_order_release);
        return true;
    }

    bool pop(T& out) noexcept {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        if (head == tail) {
            return false;
        }
        out = buffer_[static_cast<size_t>(tail) & MASK];
        tail_.store(tail + 1u, std::memory_order_release);
        return true;
    }

    size_t size() const noexcept {
        const uint32_t head = head_.load(std::memory_order_acquire);
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        return static_cast<size_t>(static_cast<uint32_t>(head - tail));
    }

    size_t occupancy_percent() const noexcept {
        return (size() * 100u) / Capacity;
    }

    bool empty() const noexcept { return size() == 0u; }
    bool full() const noexcept { return size() >= Capacity; }

    uint32_t overflow_count() const noexcept {
        return overflow_count_.load(std::memory_order_acquire);
    }

    void reset() noexcept {
        head_.store(0u, std::memory_order_relaxed);
        tail_.store(0u, std::memory_order_relaxed);
        overflow_count_.store(0u, std::memory_order_relaxed);
    }

private:
    static constexpr size_t MASK = Capacity - 1u;

    std::array<T, Capacity> buffer_{};
    std::atomic<uint32_t> head_{0u};
    std::atomic<uint32_t> tail_{0u};
    std::atomic<uint32_t> overflow_count_{0u};
};

} // namespace wire
