#pragma once
#include <array>
#include <atomic>
#include <cstddef>

namespace bm {

// Lock-free queue for exactly one producer thread and one consumer thread.
// head_ and tail_ count forever; unsigned wrap-around keeps head_ - tail_ correct.
template <typename T, std::size_t N>
class SpscRing {
    static_assert(N > 1 && (N & (N - 1)) == 0, "N must be a power of two");

public:
    bool push(const T& item) {  // producer only
        const std::size_t head = head_.load(std::memory_order_relaxed);
        // acquire: the consumer has finished reading the slot we are about to reuse
        if (head - tail_.load(std::memory_order_acquire) == N) return false;
        slots_[head % N] = item;
        head_.store(head + 1, std::memory_order_release);  // publish the slot
        return true;
    }

    bool pop(T& item) {  // consumer only
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        if (head_.load(std::memory_order_acquire) == tail) return false;
        item = slots_[tail % N];
        tail_.store(tail + 1, std::memory_order_release);  // hand the slot back
        return true;
    }

private:
    std::array<T, N> slots_{};
    // Separate cache lines, so the two sides do not slow each other down.
    alignas(128) std::atomic<std::size_t> head_{0};
    alignas(128) std::atomic<std::size_t> tail_{0};
};

}  // namespace bm
