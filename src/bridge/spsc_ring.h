// Lock-free single-producer / single-consumer byte ring (cross-core safe).
// Only plain loads/stores with acquire/release ordering (no RMW atomics).
#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>

#include "htb_attr.h"

namespace htb {

template <size_t N>
class SpscRing {
    static_assert((N & (N - 1)) == 0, "N must be a power of two");

   public:
    // Producer side.
    HTB_IRAM size_t freeSpace() const {
        return N - (head_.load(std::memory_order_relaxed) - tail_.load(std::memory_order_acquire));
    }
    HTB_IRAM bool push(uint8_t b) {
        uint32_t h = head_.load(std::memory_order_relaxed);
        if (h - tail_.load(std::memory_order_acquire) >= N) return false;
        buf_[h & (N - 1)] = b;
        head_.store(h + 1, std::memory_order_release);
        return true;
    }
    HTB_IRAM size_t pushSome(const uint8_t* d, size_t n) {
        uint32_t h = head_.load(std::memory_order_relaxed);
        size_t space = N - (h - tail_.load(std::memory_order_acquire));
        if (n > space) n = space;
        for (size_t i = 0; i < n; i++) buf_[(h + i) & (N - 1)] = d[i];
        head_.store(h + (uint32_t)n, std::memory_order_release);
        return n;
    }

    // Consumer side.
    HTB_IRAM size_t available() const {
        return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_relaxed);
    }
    HTB_IRAM size_t popSome(uint8_t* d, size_t n) {
        uint32_t t = tail_.load(std::memory_order_relaxed);
        size_t avail = head_.load(std::memory_order_acquire) - t;
        if (n > avail) n = avail;
        for (size_t i = 0; i < n; i++) d[i] = buf_[(t + i) & (N - 1)];
        tail_.store(t + (uint32_t)n, std::memory_order_release);
        return n;
    }
    HTB_IRAM bool peek(uint8_t& b) const {
        uint32_t t = tail_.load(std::memory_order_relaxed);
        if (head_.load(std::memory_order_acquire) == t) return false;
        b = buf_[t & (N - 1)];
        return true;
    }
    HTB_IRAM void drop(size_t n) {
        tail_.store(tail_.load(std::memory_order_relaxed) + (uint32_t)n, std::memory_order_release);
    }

   private:
    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
    uint8_t buf_[N];
};

}  // namespace htb
