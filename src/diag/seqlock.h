// Single-writer seqlock for passing a POD snapshot between cores.
//
// Writer (core 1) never blocks. Readers (core 0) retry if they observe a write
// in progress. Only plain 32-bit loads/stores and fences are used: the build
// uses -mdisable-hardware-atomics, which turns read-modify-write atomics into
// library calls we do not want on the core-1 path.
#pragma once

#include <atomic>
#include <stdint.h>
#include <string.h>

#include "htb_attr.h"

namespace htb {

template <typename T>
class SeqLock {
   public:
    // Writer side: single writer only.
    HTB_IRAM void write(const T& v) {
        uint32_t s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1, std::memory_order_relaxed);  // odd: write in progress
        std::atomic_thread_fence(std::memory_order_release);
        copyWords(&data_, &v);
        std::atomic_thread_fence(std::memory_order_release);
        seq_.store(s + 2, std::memory_order_relaxed);
    }

    // Reader side. Returns false if it could not get a consistent copy.
    bool read(T& out, int max_tries = 100) const {
        for (int i = 0; i < max_tries; i++) {
            uint32_t s1 = seq_.load(std::memory_order_acquire);
            if (s1 & 1u) continue;
            std::atomic_thread_fence(std::memory_order_acquire);
            copyWords(&out, &data_);
            std::atomic_thread_fence(std::memory_order_acquire);
            uint32_t s2 = seq_.load(std::memory_order_relaxed);
            if (s1 == s2) return true;
        }
        return false;
    }

    uint32_t sequence() const { return seq_.load(std::memory_order_acquire); }

   private:
    // Word copy through volatile pointers so the compiler cannot elide or
    // reorder it across the fences, and so it stays in IRAM (no memcpy call).
    static HTB_IRAM void copyWords(volatile void* dst, const volatile void* src) {
        static_assert(sizeof(T) % 4 == 0, "snapshot size must be a multiple of 4");
        volatile uint32_t* d = (volatile uint32_t*)dst;
        const volatile uint32_t* s = (const volatile uint32_t*)src;
        for (size_t i = 0; i < sizeof(T) / 4; i++) d[i] = s[i];
    }

    std::atomic<uint32_t> seq_{0};
    alignas(4) T data_{};
};

}  // namespace htb
