// Latency histogram helpers. Core 1 only increments buckets (single writer);
// core 0 reads a racy-but-word-atomic copy and computes percentiles.
#pragma once

#include <stdint.h>

#include "diag/live_status.h"
#include "htb_attr.h"

namespace htb {

struct LatencyHist {
    uint32_t bucket[kLatBuckets + 1];  // last = overflow

    HTB_IRAM void add(uint32_t cycles) {
        uint32_t i = cycles / kLatBucketCycles;
        if (i > (uint32_t)kLatBuckets) i = kLatBuckets;
        bucket[i]++;
    }
    void clear() {
        for (int i = 0; i <= kLatBuckets; i++) bucket[i] = 0;
    }
};

// Upper edge (in microseconds at `cpu_mhz`) of the bucket containing the
// p-quantile (0..1). Returns -1 if empty; overflow bucket returns the max edge.
float latencyPercentileUs(const uint32_t* buckets, int n_buckets_incl_overflow, float p,
                          float cpu_mhz = 240.0f);

}  // namespace htb
