#include "diag/latency_hist.h"

#include "proto/crsf.h"

namespace htb {

HTB_DRAM const uint8_t kTrackedTypes[kNumTrackedTypes] = {
    crsf::TYPE_GPS,           crsf::TYPE_VARIO,         crsf::TYPE_BATTERY,       crsf::TYPE_BARO_ALT,
    crsf::TYPE_HEARTBEAT,     crsf::TYPE_LINK_STATISTICS, crsf::TYPE_RC_CHANNELS_PACKED,
    crsf::TYPE_SUBSET_RC_CHANNELS, crsf::TYPE_ATTITUDE, crsf::TYPE_FLIGHT_MODE, crsf::TYPE_DEVICE_PING,
    crsf::TYPE_DEVICE_INFO,   crsf::TYPE_PARAM_ENTRY,   crsf::TYPE_COMMAND,       crsf::TYPE_MSP_REQ,
    crsf::TYPE_MSP_RESP,
};

HTB_IRAM int trackedTypeIndex(uint8_t type) {
    for (int i = 0; i < kNumTrackedTypes; i++)
        if (kTrackedTypes[i] == type) return i;
    return -1;
}

const char* frameTypeName(uint8_t type) {
    switch (type) {
        case crsf::TYPE_GPS: return "GPS";
        case crsf::TYPE_VARIO: return "VARIO";
        case crsf::TYPE_BATTERY: return "BATTERY";
        case crsf::TYPE_BARO_ALT: return "BARO_ALT";
        case crsf::TYPE_HEARTBEAT: return "HEARTBEAT";
        case crsf::TYPE_LINK_STATISTICS: return "LINK_STATS";
        case crsf::TYPE_RC_CHANNELS_PACKED: return "RC_CHANNELS";
        case crsf::TYPE_SUBSET_RC_CHANNELS: return "RC_SUBSET";
        case crsf::TYPE_ATTITUDE: return "ATTITUDE";
        case crsf::TYPE_FLIGHT_MODE: return "FLIGHT_MODE";
        case crsf::TYPE_DEVICE_PING: return "DEV_PING";
        case crsf::TYPE_DEVICE_INFO: return "DEV_INFO";
        case crsf::TYPE_PARAM_ENTRY: return "PARAM_ENTRY";
        case crsf::TYPE_COMMAND: return "COMMAND";
        case crsf::TYPE_MSP_REQ: return "MSP_REQ";
        case crsf::TYPE_MSP_RESP: return "MSP_RESP";
        default: return "OTHER";
    }
}

float latencyPercentileUs(const uint32_t* b, int n, float p, float cpu_mhz) {
    uint64_t total = 0;
    for (int i = 0; i < n; i++) total += b[i];
    if (total == 0) return -1.0f;
    uint64_t target = (uint64_t)((double)total * (double)p);
    if (target >= total) target = total - 1;
    uint64_t acc = 0;
    for (int i = 0; i < n; i++) {
        acc += b[i];
        if (acc > target) return (float)((i + 1) * kLatBucketCycles) / cpu_mhz;
    }
    return (float)(n * kLatBucketCycles) / cpu_mhz;
}

}  // namespace htb
