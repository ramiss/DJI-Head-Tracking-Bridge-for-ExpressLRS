#include "proto/sbus.h"

#include "proto/crsf.h"

namespace htb {

HTB_IRAM bool SbusParser::feed(uint8_t b, bool gap_before) {
    if (gap_before && n_ > 0) {
        gap_discards++;
        n_ = 0;
    }
    if (n_ == 0 && b != sbus::HEADER) {
        junk_bytes++;
        return false;
    }
    buf_[n_++] = b;
    if (n_ < sbus::FRAME_LEN) return false;

    if (sbus::isValidFooter(buf_[sbus::FRAME_LEN - 1])) {
        crsf::unpackChannels(buf_ + 1, frame_.ch);
        frame_.flags = buf_[23];
        frame_.footer = buf_[24];
        frames++;
        n_ = 0;
        return true;
    }
    // Footer invalid: we were aligned on a 0x0F inside the data. Shift to the
    // next candidate header in the buffer and continue from there.
    resyncs++;
    rescan();
    return false;
}

HTB_IRAM void SbusParser::rescan() {
    int start = -1;
    for (int i = 1; i < n_; i++) {
        if (buf_[i] == sbus::HEADER) {
            start = i;
            break;
        }
    }
    if (start < 0) {
        junk_bytes += n_;
        n_ = 0;
        return;
    }
    junk_bytes += start;
    int m = n_ - start;
    for (int i = 0; i < m; i++) buf_[i] = buf_[start + i];
    n_ = m;
}

}  // namespace htb
