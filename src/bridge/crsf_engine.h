// CRSF byte-pipe engines (pure C++, no HAL).
//
// CrsfFramer   - passive frame recogniser shared by both directions.
// RcPatchEngine - RX->FC pipe. Forwards every byte; patches channels in
//                 positively identified RC_CHANNELS_PACKED frames.
//
// Safety properties (tested in test/test_crsf_engine):
//   * Never originates bytes: every output byte corresponds to an input byte
//     (output byte count == input byte count, same order).
//   * Only RC frames (len 0x18, type 0x16) are modified; everything else is
//     forwarded byte-for-byte.
//   * A frame with an invalid input CRC is never made valid: in cut-through
//     the output CRC is deliberately wrong; in store-and-forward the frame is
//     forwarded unmodified (with its original bad CRC).
//   * With an empty patch table (HT master off / no targets) the output is
//     identical to the input.
#pragma once

#include <stdint.h>

#include "htb_attr.h"
#include "proto/crsf.h"

namespace htb {

enum class EngineMode : uint8_t { CutThrough = 0, StoreForward = 1 };

// Passive recogniser: tracks frame boundaries and captures each frame for
// inspection after completion.
class CrsfFramer {
   public:
    enum State : uint8_t { WAIT_SYNC, LEN, TYPE, BODY };

    struct Event {
        bool started;    // this byte started a frame (sync byte accepted)
        bool completed;  // this byte completed a frame (CRC byte)
        bool crc_ok;
        bool aborted;    // a pending frame was abandoned (bad length -> resync)
    };

    Event feed(uint8_t b);
    HTB_IRAM void reset() { state_ = WAIT_SYNC; }
    bool idle() const { return state_ == WAIT_SYNC; }
    State state() const { return state_; }

    // Valid after a completed event (until the next frame starts).
    const uint8_t* frame() const { return buf_; }
    int frameSize() const { return n_; }   // bytes captured incl. sync and crc
    uint8_t type() const { return type_; }
    uint8_t len() const { return len_; }
    // Position of the current byte within the frame body: payload index of the
    // last fed byte (0-based), valid while state()==BODY.
    int payloadIndex() const { return n_ - 4; }
    uint8_t crcAccum() const { return crc_; }

   private:
    State state_ = WAIT_SYNC;
    uint8_t buf_[crsf::FRAME_SIZE_MAX];
    int n_ = 0;
    uint8_t len_ = 0;
    uint8_t type_ = 0;
    uint8_t crc_ = 0;
};

class RcPatchEngine {
   public:
    static constexpr int kMaxOut = crsf::FRAME_SIZE_MAX + 2;

    struct Result {
        uint8_t n_out;       // bytes written to out[]
        bool frame_started;
        bool frame_done;     // a frame (any type) finished on this byte
        bool crc_ok;
        bool is_rc;          // finished frame was an RC frame
        bool rc_patched;     // ... and channels were patched
    };

    void setMode(EngineMode m) { mode_ = m; }
    EngineMode mode() const { return mode_; }

    // Patch table source. Cut-through snapshots it when the RC header is
    // recognised; store-and-forward when the frame is complete. The caller
    // must keep it valid; it is read only inside feed().
    void setPatchSource(const crsf::PatchTable* t) { patch_src_ = t; }

    // Feed one input byte. Writes 0..kMaxOut bytes into out.
    Result feed(uint8_t b, uint8_t* out);

    // Abandon the current frame (idle gap on the line). In store-and-forward
    // any held bytes are flushed unmodified into out. Returns bytes written.
    int abort(uint8_t* out);

    bool idle() const { return framer_.idle() && held_ == 0; }
    int held() const { return held_; }  // bytes held back (store-and-forward)
    const CrsfFramer& framer() const { return framer_; }

    // Last CRC-valid RC frame payload, as received and as sent.
    const uint8_t* lastRcIn() const { return last_in_; }
    const uint8_t* lastRcOut() const { return last_out_; }

   private:
    int flushHeld(uint8_t* out);

    CrsfFramer framer_;
    EngineMode mode_ = EngineMode::CutThrough;
    const crsf::PatchTable* patch_src_ = nullptr;

    // Cut-through state for the current RC frame.
    bool rc_active_ = false;   // current frame is RC and patching
    crsf::PatchTable snap_{};
    uint8_t crc_out_ = 0;
    uint8_t cur_out_[crsf::RC_PAYLOAD_LEN];

    // Store-and-forward: bytes held back for a possible RC frame.
    uint8_t held_buf_[crsf::FRAME_SIZE_MAX];
    int held_ = 0;
    bool holding_ = false;  // current frame is being held (RC candidate)

    uint8_t last_in_[crsf::RC_PAYLOAD_LEN] = {0};
    uint8_t last_out_[crsf::RC_PAYLOAD_LEN] = {0};
};

}  // namespace htb
