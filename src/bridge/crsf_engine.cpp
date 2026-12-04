#include "bridge/crsf_engine.h"

#include "proto/crc8.h"

namespace htb {

using namespace crsf;

// ---------------------------------------------------------------------------
HTB_IRAM CrsfFramer::Event CrsfFramer::feed(uint8_t b) {
    Event e{false, false, false, false};
    switch (state_) {
        case WAIT_SYNC:
            if (isSyncByte(b)) {
                buf_[0] = b;
                n_ = 1;
                state_ = LEN;
                e.started = true;
            }
            break;

        case LEN:
            if (b >= LEN_MIN && b <= LEN_MAX) {
                buf_[1] = b;
                n_ = 2;
                len_ = b;
                state_ = TYPE;
            } else {
                // Not a frame. The byte may itself be the start of one.
                e.aborted = true;
                if (isSyncByte(b)) {
                    buf_[0] = b;
                    n_ = 1;
                    e.started = true;
                } else {
                    state_ = WAIT_SYNC;
                }
            }
            break;

        case TYPE:
            buf_[2] = b;
            n_ = 3;
            type_ = b;
            crc_ = crc8_d5_update(0, b);
            state_ = BODY;
            break;

        case BODY:
            buf_[n_++] = b;
            if (n_ == len_ + 2) {
                e.completed = true;
                e.crc_ok = (b == crc_);
                state_ = WAIT_SYNC;
            } else {
                crc_ = crc8_d5_update(crc_, b);
            }
            break;
    }
    return e;
}

// ---------------------------------------------------------------------------
static inline HTB_IRAM bool isRcHeader(uint8_t len, uint8_t type) {
    return len == RC_LEN_BYTE && type == TYPE_RC_CHANNELS_PACKED;
}

static inline HTB_IRAM void copy22(uint8_t* d, const uint8_t* s) {
    for (int i = 0; i < RC_PAYLOAD_LEN; i++) d[i] = s[i];
}

HTB_IRAM int RcPatchEngine::flushHeld(uint8_t* out) {
    int n = held_;
    for (int i = 0; i < n; i++) out[i] = held_buf_[i];
    held_ = 0;
    holding_ = false;
    return n;
}

HTB_IRAM int RcPatchEngine::abort(uint8_t* out) {
    framer_.reset();
    rc_active_ = false;
    if (held_ > 0) return flushHeld(out);
    holding_ = false;
    return 0;
}

HTB_IRAM RcPatchEngine::Result RcPatchEngine::feed(uint8_t b, uint8_t* out) {
    Result r{0, false, false, false, false, false};
    const CrsfFramer::State s0 = framer_.state();
    const CrsfFramer::Event ev = framer_.feed(b);
    r.frame_started = ev.started;

    if (mode_ == EngineMode::CutThrough) {
        uint8_t o = b;
        if (s0 == CrsfFramer::TYPE) {
            rc_active_ = false;
            if (isRcHeader(framer_.len(), framer_.type()) && patch_src_ && patch_src_->any) {
                snap_ = *patch_src_;  // values fixed for the whole frame
                rc_active_ = true;
                crc_out_ = crc8_d5_update(0, b);
            }
        } else if (s0 == CrsfFramer::BODY) {
            const bool rc = isRcHeader(framer_.len(), framer_.type());
            if (!ev.completed) {
                if (rc) {
                    const int i = framer_.payloadIndex();
                    if (rc_active_) {
                        o = (uint8_t)((b & ~snap_.mask[i]) | snap_.val[i]);
                        crc_out_ = crc8_d5_update(crc_out_, o);
                    }
                    cur_out_[i] = o;
                }
            } else {
                r.frame_done = true;
                r.crc_ok = ev.crc_ok;
                r.is_rc = rc;
                if (rc) {
                    if (rc_active_) {
                        // Valid in -> valid out. Invalid in -> deliberately invalid out.
                        o = ev.crc_ok ? crc_out_ : (uint8_t)(crc_out_ ^ 0xFF);
                        r.rc_patched = true;
                    }
                    if (ev.crc_ok) {
                        copy22(last_in_, framer_.frame() + 3);
                        copy22(last_out_, cur_out_);
                    }
                }
                rc_active_ = false;
            }
        }
        out[0] = o;
        r.n_out = 1;
        return r;
    }

    // ---- Store-and-forward ----
    int n = 0;
    if (ev.aborted) {
        n = flushHeld(out);  // the bogus "sync" byte goes out as received
        if (ev.started) {
            held_buf_[0] = b;
            held_ = 1;
            holding_ = true;
        } else {
            out[n++] = b;
        }
        r.n_out = (uint8_t)n;
        return r;
    }
    if (ev.started) {
        held_buf_[0] = b;
        held_ = 1;
        holding_ = true;
        return r;
    }
    if (!holding_) {
        out[0] = b;
        r.n_out = 1;
        if (ev.completed) {
            r.frame_done = true;
            r.crc_ok = ev.crc_ok;
        }
        return r;
    }

    held_buf_[held_++] = b;
    if (s0 == CrsfFramer::TYPE) {
        if (!isRcHeader(framer_.len(), framer_.type())) {
            // Not an RC frame: release what we held, stream the rest.
            r.n_out = (uint8_t)flushHeld(out);
        }
        return r;
    }
    if (ev.completed) {
        r.frame_done = true;
        r.crc_ok = ev.crc_ok;
        r.is_rc = true;  // only RC frames are held to completion
        if (ev.crc_ok) {
            copy22(last_in_, held_buf_ + 3);
            if (patch_src_ && patch_src_->any) {
                const PatchTable& t = *patch_src_;
                uint8_t crc = crc8_d5_update(0, held_buf_[2]);
                for (int i = 0; i < RC_PAYLOAD_LEN; i++) {
                    uint8_t o = (uint8_t)((held_buf_[3 + i] & ~t.mask[i]) | t.val[i]);
                    held_buf_[3 + i] = o;
                    crc = crc8_d5_update(crc, o);
                }
                held_buf_[3 + RC_PAYLOAD_LEN] = crc;
                r.rc_patched = true;
            }
            copy22(last_out_, held_buf_ + 3);
        }
        // Invalid CRC: forwarded exactly as received (still invalid).
        r.n_out = (uint8_t)flushHeld(out);
    }
    return r;
}

}  // namespace htb
