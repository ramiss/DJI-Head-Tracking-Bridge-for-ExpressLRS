#include "ht/arm_state.h"

namespace htb {

HTB_IRAM bool flightModeIndicatesArmed(const char* s) {
    if (!s || !s[0]) return false;
    int n = 0;
    while (s[n] && n < 32) n++;
    if (n == 4 && s[0] == '!' && s[1] == 'F' && s[2] == 'S' && s[3] == '!') return true;
    char last = s[n - 1];
    return !(last == '*' || last == '!' || last == '?');
}

HTB_IRAM void ArmTracker::onRcFrame(bool armed_switch, uint32_t now_ms) {
    armed_switch_ = armed_switch;
    last_rc_ms_ = now_ms;
    ever_linked_ = true;
    link_up_ = true;
}

HTB_IRAM void ArmTracker::onFlightMode(const char* s, uint32_t now_ms) {
    fm_seen_ = true;
    fm_armed_ = flightModeIndicatesArmed(s);
    last_fm_ms_ = now_ms;
}

HTB_IRAM void ArmTracker::update(uint32_t now_ms, bool use_fm_hint) {
    link_up_ = ever_linked_ && (now_ms - last_rc_ms_) <= kLinkTimeoutMs;
    fm_fresh_ = fm_seen_ && (now_ms - last_fm_ms_) <= kFmHintMaxAgeMs;
    bool sw = link_up_ && armed_switch_;
    bool hint = use_fm_hint && fm_fresh_ && fm_armed_;
    armed_ = sw || hint;
}

}  // namespace htb
