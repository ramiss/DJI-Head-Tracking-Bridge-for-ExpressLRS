#include "ht/arm_state.h"

namespace htb {

static HTB_IRAM bool eq(const char* a, const char* b) {
    while (*a && *a == *b) {
        a++;
        b++;
    }
    return *a == *b;
}

HTB_IRAM bool flightModeIsDisarmMarker(const char* s) {
    if (!s || !s[0]) return false;
    if (eq(s, "!FS!")) return false;  // failsafe
    if (eq(s, "OK") || eq(s, "WAIT") || eq(s, "!ERR")) return true;  // INAV
    int n = 0;
    while (s[n] && n < 32) n++;
    const char last = s[n - 1];
    return last == '*' || last == '!' || last == '?';  // Betaflight; ArduPilot '*' option
}

HTB_IRAM bool flightModeIndicatesArmed(const char* s) {
    if (!s || !s[0]) return false;
    return !flightModeIsDisarmMarker(s);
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
    if (flightModeIsDisarmMarker(s)) fm_learned_ = true;
    last_fm_ms_ = now_ms;
}

HTB_IRAM void ArmTracker::update(uint32_t now_ms, bool use_fm_hint) {
    link_up_ = ever_linked_ && (now_ms - last_rc_ms_) <= kLinkTimeoutMs;
    fm_fresh_ = fm_seen_ && (now_ms - last_fm_ms_) <= kFmHintMaxAgeMs;
    bool sw = link_up_ && armed_switch_;
    bool hint = use_fm_hint && fm_fresh_ && fm_learned_ && fm_armed_;
    armed_ = sw || hint;
}

}  // namespace htb
