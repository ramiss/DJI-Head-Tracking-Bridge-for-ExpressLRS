#include "diag/fault.h"

namespace htb {

const char* reasonName(Reason r) {
    switch (r) {
        case Reason::None: return "none";
        case Reason::FcTxOverflow: return "fault: FC TX overflow";
        case Reason::PipeInvariant: return "fault: RX->FC byte accounting";
        case Reason::FcTxStall: return "fault: FC TX stalled";
        case Reason::HtInvalid: return "fault: invalid head-tracking output";
        case Reason::ConfigGuard: return "fault: config guard";
        case Reason::SelfTest: return "fault: self-test (injected)";
        case Reason::Core1Stall: return "fault: bridge loop stalled";
        case Reason::PtUsbStall: return "fault: USB stalled in passthrough";
        case Reason::Panic: return "fault: crash (panic)";
        case Reason::Watchdog: return "fault: watchdog reset";
        case Reason::PowerOn: return "power on";
        case Reason::UserReboot: return "user reboot";
        case Reason::FactoryReset: return "factory reset";
        case Reason::OtaDone: return "firmware update";
        case Reason::PtExit: return "passthrough exit";
        case Reason::PtIdleTimeout: return "passthrough idle timeout";
        case Reason::Brownout: return "brownout";
        case Reason::Unknown: return "unknown";
    }
    return "unknown";
}

static uint32_t checkOf(const BootRecord& r) {
    return ~(r.magic ^ (uint32_t)r.pending ^ ((uint32_t)r.last << 8) ^ ((uint32_t)r.consecutive << 16) ^ ((uint32_t)r.flags << 24) ^
             (r.boots * 2654435761u));
}

static void seal(BootRecord& r) { r.check = checkOf(r); }

bool bootRecordValid(const BootRecord& r) { return r.magic == kBootRecordMagic && r.check == checkOf(r); }

static bool isBenignRequested(Reason r) {
    switch (r) {
        case Reason::PowerOn:
        case Reason::UserReboot:
        case Reason::FactoryReset:
        case Reason::OtaDone:
        case Reason::PtExit:
        case Reason::PtIdleTimeout:
            return true;
        default:
            return false;
    }
}

BootInfo bootRecordUpdate(BootRecord& r, HwReset hw) {
    if (!bootRecordValid(r)) {
        r.magic = kBootRecordMagic;
        r.pending = (uint8_t)Reason::None;
        r.last = (uint8_t)Reason::None;
        r.consecutive = 0;
        r.flags = 0;
        r.boots = 0;
    }
    Reason why;
    switch (hw) {
        case HwReset::PowerOn: why = Reason::PowerOn; break;
        case HwReset::Software: why = r.pending ? (Reason)r.pending : Reason::Unknown; break;
        case HwReset::Panic: why = Reason::Panic; break;
        case HwReset::Watchdog: why = Reason::Watchdog; break;
        case HwReset::Brownout: why = Reason::Brownout; break;
        default: why = Reason::Unknown; break;
    }
    if (isFault(why)) {
        if (r.consecutive < 255) r.consecutive++;
    } else if (isBenignRequested(why)) {
        r.consecutive = 0;  // power cycle or a deliberate restart leaves safe mode
        r.flags = 0;
    }
    if (why == Reason::Panic || why == Reason::Watchdog) r.flags |= kBootFlagCrashed;
    // Brownout / Unknown: count unchanged.
    r.pending = (uint8_t)Reason::None;
    r.last = (uint8_t)why;
    r.boots++;
    seal(r);
    return BootInfo{why, r.consecutive, r.consecutive >= kSafeModeAfter, (r.flags & kBootFlagCrashed) != 0};
}

void bootRecordSetPending(BootRecord& r, Reason why) {
    if (!bootRecordValid(r)) {
        r.magic = kBootRecordMagic;
        r.last = (uint8_t)Reason::None;
        r.consecutive = 0;
        r.flags = 0;
        r.boots = 0;
    }
    r.pending = (uint8_t)why;
    seal(r);
}

void bootRecordClearConsecutive(BootRecord& r) {
    if (!bootRecordValid(r)) return;
    r.consecutive = 0;
    seal(r);
}

}  // namespace htb
