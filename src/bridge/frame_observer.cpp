#include "bridge/frame_observer.h"

#include "proto/crsf.h"

namespace htb {

using namespace crsf;

HTB_IRAM void countFrame(DirStats& st, const uint8_t* frame, bool crc_ok) {
    if (!crc_ok) {
        st.crc_errors++;
        return;
    }
    st.frames_ok++;
    int idx = trackedTypeIndex(frame[2]);
    if (idx >= 0)
        st.type_counts[idx]++;
    else
        st.other_types++;
}

HTB_IRAM bool observeBaudNegotiation(BaudNegotiation& bn, const uint8_t* f, int size) {
    // [addr][len][0x32][dest][orig][cmd 0x0A][sub][...]
    if (size < 9 || f[2] != TYPE_COMMAND || f[5] != CMD_GENERAL) return false;
    if (f[6] == CMD_GENERAL_SPEED_PROPOSAL && size >= 14) {
        // [7]=port id, [8..11]=baud big-endian
        bn.proposals++;
        bn.proposed_baud = ((uint32_t)f[8] << 24) | ((uint32_t)f[9] << 16) | ((uint32_t)f[10] << 8) | f[11];
        return true;
    }
    if (f[6] == CMD_GENERAL_SPEED_RESPONSE && size >= 11) {
        // [7]=port id, [8]=reply (1 = accepted)
        bn.responses++;
        bn.last_accepted = f[8] != 0;
        return true;
    }
    return false;
}

HTB_IRAM bool extractFlightMode(const uint8_t* f, int size, char* out, int cap) {
    if (size < 5 || f[2] != TYPE_FLIGHT_MODE || cap < 1) return false;
    int plen = size - 4;  // payload between type and crc
    int i = 0;
    for (; i < plen && i < cap - 1; i++) {
        char c = (char)f[3 + i];
        if (c == '\0') break;
        out[i] = (c >= 32 && c <= 126) ? c : '?';
    }
    out[i] = '\0';
    return true;
}

}  // namespace htb
