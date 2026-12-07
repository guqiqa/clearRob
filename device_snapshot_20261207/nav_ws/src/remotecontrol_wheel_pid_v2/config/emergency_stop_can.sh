#!/bin/sh
# Independent last-resort stop for the wheel controller service.
# Arguments: CAN interface, front-left ID, rear-left ID, front-right ID,
# rear-right ID, mower ID.

set +e

CAN_IF="${1:-can0}"
FL_ID="${2:-2}"
RL_ID="${3:-1}"
FR_ID="${4:-4}"
RR_ID="${5:-3}"
MOWER_ID="${6:-5}"

# Keep the interface available long enough to transmit the stop frames.
/sbin/ip link set "$CAN_IF" up 2>/dev/null || true

send_zero() {
    id="$1"
    # 0x01 is current mode, 0x02 is speed mode. Send both so the stop is
    # effective regardless of the controller mode selected in config.xml.
    /usr/bin/cansend "$CAN_IF" "${id}#010000" 2>/dev/null || true
    /usr/bin/cansend "$CAN_IF" "${id}#0200000000" 2>/dev/null || true
}

send_zero "$FL_ID"
send_zero "$RL_ID"
send_zero "$FR_ID"
send_zero "$RR_ID"
send_zero "$MOWER_ID"

exit 0
