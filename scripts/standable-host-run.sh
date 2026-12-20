#!/usr/bin/env bash
# Run standable-host against slimevr-wivrn-proxy. Normally started by standable-host.service.
#
# While it runs (and a VR session is up), VRChat sees Standable's trackers instead of
# SlimeVR's hip/chest/knees/feet/elbows. Stop it and the proxy passes SlimeVR through
# again within a quarter second.
#
# Waits for Steam (Standable authenticates through it), then the host waits for
# headset/controller poses before loading Standable, opens Standable's window if
# STANDABLE_GUI=1, and exits when poses stop for IDLE_EXIT seconds (systemd then
# restarts it, waiting for the next session).
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/common.sh"
: "${STANDABLE_GUI:=1}" "${IDLE_EXIT:=20}"
EMPTY="$STATE/no-steamvr"   # empty folder: keeps the driver's own OpenVR client from finding (and starting) SteamVR
mkdir -p "$EMPTY"
find "$STATE" -maxdepth 1 -name 'host-*.log' -mtime +14 -delete
for _ in $(seq 1 120); do pgrep -x steam >/dev/null && break; sleep 1; done
pgrep -x steam >/dev/null || echo "standable-host: Steam is not running; Standable's auth will fail (frozen trackers)" >&2
LOG="$STATE/host-$(date +%Y%m%d-%H%M%S).log"
STATUS="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/standable-host.status"
# SlimeVR keeps computed trackers "OK" when the real ones are off; this helper tells the host which are lost.
python3 -I "$REPO/scripts/slimevr-tracker-status.py" >"${LOG%.log}-status.log" 2>&1 &
STATUS_PID=$!
echo "standable-host: Standable in $STANDABLE_DIR, log $LOG"
cd "$STATE"
env SteamAppId=2370570 VR_OVERRIDE="$EMPTY" \
    STANDABLE_HMD_SERIAL="${STANDABLE_HMD_SERIAL:-}" STANDABLE_LEFT_SERIAL="${STANDABLE_LEFT_SERIAL:-}" \
    STANDABLE_RIGHT_SERIAL="${STANDABLE_RIGHT_SERIAL:-}" \
    "$REPO/host/standable-host" --driver-dir "$STANDABLE_DIR" \
    --pose-socket "${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/standable-host.sock" \
    --seconds 0 --idle-exit "$IDLE_EXIT" --quiet-poses --status-file "$STATUS" \
    --floor-file "$STATE/floor-offset" >"$LOG" 2>&1 &
HOST=$!
close_window() { kill "$STATUS_PID" 2>/dev/null; [[ $STANDABLE_GUI == 1 ]] && pkill -x Standable.exe 2>/dev/null; true; }
trap 'kill -TERM "$HOST" 2>/dev/null; wait "$HOST" 2>/dev/null; close_window; exit 0' TERM INT
if [[ $STANDABLE_GUI == 1 ]]; then
    # The window must start after the driver is up (it connects once at start).
    (
        while kill -0 "$HOST" 2>/dev/null; do
            if grep -q 'Init -> 0' "$LOG"; then
                sleep 2
                "$REPO/scripts/standable-gui.sh" || true
                break
            fi
            sleep 1
        done
    ) &
fi
code=0
wait "$HOST" || code=$?
close_window
exit "$code"
