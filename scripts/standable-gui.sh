#!/usr/bin/env bash
# Open Standable's settings window while standable-host runs.
#
# Runs Standable.exe in Standable's own Proton prefix, without Steam's Play button
# (which would try to start SteamVR). The window reaches the driver over TCP on
# 127.0.0.1 (on Linux the driver's "named pipes" are TCP), so the driver must be up.
# If the window warns "The SteamVR driver path is missing or incorrect", choose Ignore.
# For the Device/Role Manager pages, enable "Show device pages without SteamVR".
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/common.sh"
: "${PROTON:?set PROTON in $CONFIG}" "${STANDABLE_COMPATDATA:?set STANDABLE_COMPATDATA in $CONFIG}" "${STEAM_ROOT:?set STEAM_ROOT in $CONFIG}"
note() { echo "standable-gui: $1" >&2; notify-send -a Standable "Standable window" "$1" 2>/dev/null || true; }
if ! pgrep -x standable-host >/dev/null; then
    note "standable-host isn't running (it loads Standable once a VR session is up)."
    exit 1
fi
if pgrep -x Standable.exe >/dev/null; then
    echo "standable-gui: the window is already open" >&2
    exit 0
fi
find "$STATE" -maxdepth 1 -name 'gui-*.log' -mtime +14 -delete
LOG="$STATE/gui-$(date +%Y%m%d-%H%M%S).log"
export STEAM_COMPAT_DATA_PATH="$STANDABLE_COMPATDATA"
export STEAM_COMPAT_CLIENT_INSTALL_PATH="$STEAM_ROOT"
export STEAM_COMPAT_INSTALL_PATH="$STANDABLE_DIR"
export STEAM_COMPAT_LIBRARY_PATHS="${STEAM_LIBRARY_PATHS:-$STEAM_ROOT/steamapps}"
export SteamAppId=2370570 SteamGameId=2370570
unset ELECTRON_RUN_AS_NODE
cd "$STANDABLE_DIR"
echo "standable-gui: starting, log $LOG"
setsid -f "$PROTON" run ./Standable.exe >"$LOG" 2>&1 </dev/null
