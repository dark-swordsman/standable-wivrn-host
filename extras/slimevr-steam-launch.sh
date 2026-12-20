#!/usr/bin/env bash
# EXTRA, not needed for Standable: Steam launch option for SlimeVR that removes the
# --enable-features=Vulkan flag SlimeVR's launch.sh passes to its Electron GUI.
# On some NVIDIA + Wayland setups that flag leaves SlimeVR's window white (the GUI's
# GPU process never starts). Tested on one machine only.
#
# Steam > SlimeVR > Properties > General > Launch options:
#     /path/to/standable-wivrn-host/extras/slimevr-steam-launch.sh %command%
#
# It writes launch-novulkan.sh (launch.sh without the flag) next to launch.sh on every
# launch and runs that instead, so SlimeVR updates carry over. If launch.sh no longer
# has the flag, nothing changes. Undo: clear the launch option.
set -euo pipefail

args=()
copy=""
for a in "$@"; do
    if [[ $a == */SlimeVR/launch.sh ]]; then
        copy="${a%launch.sh}launch-novulkan.sh"
        sed 's/ --enable-features=Vulkan//' "$a" > "$copy.tmp"
        chmod +x "$copy.tmp"
        mv -f "$copy.tmp" "$copy"
        a="$copy"
    fi
    args+=("$a")
done
log="${XDG_RUNTIME_DIR:-/tmp}/slimevr-steam-launch.log"
printf '%s %q\n' "$(date +%T)" "${args[*]}" >> "$log"
if [[ -z $copy ]]; then
    notify-send -a slimevr-steam-launch "SlimeVR wrapper: launch.sh not found" \
        "Started SlimeVR unchanged. Command logged in $log" 2>/dev/null || true
fi
exec "${args[@]}"
