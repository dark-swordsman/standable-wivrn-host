#!/usr/bin/env bash
# Install standable-wivrn-host for the current user. Re-run any time (after a git pull, too).
# Changes nothing outside your home directory. See README.md.
#
#   ./install.sh                 build, write config (first run only), install user services
#   ./install.sh --no-override   skip the WiVRn Flatpak override question
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONF_DIR="${XDG_CONFIG_HOME:-$HOME/.config}/standable-wivrn-host"
CONFIG="$CONF_DIR/config"
UNITS="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"
APPS="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
ASK_OVERRIDE=1
[[ ${1:-} == --no-override ]] && ASK_OVERRIDE=0
say() { printf '\033[1m==>\033[0m %s\n' "$*"; }
die() { printf '\033[31merror:\033[0m %s\n' "$*" >&2; exit 1; }

say "Checking requirements"
command -v g++ >/dev/null || die "g++ not found (install your distro's C++ compiler)"
command -v python3 >/dev/null || die "python3 not found"
[[ -f /usr/include/openvr/openvr_driver.h ]] || die "OpenVR headers not found (/usr/include/openvr/openvr_driver.h): install 'openvr' (Arch) / 'openvr-devel' (Fedora) / 'libopenvr-dev' (Debian/Ubuntu)"
command -v flatpak >/dev/null && flatpak info io.github.wivrn.wivrn >/dev/null 2>&1 \
    || echo "    note: WiVRn Flatpak (io.github.wivrn.wivrn) not found; the proxy setup below assumes it"

say "Finding Steam, Standable and Proton"
STEAM_ROOT=""
for d in "$HOME/.local/share/Steam" "$HOME/.steam/steam"; do
    [[ -d $d/steamapps ]] && { STEAM_ROOT="$(readlink -f "$d")"; break; }
done
[[ -n $STEAM_ROOT ]] || die "Steam not found in ~/.local/share/Steam or ~/.steam/steam"
mapfile -t LIBS < <(
    { echo "$STEAM_ROOT"; grep -oP '"path"\s+"\K[^"]+' "$STEAM_ROOT/steamapps/libraryfolders.vdf" 2>/dev/null; } |
        while read -r l; do [[ -d $l/steamapps ]] && readlink -f "$l"; done | awk '!seen[$0]++')
STANDABLE_DIR=""; STANDABLE_COMPATDATA=""; PROTON=""
for l in "${LIBS[@]}"; do
    if [[ -z $STANDABLE_DIR && -f "$l/steamapps/common/Standable Full Body Estimation/driver.vrdrivermanifest" ]]; then
        STANDABLE_DIR="$l/steamapps/common/Standable Full Body Estimation"
    fi
    [[ -z $STANDABLE_COMPATDATA && -d $l/steamapps/compatdata/2370570/pfx ]] && STANDABLE_COMPATDATA="$l/steamapps/compatdata/2370570"
    [[ -z $PROTON && -x "$l/steamapps/common/Proton - Experimental/proton" ]] && PROTON="$l/steamapps/common/Proton - Experimental/proton"
done
[[ -n $STANDABLE_DIR ]] || die "Standable Full Body Estimation not found in your Steam libraries"
# Steam keeps a game's Proton prefix in the same library as the game; prefer that one.
SAME_LIB="$(dirname "$(dirname "$(dirname "$STANDABLE_DIR")")")"
[[ -d $SAME_LIB/steamapps/compatdata/2370570/pfx ]] && STANDABLE_COMPATDATA="$SAME_LIB/steamapps/compatdata/2370570"
[[ -f $STANDABLE_DIR/bin/linux64/driver_standable.so ]] \
    || die "Standable's native Linux driver is missing: in Steam, Standable > Properties > Betas > open-beta, then let it update"
[[ -n $STANDABLE_COMPATDATA ]] || echo "    note: Standable's Proton prefix not found; start Standable once from Steam (with Proton) so the settings window has a prefix"
[[ -n $PROTON ]] || echo "    note: Proton - Experimental not found; set PROTON in $CONFIG for the settings window"
echo "    Steam:     $STEAM_ROOT"
echo "    Standable: $STANDABLE_DIR"
echo "    prefix:    ${STANDABLE_COMPATDATA:-?}"
echo "    Proton:    ${PROTON:-?}"

say "Building standable-host"
make -C "$REPO/host" >/dev/null

if [[ -e $CONFIG ]]; then
    say "Keeping existing config $CONFIG"
else
    say "Writing $CONFIG"
    mkdir -p "$CONF_DIR"
    LIBPATHS="$(printf '%s/steamapps:' "${LIBS[@]}")"
    cat > "$CONFIG" <<CONF
# standable-wivrn-host config (shell syntax). Re-running install.sh keeps this file.
STEAM_ROOT="$STEAM_ROOT"
STEAM_LIBRARY_PATHS="${LIBPATHS%:}"
STANDABLE_DIR="$STANDABLE_DIR"
STANDABLE_COMPATDATA="$STANDABLE_COMPATDATA"
PROTON="$PROTON"
# Open Standable's window automatically when Standable starts (1) or not (0).
STANDABLE_GUI=1
# Seconds without poses before the host treats the VR session as over and restarts.
IDLE_EXIT=20
# Optional: serials Standable sees for headset/controllers. Set them to what your devices
# were called under SteamVR to reuse Standable's saved per-device settings (saves/dm_devices.json).
#STANDABLE_HMD_SERIAL=""
#STANDABLE_LEFT_SERIAL=""
#STANDABLE_RIGHT_SERIAL=""
CONF
fi

say "Installing user services and the menu entry"
mkdir -p "$UNITS" "$APPS"
for u in slimevr-wivrn-proxy.service standable-host.service; do
    if [[ -e $UNITS/$u ]] && ! grep -q "$REPO" "$UNITS/$u"; then
        cp "$UNITS/$u" "$UNITS/$u.before-standable-wivrn-host"
        echo "    backed up your existing $u to $u.before-standable-wivrn-host"
    fi
    sed "s|@REPO@|$REPO|g" "$REPO/systemd/$u" > "$UNITS/$u"
done
sed "s|@REPO@|$REPO|g" "$REPO/systemd/standable-gui.desktop" > "$APPS/standable-gui.desktop"
systemctl --user daemon-reload
systemctl --user enable --now slimevr-wivrn-proxy.service standable-host.service

if (( ASK_OVERRIDE )) && command -v flatpak >/dev/null; then
    if ! flatpak override --user --show io.github.wivrn.wivrn 2>/dev/null | grep -q '!xdg-run/SlimeVRRpc'; then
        echo
        echo "WiVRn looks for SlimeVR's sockets in \$XDG_RUNTIME_DIR first. To make it use the proxy, hide them from"
        echo "WiVRn's sandbox with a Flatpak override:"
        echo "    flatpak override --user --nofilesystem=xdg-run/SlimeVRRpc --nofilesystem=xdg-run/SlimeVRInput io.github.wivrn.wivrn"
        read -r -p "Apply it now? [y/N] " a
        [[ $a == [yY]* ]] && flatpak override --user --nofilesystem=xdg-run/SlimeVRRpc --nofilesystem=xdg-run/SlimeVRInput io.github.wivrn.wivrn && echo "    applied"
    fi
fi

echo
say "Done. Restart WiVRn now (it must start after the proxy), then start SlimeVR and a VR session."
echo "    Logs: ${XDG_STATE_HOME:-$HOME/.local/state}/standable-wivrn-host/   Check: journalctl --user -u slimevr-wivrn-proxy -u standable-host"
