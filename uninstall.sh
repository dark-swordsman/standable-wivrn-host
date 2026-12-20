#!/usr/bin/env bash
# Remove what install.sh installed. Keeps the config and logs unless --purge.
set -euo pipefail
UNITS="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"
APPS="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
systemctl --user disable --now standable-host.service slimevr-wivrn-proxy.service 2>/dev/null || true
for u in standable-host.service slimevr-wivrn-proxy.service; do
    rm -f "$UNITS/$u"
    [[ -e $UNITS/$u.before-standable-wivrn-host ]] && mv "$UNITS/$u.before-standable-wivrn-host" "$UNITS/$u" && echo "restored your earlier $u"
done
rm -f "$APPS/standable-gui.desktop"
systemctl --user daemon-reload
if [[ ${1:-} == --purge ]]; then
    rm -rf "${XDG_CONFIG_HOME:-$HOME/.config}/standable-wivrn-host" "${XDG_STATE_HOME:-$HOME/.local/state}/standable-wivrn-host"
fi
echo "Removed. The WiVRn Flatpak override is left in place; undo it with:"
echo "    flatpak override --user --filesystem=xdg-run/SlimeVRRpc --filesystem=xdg-run/SlimeVRInput io.github.wivrn.wivrn"
echo "Restart WiVRn so it connects to SlimeVR directly again."
