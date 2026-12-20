# Shared by the scripts: load the config written by install.sh.
CONFIG="${XDG_CONFIG_HOME:-$HOME/.config}/standable-wivrn-host/config"
STATE="${XDG_STATE_HOME:-$HOME/.local/state}/standable-wivrn-host"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -r $CONFIG ]]; then
    echo "standable-wivrn-host: $CONFIG not found; run install.sh first" >&2
    exit 1
fi
# shellcheck disable=SC1090
. "$CONFIG"
: "${STANDABLE_DIR:?set STANDABLE_DIR in $CONFIG}"
mkdir -p "$STATE"
