# standable-wivrn-host

Run [Standable: Full Body Estimation](https://store.steampowered.com/app/2370570/) on Linux with **WiVRn**, without SteamVR, together with **SlimeVR**, the way Standable's proxy trackers work on Windows: VRChat sees only Standable's trackers, and your SlimeVR trackers feed Standable (Mixed Tracking) instead of reaching VRChat directly.

> [!WARNING]
> **This is AI-written code. Use it with caution.**
> Nearly all of it was written by an AI assistant (Anthropic's Claude) in one evening, by poking at Standable's beta driver until it worked. It has been tested on exactly one machine (CachyOS, NVIDIA, Quest via WiVRn Flatpak, SlimeVR). It depends on undocumented behaviour of a closed-source beta driver, so a Standable, SlimeVR, WiVRn or Steam update can break it at any time. Read the scripts before running them, keep backups of your Standable saves, and don't expect support.
>
> Not affiliated with or endorsed by Standable, SlimeVR, WiVRn or Valve. No Standable files are included; you need your own copy of Standable from Steam.

## What it does

- Loads Standable's native Linux driver (Steam **open-beta** branch) in a small program of its own, `standable-host`, that plays SteamVR's part. SteamVR never runs.
- Feeds Standable your headset and controller poses (from WiVRn) and your SlimeVR trackers.
- Puts Standable's 8 proxy trackers (hips, chest, elbows, knees, feet) into WiVRn in place of SlimeVR's, through a small proxy between WiVRn and SlimeVR. VRChat (through xrizer/OpenComposite) sees only Standable's trackers in those roles. Head and hands are untouched.
- Opens Standable's settings window (under Proton) when Standable starts, and closes it when the session ends.
- The proxy also lets SlimeVR restart without restarting WiVRn.

What works in testing: VRChat auto-calibration, the in-driver T-pose ("pencil pose") calibration, the settings window, walking/sitting/crouching with Mixed Tracking.

Not done: Standable's in-headset overlay (the window is desktop only; view it through WayVR or similar), anything SteamVR-specific in the settings window.

## How it works (short)

```
SlimeVR ── data feed ──► proxy ── rewritten feed ──► WiVRn (Flatpak) ──► xrizer ──► VRChat
   ▲                       │  ▲
   └── headset/controllers ┘  │ Standable's 8 tracker poses
                           ▼  │
                       standable-host ── loads ── driver_standable.so (Standable, open-beta)
                                                     ▲
                                Standable.exe (settings window, Proton) ── TCP 127.0.0.1
```

Details, including what was learned about the driver: [docs/how-it-works.md](docs/how-it-works.md).

## Requirements

- Linux, WiVRn **Flatpak** (`io.github.wivrn.wivrn`) with xrizer or OpenComposite for VRChat, as you'd use it anyway
- SlimeVR server (Steam version tested) with WiVRn's SlimeVR support working
- Standable on Steam, switched to the **open-beta** branch (Steam → Standable → Properties → Betas → `open-beta`), started once from Steam with Proton so it has a Proton prefix
- Proton Experimental installed (for the settings window)
- Steam running and logged in while you play (Standable authenticates through it)
- Build tools: `g++`, `make`, Python 3 with the `flatbuffers` and `websockets` packages, and the OpenVR headers: `openvr` (Arch), `openvr-devel` (Fedora), `libopenvr-dev` (Debian/Ubuntu)
- In SlimeVR: Settings → SteamVR trackers → **Automatic tracker toggling** off, with the waist/chest/knee/foot trackers on. Otherwise SlimeVR removes the trackers when you switch the physical ones off, and VRChat has no trackers left for Standable to drive.

## Install

```sh
git clone https://github.com/dark-swordsman/standable-wivrn-host.git
cd standable-wivrn-host
./install.sh
```

The installer, all inside your home directory:

1. checks the requirements and finds Steam, Standable, its Proton prefix and Proton Experimental;
2. builds `host/standable-host`;
3. writes `~/.config/standable-wivrn-host/config` (first run only; edit it if a path is wrong);
4. installs and starts two user services, `slimevr-wivrn-proxy` and `standable-host`, which run from this folder (backing up any existing unit with the same name), and a menu entry **Standable (WiVRn)**;
5. offers the WiVRn Flatpak override below.

Then **restart WiVRn** (it has to start after the proxy).

### WiVRn Flatpak override

WiVRn looks for SlimeVR's sockets in `$XDG_RUNTIME_DIR` first, then in the folder meant for a SlimeVR Flatpak, which is where the proxy listens. Hiding the first location from WiVRn's sandbox makes it always use the proxy:

```sh
flatpak override --user --nofilesystem=xdg-run/SlimeVRRpc --nofilesystem=xdg-run/SlimeVRInput io.github.wivrn.wivrn
```

(If you run SlimeVR itself as a Flatpak this setup doesn't apply as-is: the proxy would sit where SlimeVR listens.)

### Updating

```sh
git pull
./install.sh
systemctl --user restart standable-host
```

If the proxy changed, restart it while WiVRn is stopped, then start WiVRn: `systemctl --user restart slimevr-wivrn-proxy`.

## Use

1. Start SlimeVR, then WiVRn, and connect the headset. Make sure both controllers are on and tracked: `standable-host` waits for the headset and both controllers before it loads Standable (Standable looks for devices only once).
2. Set your floor (for example in WayVR) and calibrate SlimeVR as usual.
3. Start VRChat and calibrate. Standable's auto-calibration and pencil pose work as on Windows.
4. Standable's window opens on your desktop once Standable is running. If you closed it: menu → **Standable (WiVRn)**, or `scripts/standable-gui.sh`.
   - If it warns "The SteamVR driver path is missing or incorrect", choose **Ignore**.
   - For the Device Manager and Role Manager pages, enable **"Show device pages without SteamVR"**.
   - Don't start Standable with Steam's Play button (or a launcher entry that goes through Steam): that tries to start SteamVR.

### Floor and bed

Standable's "Calibrate Floor at Controller" and bed mode normally move SteamVR's floor, which doesn't exist here. `standable-host` instead shifts every input height by the calibration and saves it in `~/.local/state/standable-wivrn-host/floor-offset` (metres) for later sessions. Calibrations add up, so after resetting the floor in WiVRn/WayVR just calibrate again with the controller on the floor. To reset: write `0` to the file and `systemctl --user restart standable-host`. Bed mode lowers the inputs by the bed height ("Calibrate Bed at Controller", or `Bed Height` in Standable's settings) while it's on. The host log shows `floor:`/`bed:` lines and a `summary:` line every 2 s.

### Trackers switched off

SlimeVR keeps its hip/chest/knee/foot trackers "OK" even when the physical trackers behind them are off. `scripts/slimevr-tracker-status.py` (started with the host) watches the physical trackers over SlimeVR's WebSocket API and tells the host which body parts are really tracked; the rest reach Standable as lost, so it estimates them, as it does on Windows.

When the VR session ends (no poses for 20 s), `standable-host` exits, closes the window, and systemd restarts it to wait for the next session.

### Reusing your Windows settings

Standable keeps per-device settings by device serial. If you used Standable on Windows, its `saves/dm_devices.json` lists your old headset/controller serials; set `STANDABLE_HMD_SERIAL`, `STANDABLE_LEFT_SERIAL` and `STANDABLE_RIGHT_SERIAL` in the config to those, and `systemctl --user restart standable-host`. SlimeVR's trackers already use SlimeVR's SteamVR names (`human://WAIST`, …).

### Turning it off

- For one session: `systemctl --user stop standable-host`. VRChat goes back to SlimeVR's trackers within a quarter second; recalibrate.
- Permanently: `systemctl --user disable --now standable-host`. The proxy then just passes SlimeVR through.
- Remove: `./uninstall.sh` (`--purge` also deletes config and logs), then undo the Flatpak override and restart WiVRn. Switch Standable back to the default branch in Steam if you like.

## Checking and troubleshooting

Logs: `~/.local/state/standable-wivrn-host/host-*.log` (Standable's own log lines are prefixed `driver log:`) and `gui-*.log`; services: `journalctl --user -u slimevr-wivrn-proxy -u standable-host`.

A healthy start looks like `poses present, starting Standable`, `[DeviceManager] Active: 11`, `[SteamAuth] Result: 1`, and the proxy logging `standable link: host connected`.

| Symptom | Likely cause / fix |
| --- | --- |
| Host log stuck at `waiting for headset and controller poses` | WiVRn isn't connected to SlimeVR through the proxy. Proxy log should show `SlimeVRInput: WiVRn connected`. If WiVRn started before SlimeVR was up, its SlimeVR connection gives up after a few seconds: restart WiVRn. Also check both controllers are on. |
| Proxy log never shows WiVRn connecting | The Flatpak override is missing, or WiVRn started before the proxy. |
| Trackers frozen, no `[SteamAuth] Result: 1` | Steam not running or not logged in. Start it, then `systemctl --user restart standable-host`. |
| `Cannot bind Standable loopback port` and the host aborts | Another copy of Standable's driver is running (a second `standable-host`, or SteamVR with Standable). Stop it. |
| VRChat shows SlimeVR's trackers moving separately | VRChat was calibrated before Standable was up; recalibrate. |
| Window blank or device pages empty | Enable "Show device pages without SteamVR"; the window must start after the driver (it does when opened automatically). |
| Window keeps logging `xrizer ... Unsupported application type: Overlay` | Harmless: the in-headset overlay isn't supported. |
| `dlopen failed` / `Init -> ` not 0 in the host log | Standable changed its driver. Check for an update of this repo, or open an issue with the log. |

## Extras (not needed for Standable)

- `extras/slimevr-steam-launch.sh`: Steam launch option for SlimeVR that drops the `--enable-features=Vulkan` flag from SlimeVR's `launch.sh`, for setups (seen on NVIDIA + Wayland) where SlimeVR's window stays white. Set SlimeVR's launch option to `/path/to/standable-wivrn-host/extras/slimevr-steam-launch.sh %command%`. If Steam itself was started from a shell that has `ELECTRON_RUN_AS_NODE` set, prefix it with `env -u ELECTRON_RUN_AS_NODE `. Details in the script.

## Repository layout

| Path | What |
| --- | --- |
| `host/` | `standable-host` (C++, one file): the OpenVR driver host |
| `proxy/` | `slimevr-wivrn-proxy.py` (WiVRn ↔ SlimeVR proxy) and `slimevr_proxy_standable.py` (the Standable link) |
| `scripts/` | `standable-host-run.sh` (service entry point), `standable-gui.sh` (settings window), `common.sh` |
| `systemd/` | unit and menu-entry templates used by `install.sh` |
| `extras/` | optional, unrelated fixes (SlimeVR launch wrapper) |
| `tools/` | development helpers: decode proxy captures, replay them through the host offline, list SlimeVR's trackers |
| `docs/how-it-works.md` | design and findings |

## License

MIT, see [LICENSE](LICENSE). Standable, SlimeVR, WiVRn, SteamVR and OpenVR belong to their respective owners.
