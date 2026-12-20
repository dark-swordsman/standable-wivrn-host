# How it works

Notes for anyone who wants to understand, fix or extend this. Everything about Standable here was learned from its Linux beta driver (v3.1.0 BETA 3, Steam build 26843454) by watching what it asks for; none of it is documented by Standable and any of it can change.

## Pieces

```
SlimeVR ──SlimeVRRpc (SolarXR data feed)──► proxy ──rewritten feed──► WiVRn ──► xrizer ──► VRChat
   ▲                                          │  ▲
   └──── SlimeVRInput (headset/controllers) ◄─┘  │ Standable's 8 proxy poses
                                              ▼  │   (link socket, $XDG_RUNTIME_DIR/standable-host.sock)
                                        standable-host
                                        loads driver_standable.so
```

### standable-host (`host/src/main.cpp`)

A minimal stand-in for SteamVR's `vrserver`, as far as one driver is concerned:

- `dlopen`s `bin/linux64/driver_standable.so` from Standable's install, calls `HmdDriverFactory("IServerTrackedDeviceProvider_004")`, then `Init()` with a driver context.
- The driver asks for only `IVRServerDriverHost_006`, `IVRSettings_003`, `IVRProperties_001`, `IVRDriverLog_001`, `IVRDriverManager_001` and `IVRResources_001` (never `IVRDriverInput`). The host serves these: an in-memory settings store, a property store keyed by container handle, device registration, and logging (`driver log:` lines).
- Devices 0–2 are the headset and controllers (as SteamVR orders them), devices 3–10 are SlimeVR's trackers, named the way SlimeVR's SteamVR driver names them (`human://WAIST`, `human://CHEST`, `human://LEFT_KNEE`, `human://RIGHT_KNEE`, `human://LEFT_FOOT`, `human://RIGHT_FOOT`, `human://LEFT_ELBOW`, `human://RIGHT_ELBOW`). Their poses come from the proxy.
- Standable reads devices through `GetRawTrackedDevicePoses` plus a few properties (device class, serial). About 3 s after `Init` it scans for devices **once** and registers them in its Device Manager, then adds its own 8 trackers (`Hips`, `Chest`, `Elbow Left/Right`, `Knee Left/Right`, `Foot Left/Right`, class GenericTracker, vive tracker input profile). That's why the host waits for headset and controller poses before loading the driver.
- **The proxy feature**: Standable hooks `IVRServerDriverHost::TrackedDevicePoseUpdated` by patching the host's vtable (`DetourTrackedDevicePoseUpdated` in its symbols, log line "[Hook Manager] Hook SUCCESSFUL"). Under SteamVR that's how it sees other drivers' tracker poses (SlimeVR's) and keeps them from apps. The host pushes the SlimeVR poses each frame through a real virtual call so the detour sees them, as SlimeVR's driver would. (The detour passes them on with offsets applied; the host simply never forwards them anywhere.)
- Standable's own tracker poses arrive in the host's `TrackedDevicePoseUpdated`; the host converts them to world space (WorldFromDriver · pose · DriverFromHead) and sends them to the proxy.
- `RunFrame()` at ~90 Hz.
- The driver calls the Steam API (`SteamAppId=2370570`, Steam client running); without it, "[SteamAuth]" fails and tracking freezes. Its bundled OpenVR client library would find and start SteamVR, so the run script points `VR_OVERRIDE` at an empty folder.
- On start the driver rewrites `saves/settings.json` and `saves/bind_offsets.json` (v3.1 format, offsets per device serial).
- It also talks to VRChat by itself: OSCQuery/OSC (avatar changes, auto-calibration) and, when needed, OSC/IK settings in VRChat's Proton registry.

### The settings window

`Standable.exe` (Windows, under Proton) uses Windows named pipes. On Linux the native driver implements its "named pipes" as **TCP on 127.0.0.1**, with the port derived from the pipe name (`communication_detail::makeTcpReceiver`, `trySendTcp`). A Proton process shares the host network, so the window reaches the driver directly. Handshake in the log: `[DeviceProvider PipeServer] Received: InitRequest`, then `Sent: UsingFLOOR`, `SteamUser`, `AuthPassed`, `Avatar ID`, `DM_Refresh`. The window must start after the driver is up.

`scripts/standable-gui.sh` runs `proton run Standable.exe` with Standable's prefix and `SteamAppId`, outside Steam's Play button (which would try to start SteamVR).

### The proxy (`proxy/`)

WiVRn's SlimeVR support (Monado's `solarxr` driver) connects to two unix sockets once, at WiVRn start:

- `SlimeVRRpc`: SolarXR (flatbuffers). WiVRn polls once for the tracker list (`PollDataFeed`, reply carries each tracker's `info.body_part`), then subscribes (`StartDataFeed`) to synthetic trackers (rotation + position) and bones. SlimeVR then sends `DataFeedUpdate` at ~450 Hz. WiVRn publishes SlimeVR's *computed* trackers (no device id) as generic trackers in roles by body part; trackers with a device id are WiVRn's own devices echoed back and are ignored.
- `SlimeVRInput`: SlimeVR's driver bridge protocol (protobuf). WiVRn's "feeder" announces its headset and controllers and sends their `Position` at ~475 Hz each.

The proxy sits on the path where WiVRn looks second (the SlimeVR-Flatpak folder) and forwards to SlimeVR's real sockets, keeping WiVRn's side open across SlimeVR restarts (it replays WiVRn's startup messages to the new SlimeVR).

The Standable link (`slimevr_proxy_standable.py`):

- sends the host the feeder poses (keys 0–2) and SlimeVR's computed hip/chest/knee/foot/elbow trackers (keys 10–17), at most ~250 Hz each;
- receives Standable's 8 poses (keys 20–27);
- in each `DataFeedUpdate`, overwrites the computed tracker's rotation and position **in place** (they are fixed-size structs in the flatbuffer) with Standable's for the same body part, if the host's pose is under 250 ms old. Mapping: hip→Hips, upper chest→Chest, upper legs→Knees, feet→Feet, upper arms→Elbows. Body-part labels come from the startup poll reply (fallback: a tracker_num map).
- If the host is gone or stale, or anything fails to parse, frames pass unchanged.

Cost: ~0.03 ms per frame in Python.

Link record format (both ways, 40 bytes): `uint64 t_ns | uint8 key | 3 pad | float32 px py pz | float32 qx qy qz qw`.

## Capture and offline replay (development)

- While `$XDG_RUNTIME_DIR/slimevr-wivrn-proxy.capture` exists, the proxy appends every frame on both sockets to `~/.local/state/slimevr-wivrn-proxy/captures/<time>-<socket>.cap` (record: 8-byte monotonic ns, direction byte `W`/`S`/`R`, the frame). It stops itself after 15 min or 512 MB.
- `tools/decode-capture.py summary|dump|poses FILE.cap` decodes them (needs the Python `flatbuffers` package).
- `tools/capture-to-poses.py PREFIX OUT.poses` turns a capture pair into a pose stream; `tools/play-poses.py OUT.poses | host/standable-host --driver-dir DIR --pose-stdin --csv out.csv` replays a session through Standable without VR. Point `--driver-dir` at a copy of Standable's folder (symlink everything except `saves/`, copy that), because the driver rewrites its saves on start.
- The host derives linear and angular velocities from successive poses (the pose stream has none; Standable uses them for double tap and seat estimation), and also passes headset/controller poses through `TrackedDevicePoseUpdated`, which Standable hooks ("Calibrate Floor/Bed at Controller" needs that).
- `--status-file` takes `<key> <0|1>` lines from `scripts/slimevr-tracker-status.py`; lost keys, and keys without a pose for 0.5 s, go to Standable as invalid poses.
- `tools/slimevr-tracker-list.py` asks a running SlimeVR for its tracker list over its own socket (read-only).

## Known gaps

- Floor: Standable reads SteamVR's chaperone file and moves SteamVR's floor on calibration; neither exists here, so the host applies floor and bed calibration as a shift of input heights (`--floor-file`). Standable's floor state messages (`UsingBED`/`UsingFLOOR`) switch the bed shift on and off.
- The in-headset overlay of Standable's window isn't supported (xrizer doesn't do overlay apps).
- Only the Flatpak WiVRn + native SlimeVR layout has been tested.
