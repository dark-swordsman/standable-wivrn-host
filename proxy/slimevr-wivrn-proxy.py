#!/usr/bin/env python3
"""Keep WiVRn connected to SlimeVR across SlimeVR restarts.

WiVRn's SolarXR driver (Monado drivers/solarxr) connects to SlimeVR's two unix
sockets once, when wivrn-server starts, and never reconnects. This proxy sits in
between so SlimeVR can be restarted while WiVRn keeps running:

  wivrn-server (flatpak)                     proxy                        SlimeVR
  $XDG_RUNTIME_DIR/.flatpak/dev.slimevr.SlimeVR/xdg-run/SlimeVRRpc   ->  .../SlimeVRRpc
  $XDG_RUNTIME_DIR/.flatpak/dev.slimevr.SlimeVR/xdg-run/SlimeVRInput ->  .../SlimeVRInput

WiVRn looks for the sockets in $XDG_RUNTIME_DIR first, then in that ".flatpak"
folder (meant for a SlimeVR flatpak), then in SlimeVR's data folder. The
$XDG_RUNTIME_DIR entries are hidden from the WiVRn sandbox with a flatpak override
(see README.md, "WiVRn Flatpak override"), so it always lands on the proxy. SlimeVR
itself listens in $XDG_RUNTIME_DIR or in ~/.local/share/dev.slimevr.SlimeVR,
depending on how it was started; the proxy tries both.

Framing on both sockets: 4-byte little-endian length (including itself) + body.
Only whole frames are passed to WiVRn, so a SlimeVR exit mid-frame can't corrupt
its stream. While SlimeVR is down, WiVRn's side stays open and silent (body
tracking freezes). When SlimeVR comes back, the proxy replays what WiVRn sent at
startup, so SlimeVR sees the same client again:

  SlimeVRRpc:   every frame WiVRn sent (its settings request and StartDataFeed);
                it sends nothing after startup. Capped at RPC_LOG_MAX frames.
  SlimeVRInput: the latest TrackerAdded, TrackerStatus and Battery message per
                feeder tracker (HMD, controllers). Pose frames are not replayed.

Standable: while standable-host is connected to $XDG_RUNTIME_DIR/standable-host.sock,
SlimeVR's body tracker poses are replaced with Standable's before WiVRn sees them
(slimevr_proxy_standable.py; off whenever the host isn't running).
"""
import asyncio, os, signal, struct, sys, time

from slimevr_proxy_standable import StandableLink

RUNTIME = os.environ.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
# Overridable for testing
LISTEN_DIR = os.environ.get("PROXY_LISTEN_DIR", os.path.join(RUNTIME, ".flatpak/dev.slimevr.SlimeVR/xdg-run"))
UPSTREAM_DIRS = os.environ.get(
    "PROXY_UPSTREAM_DIRS", f"{RUNTIME}:{os.path.expanduser('~/.local/share/dev.slimevr.SlimeVR')}").split(":")
NAMES = ("SlimeVRRpc", "SlimeVRInput")
RETRY_S = 0.5
RPC_LOG_MAX = 256
MAX_FRAME = 0x100000

# Capture (debugging; tools/decode-capture.py reads the files): while the flag
# file exists, every frame is appended to CAPTURE_DIR/<time>-<socket>.cap. Record:
# 8-byte LE monotonic ns, 1 byte direction (b"W" WiVRn->SlimeVR, b"S" SlimeVR->WiVRn,
# b"R" state replayed/recorded before capture started), then the frame as-is (it
# starts with its own 4-byte length). Turns itself off after CAPTURE_MAX_S or
# CAPTURE_MAX_BYTES per file.
CAPTURE_FLAG = os.path.join(RUNTIME, "slimevr-wivrn-proxy.capture")
CAPTURE_DIR = os.path.expanduser("~/.local/state/slimevr-wivrn-proxy/captures")
CAPTURE_MAX_S = 900
CAPTURE_MAX_BYTES = 512 * 1024 * 1024

# ProtobufMessage field tags (SlimeVR driver protocol) on SlimeVRInput
TAG_TRACKER_ADDED, TAG_TRACKER_STATUS, TAG_BATTERY = 0x1A, 0x22, 0x2A


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


def varint(buf, i):
    v = shift = 0
    while i < len(buf):
        b = buf[i]; i += 1
        v |= (b & 0x7F) << shift
        if not b & 0x80:
            return v, i
        shift += 7
    raise ValueError("truncated varint")


def input_key(body):
    """(tag, tracker_id) for messages worth replaying on SlimeVRInput, else None."""
    if not body or body[0] not in (TAG_TRACKER_ADDED, TAG_TRACKER_STATUS, TAG_BATTERY):
        return None
    try:
        _, i = varint(body, 1)              # length of the inner message
        if i >= len(body) or body[i] != 0x08:  # field 1 (tracker_id), varint
            return None
        tid, _ = varint(body, i + 1)
    except ValueError:
        return None
    return body[0], tid


async def read_frame(reader):
    head = await reader.readexactly(4)
    (n,) = struct.unpack("<I", head)
    if n < 4 or n > MAX_FRAME:
        raise ValueError(f"bad frame length {n}")
    return head + await reader.readexactly(n - 4)


async def connect_upstream(name):
    for d in UPSTREAM_DIRS:
        path = os.path.join(d, name)
        try:
            return (*await asyncio.open_unix_connection(path), path)
        except OSError:
            continue
    return None


class Capture:
    """Optional frame capture for one session, switched by CAPTURE_FLAG at runtime."""

    def __init__(self, session):
        self.session = session
        self.f = None
        self.started = 0.0
        self.bytes = 0
        self.stopped_flag_mtime = None  # don't restart on a flag we auto-stopped

    def poll(self):
        try:
            mtime = os.stat(CAPTURE_FLAG).st_mtime
        except FileNotFoundError:
            mtime = None
            self.stopped_flag_mtime = None
        if mtime is not None and self.f is None and mtime != self.stopped_flag_mtime:
            self.start()
        elif self.f is not None and (mtime is None or time.monotonic() - self.started > CAPTURE_MAX_S):
            self.stop("flag removed" if mtime is None else "time limit")
            self.stopped_flag_mtime = mtime

    def start(self):
        os.makedirs(CAPTURE_DIR, exist_ok=True)
        path = os.path.join(CAPTURE_DIR, f"{time.strftime('%Y%m%d-%H%M%S')}-{self.session.name}.cap")
        self.f = open(path, "ab", buffering=1 << 20)
        self.started, self.bytes = time.monotonic(), 0
        for frame in self.session.replay():
            self.write(b"R", frame)
        log(f"{self.session.name}: capture started -> {path}")

    def stop(self, why):
        self.f.close()
        self.f = None
        log(f"{self.session.name}: capture stopped ({why}, {self.bytes} bytes)")

    def write(self, direction, frame):
        if self.f is None:
            return
        self.f.write(struct.pack("<Q", time.monotonic_ns()) + direction + frame)
        self.bytes += 9 + len(frame)
        if self.bytes > CAPTURE_MAX_BYTES:
            self.stop("size limit")
            try:
                self.stopped_flag_mtime = os.stat(CAPTURE_FLAG).st_mtime
            except FileNotFoundError:
                pass

    async def watch(self):
        while True:
            self.poll()
            await asyncio.sleep(1)


class Session:
    """One WiVRn connection on one socket, outliving any number of SlimeVR connections."""

    def __init__(self, name, creader, cwriter, link):
        self.name, self.creader, self.cwriter, self.link = name, creader, cwriter, link
        self.rpc_log = []        # SlimeVRRpc: frames to replay, in order
        self.input_state = {}    # SlimeVRInput: (tag, id) -> latest frame, insertion-ordered
        self.up = None           # current upstream writer
        self.connected = asyncio.Event()
        self.capture = Capture(self)

    def record(self, frame):
        if self.name == "SlimeVRRpc":
            if len(self.rpc_log) < RPC_LOG_MAX:
                self.rpc_log.append(frame)
        else:
            key = input_key(frame[4:])
            if key:
                self.input_state[key] = frame

    def replay(self):
        if self.name == "SlimeVRRpc":
            return list(self.rpc_log)
        added = [f for (t, _), f in self.input_state.items() if t == TAG_TRACKER_ADDED]
        rest = [f for (t, _), f in self.input_state.items() if t != TAG_TRACKER_ADDED]
        return added + rest

    async def client_to_up(self):
        while True:
            frame = await read_frame(self.creader)
            self.record(frame)
            self.capture.write(b"W", frame)
            if self.name == "SlimeVRInput":
                self.link.on_wivrn_frame(frame)
            up = self.up
            if up is not None:
                try:
                    up.write(frame)
                    await up.drain()
                except (ConnectionError, OSError):
                    pass  # upstream loop notices and reconnects

    async def upstream_loop(self):
        first = True
        while True:
            conn = await connect_upstream(self.name)
            if conn is None:
                await asyncio.sleep(RETRY_S)
                continue
            ureader, uwriter, path = conn
            try:
                frames = self.replay()
                for f in frames:
                    uwriter.write(f)
                self.up = uwriter  # before any await, so no WiVRn frame falls between replay and forwarding
                await uwriter.drain()
                log(f"{self.name}: {'connected' if first else 'reconnected'} to {path}"
                    + (f", replayed {len(frames)} frames" if frames else ""))
                first = False
                while True:
                    frame = await read_frame(ureader)
                    self.capture.write(b"S", frame)
                    if self.name == "SlimeVRRpc":
                        frame = self.link.on_slimevr_frame(frame)
                    self.cwriter.write(frame)
                    await self.cwriter.drain()
            except (asyncio.IncompleteReadError, ConnectionError, OSError, ValueError) as e:
                if self.cwriter.is_closing():
                    raise
                log(f"{self.name}: SlimeVR side lost ({type(e).__name__}), waiting for it")
            finally:
                self.up = None
                uwriter.close()
            await asyncio.sleep(RETRY_S)

    async def run(self):
        log(f"{self.name}: WiVRn connected")
        tasks = [asyncio.create_task(self.client_to_up()), asyncio.create_task(self.upstream_loop())]
        watcher = asyncio.create_task(self.capture.watch())
        try:
            # The session ends when WiVRn's side closes (client_to_up raises).
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for t in done:
                if t.exception() and not isinstance(t.exception(), (asyncio.IncompleteReadError, ConnectionError)):
                    log(f"{self.name}: session error: {t.exception()!r}")
        finally:
            for t in tasks:
                t.cancel()
            watcher.cancel()
            if self.capture.f is not None:
                self.capture.stop("WiVRn disconnected")
            self.cwriter.close()
            log(f"{self.name}: WiVRn disconnected")


async def main():
    os.makedirs(LISTEN_DIR, exist_ok=True)
    link = StandableLink(log)
    await link.start()
    servers = []
    for name in NAMES:
        path = os.path.join(LISTEN_DIR, name)
        if os.path.exists(path):
            os.unlink(path)

        async def handle(r, w, name=name):
            await Session(name, r, w, link).run()

        servers.append(await asyncio.start_unix_server(handle, path))
        log(f"listening on {path}")
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for s in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(s, stop.set)
    await stop.wait()
    for s in servers:
        s.close()
    link.close()
    for name in NAMES:
        try:
            os.unlink(os.path.join(LISTEN_DIR, name))
        except FileNotFoundError:
            pass


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
