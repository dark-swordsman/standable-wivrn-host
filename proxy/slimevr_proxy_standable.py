"""Standable link for slimevr-wivrn-proxy (see README.md and docs/how-it-works.md).

While standable-host is connected to the proxy's link socket:
  - the proxy sends it the headset/controller poses (WiVRn -> SlimeVR feeder
    messages) and SlimeVR's computed body trackers (SlimeVR -> WiVRn data feed),
  - standable-host returns Standable's 8 proxy tracker poses,
  - the proxy overwrites SlimeVR's hip/chest/knee/foot/elbow tracker poses in the
    data feed with Standable's before WiVRn sees them. WiVRn (and VRChat through
    it) then sees only Standable's trackers in those roles.
When the host is not connected, or its poses are stale, frames pass unchanged.
Any decoding problem also passes the frame unchanged.

Link socket: $XDG_RUNTIME_DIR/standable-host.sock (the proxy listens).
Records both ways: 40 bytes,
  uint64 t_ns | uint8 key | 3 pad | float32 px py pz | float32 qx qy qz qw
Proxy -> host keys: 0 HMD, 1 left, 2 right controller; 10 hip, 11 chest,
  12/13 left/right knee, 14/15 left/right foot, 16/17 left/right elbow.
Host -> proxy keys: 20 Hips, 21 Chest, 22/23 Elbow L/R, 24/25 Knee L/R, 26/27 Foot L/R.
"""
import asyncio, os, struct, time

REC = struct.Struct("<QB3x3f4f")
RUNTIME = os.environ.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
LINK_PATH = os.environ.get("STANDABLE_LINK_PATH", os.path.join(RUNTIME, "standable-host.sock"))
SEND_MIN_DT_NS = 4_000_000      # ~250 Hz per key to the host
STALE_NS = 250_000_000          # host poses older than this are ignored

# SolarXR BodyPart values
HIP, UPPER_CHEST, L_UPPER_LEG, R_UPPER_LEG, L_FOOT, R_FOOT, L_UPPER_ARM, R_UPPER_ARM = 5, 22, 6, 7, 10, 11, 16, 17
PART_IN = {HIP: 10, UPPER_CHEST: 11, L_UPPER_LEG: 12, R_UPPER_LEG: 13, L_FOOT: 14, R_FOOT: 15, L_UPPER_ARM: 16, R_UPPER_ARM: 17}
PART_OUT = {HIP: 20, UPPER_CHEST: 21, L_UPPER_ARM: 22, R_UPPER_ARM: 23, L_UPPER_LEG: 24, R_UPPER_LEG: 25, L_FOOT: 26, R_FOOT: 27}
# Fallback labels for SlimeVR's computed trackers by tracker_num (as SlimeVR reported them in testing),
# used until the startup poll reply (which carries info.body_part) has been seen.
DEFAULT_NUM_PART = {3: HIP, 2: UPPER_CHEST, 4: L_UPPER_LEG, 5: R_UPPER_LEG, 6: L_FOOT, 7: R_FOOT, 8: L_UPPER_ARM, 9: R_UPPER_ARM}
BRIDGE_KEYS = {0: 0, 1: 1, 3: 2}   # feeder tracker id -> key (HMD, left, right controller)

_u8 = struct.Struct("<B").unpack_from
_u16 = struct.Struct("<H").unpack_from
_i32 = struct.Struct("<i").unpack_from
_u32 = struct.Struct("<I").unpack_from
_f3 = struct.Struct("<3f")
_f4 = struct.Struct("<4f")


# ---------------------------------------------------------------- flatbuffers, by hand
def _field(b, t, slot):
    """Offset of field `slot` in table at t (absolute), or 0 if absent."""
    vt = t - _i32(b, t)[0]
    vlen = _u16(b, vt)[0]
    o = 4 + 2 * slot
    if o >= vlen:
        return 0
    off = _u16(b, vt + o)[0]
    return t + off if off else 0


def _table(b, at):
    return at + _u32(b, at)[0]


def _vector(b, at):
    v = at + _u32(b, at)[0]
    n = _u32(b, v)[0]
    return [(v + 4 + 4 * k) + _u32(b, v + 4 + 4 * k)[0] for k in range(n)]


def synthetic_trackers(b, base):
    """Yield (num, part_or_None, rot_off, pos_off) for computed trackers (no device id)
    in every DataFeedUpdate of the MessageBundle starting at b[base:]."""
    root = base + _u32(b, base)[0]
    f = _field(b, root, 0)
    if not f:
        return
    for hdr in _vector(b, f):
        tf = _field(b, hdr, 0)
        if not tf or _u8(b, tf)[0] != 3:          # DataFeedUpdate
            continue
        mf = _field(b, hdr, 1)
        if not mf:
            continue
        upd = _table(b, mf)
        sf = _field(b, upd, 1)                     # synthetic_trackers
        if not sf:
            continue
        for td in _vector(b, sf):
            idf = _field(b, td, 0)
            if not idf:
                continue
            tid = _table(b, idf)
            if _field(b, tid, 0):                  # has device_id: feeder loopback
                continue
            nf = _field(b, tid, 1)
            num = _u8(b, nf)[0] if nf else 0
            part = None
            inf = _field(b, td, 1)
            if inf:
                bp = _field(b, _table(b, inf), 1)
                if bp:
                    part = _u8(b, bp)[0]
            yield num, part, _field(b, td, 3), _field(b, td, 4)


# ---------------------------------------------------------------- protobuf, by hand
def _varint(b, i):
    v = s = 0
    while True:
        c = b[i]; i += 1
        v |= (c & 0x7F) << s
        if not c & 0x80:
            return v, i
        s += 7


def bridge_position(body):
    """(tracker_id, (x,y,z), (qx,qy,qz,qw)) for a Position message, else None."""
    if not body or body[0] != 0x0A:                # field 1 (position), length-delimited
        return None
    n, i = _varint(body, 1)
    end = i + n
    vals = {}
    while i < end:
        key, i = _varint(body, i)
        f, wt = key >> 3, key & 7
        if wt == 0:
            v, i = _varint(body, i)
        elif wt == 5:
            v = struct.unpack_from("<f", body, i)[0]; i += 4
        elif wt == 2:
            ln, i = _varint(body, i); i += ln; continue
        else:
            return None
        vals[f] = v
    return (vals.get(1, 0), (vals.get(2, 0.0), vals.get(3, 0.0), vals.get(4, 0.0)),
            (vals.get(5, 0.0), vals.get(6, 0.0), vals.get(7, 0.0), vals.get(8, 1.0)))


# ---------------------------------------------------------------- the link
class StandableLink:
    def __init__(self, log):
        self.log = log
        self.writer = None
        self.out = {}            # key -> (t_ns, pos, rot)
        self.last_sent = {}
        self.num_part = dict(DEFAULT_NUM_PART)
        self.rewritten = 0
        self.server = None

    async def start(self):
        if os.path.exists(LINK_PATH):
            os.unlink(LINK_PATH)
        self.server = await asyncio.start_unix_server(self._handle, LINK_PATH)
        self.log(f"standable link: listening on {LINK_PATH}")

    def close(self):
        if self.server:
            self.server.close()
        try:
            os.unlink(LINK_PATH)
        except FileNotFoundError:
            pass

    async def _handle(self, reader, writer):
        if self.writer is not None:
            self.log("standable link: second host refused")
            writer.close()
            return
        self.writer = writer
        self.out.clear()
        self.rewritten = 0
        self.log("standable link: host connected, rewriting body trackers while its poses are fresh")
        try:
            while True:
                rec = await reader.readexactly(REC.size)
                _, key, px, py, pz, qx, qy, qz, qw = REC.unpack(rec)
                self.out[key] = (time.monotonic_ns(), (px, py, pz), (qx, qy, qz, qw))
        except (asyncio.IncompleteReadError, ConnectionError, OSError):
            pass
        finally:
            self.writer = None
            self.out.clear()
            writer.close()
            self.log(f"standable link: host disconnected (rewrote {self.rewritten} frames); passing SlimeVR through")

    def _send(self, key, pos, rot):
        w = self.writer
        if w is None:
            return
        now = time.monotonic_ns()
        if now - self.last_sent.get(key, 0) < SEND_MIN_DT_NS:
            return
        self.last_sent[key] = now
        try:
            if w.transport.get_write_buffer_size() < 65536:   # drop rather than queue if the host stalls
                w.write(REC.pack(now, key, *pos, *rot))
        except Exception:
            pass

    def on_wivrn_frame(self, frame):
        """WiVRn -> SlimeVR on SlimeVRInput: forward feeder poses to the host."""
        if self.writer is None:
            return
        try:
            p = bridge_position(frame[4:])
        except Exception:
            return
        if p and p[0] in BRIDGE_KEYS:
            self._send(BRIDGE_KEYS[p[0]], p[1], p[2])

    def on_slimevr_frame(self, frame):
        """SlimeVR -> WiVRn on SlimeVRRpc: learn labels, feed the host, rewrite poses.
        Returns the frame to pass on (the same object if unchanged)."""
        try:
            items = list(synthetic_trackers(frame, 4))
        except Exception:
            return frame
        if not items:
            return frame
        for num, part, _, _ in items:
            if part is not None and self.num_part.get(num) != part:
                self.num_part[num] = part
        if self.writer is None:
            return frame
        now = time.monotonic_ns()
        out = None
        for num, _, rot_off, pos_off in items:
            part = self.num_part.get(num)
            if part is None:
                continue
            if rot_off and pos_off:
                in_key = PART_IN.get(part)
                if in_key is not None:
                    self._send(in_key, _f3.unpack_from(frame, pos_off), _f4.unpack_from(frame, rot_off))
            o = self.out.get(PART_OUT.get(part))
            if o is None or now - o[0] > STALE_NS or not (rot_off and pos_off):
                continue
            if out is None:
                out = bytearray(frame)
            _f3.pack_into(out, pos_off, *o[1])
            _f4.pack_into(out, rot_off, *o[2])
        if out is None:
            return frame
        self.rewritten += 1
        return bytes(out)
