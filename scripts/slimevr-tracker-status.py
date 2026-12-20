#!/usr/bin/env python3
"""Tell standable-host which of SlimeVR's body trackers are really tracking.

SlimeVR keeps its computed hip/chest/knee/foot/elbow trackers at status OK even when
the physical trackers behind them are switched off: they hang under the headset in a
frozen pose, so Standable never falls back to estimation. This helper watches the
physical trackers over SolarXR (ws://localhost:21110)
and writes, about 10 times a second, one line per standable-host input key:

    <key> <0|1>        1 = tracking, 0 = lost

to $XDG_RUNTIME_DIR/standable-host.status (atomic rename). standable-host
(--status-file) reports a lost key to Standable as an invalid pose, and ignores the
file when it is older than 2 s (this helper gone = no information = tracking).

A computed tracker counts as tracking only when a physical tracker assigned to one of
the body parts it depends on is OK/busy; otherwise it is SlimeVR's guess and lost
(trackers switched off before SlimeVR started aren't listed at all). Started and stopped by
scripts/standable-host-run.sh. Needs the Python flatbuffers and websockets packages.
"""
import os, time

import flatbuffers
from flatbuffers.table import Table
from flatbuffers import number_types as N
from websockets.sync.client import connect

URL = "ws://localhost:21110"
OUT = os.path.join(os.environ.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}"), "standable-host.status")
INTERVAL_MS = 100

# SolarXR BodyPart of physical trackers each host key depends on
CHEST, WAIST, HIP, L_UL, R_UL, L_LL, R_LL, L_FOOT, R_FOOT = 3, 4, 5, 6, 7, 8, 9, 10, 11
L_LA, R_LA, L_UA, R_UA, UPPER_CHEST = 14, 15, 16, 17, 22
DEPENDS = {
    10: {CHEST, WAIST, HIP, UPPER_CHEST},   # hip
    11: {CHEST, UPPER_CHEST, WAIST, HIP},   # chest
    12: {L_UL, L_LL}, 13: {R_UL, R_LL},     # knees
    14: {L_LL, L_FOOT}, 15: {R_LL, R_FOOT}, # feet
    16: {L_UA, L_LA}, 17: {R_UA, R_LA},     # elbows
}
GOOD = {2, 3}  # TrackerStatus OK, BUSY


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def start_feed_msg():
    b = flatbuffers.Builder(256)
    b.StartObject(13)                       # TrackerDataMask
    b.PrependBoolSlot(0, True, False)       #   info (body_part)
    b.PrependBoolSlot(1, True, False)       #   status
    tmask = b.EndObject()
    b.StartObject(2)                        # DeviceDataMask
    b.PrependUOffsetTRelativeSlot(0, tmask, 0)
    b.PrependBoolSlot(1, True, False)       #   device_data (without it the server sends tables we can't walk)
    dmask = b.EndObject()
    b.StartObject(6)                        # DataFeedConfig
    b.PrependUint16Slot(0, INTERVAL_MS, 0)
    b.PrependUOffsetTRelativeSlot(1, dmask, 0)
    cfg = b.EndObject()
    b.StartVector(4, 1, 4); b.PrependUOffsetTRelative(cfg); feeds = b.EndVector()
    b.StartObject(1)                        # StartDataFeed
    b.PrependUOffsetTRelativeSlot(0, feeds, 0)
    start = b.EndObject()
    b.StartObject(2)                        # DataFeedMessageHeader
    b.PrependUint8Slot(0, 2, 0)
    b.PrependUOffsetTRelativeSlot(1, start, 0)
    hdr = b.EndObject()
    b.StartVector(4, 1, 4); b.PrependUOffsetTRelative(hdr); msgs = b.EndVector()
    b.StartObject(3)                        # MessageBundle
    b.PrependUOffsetTRelativeSlot(0, msgs, 0)
    b.Finish(b.EndObject())
    return bytes(b.Output())


def _off(t, slot):
    return t.Offset(4 + 2 * slot)


def _table(t, slot):
    o = _off(t, slot)
    return Table(t.Bytes, t.Indirect(o + t.Pos)) if o else None


def _tables(t, slot):
    o = _off(t, slot)
    if not o:
        return []
    start, n = t.Vector(o), t.VectorLen(o)
    return [Table(t.Bytes, t.Indirect(start + 4 * i)) for i in range(n)]


def _u8(t, slot):
    o = _off(t, slot)
    return t.Get(N.Uint8Flags, o + t.Pos) if o else None


def part_status(data):
    """{body_part: set(status)} for physical trackers in a MessageBundle, or None."""
    bundle = Table(data, flatbuffers.encode.Get(N.UOffsetTFlags.packer_type, data, 0))
    found = None
    for hdr in _tables(bundle, 0):
        if _u8(hdr, 0) != 3:                # DataFeedUpdate
            continue
        upd = _table(hdr, 1)
        for dev in _tables(upd, 0):
            for td in _tables(dev, 4):
                info = _table(td, 1)
                part = _u8(info, 1) if info else None
                if not part:
                    continue
                found = found if found is not None else {}
                found.setdefault(part, set()).add(_u8(td, 2))
    return found


def keys_tracking(parts):
    out = {}
    for key, dep in DEPENDS.items():
        st = set().union(*(parts[p] for p in dep if p in parts))
        out[key] = bool(st & GOOD)
    return out


def write(keys):
    tmp = OUT + ".tmp"
    with open(tmp, "w") as f:
        f.write("".join(f"{k} {int(v)}\n" for k, v in sorted(keys.items())))
    os.replace(tmp, OUT)


def main():
    last = None
    while True:
        try:
            with connect(URL, open_timeout=5) as ws:
                log("connected to SlimeVR")
                ws.send(start_feed_msg())
                while True:
                    data = ws.recv(timeout=10)
                    if isinstance(data, str):
                        continue
                    parts = part_status(bytearray(data))
                    if parts is None:
                        continue
                    keys = keys_tracking(parts)
                    write(keys)
                    if keys != last:
                        lost = [k for k, v in sorted(keys.items()) if not v]
                        log(f"lost keys: {lost or 'none'}")
                        last = keys
        except (OSError, TimeoutError) as e:
            log(f"SlimeVR not reachable ({e.__class__.__name__}); retrying")
        except Exception as e:  # websockets errors, malformed data
            log(f"error: {e!r}; reconnecting")
        last = None
        time.sleep(2)


if __name__ == "__main__":
    main()
