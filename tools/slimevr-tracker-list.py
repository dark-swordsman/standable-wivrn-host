#!/usr/bin/env python3
"""Ask a running SlimeVR server for its tracker list (read-only).

Connects its own client to SlimeVR's SolarXR socket (SlimeVRRpc), sends one
PollDataFeed asking for tracker info + position, prints the reply and exits.
Doesn't touch WiVRn's connection (which goes through slimevr-wivrn-proxy).

  slimevr-tracker-list.py [SOCKET]
"""
import os, socket, struct, sys

import flatbuffers

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import importlib.util
spec = importlib.util.spec_from_file_location("dc", os.path.join(os.path.dirname(os.path.abspath(__file__)), "decode-capture.py"))
dc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dc)


def build_poll():
    b = flatbuffers.Builder(256)
    # TrackerDataMask {info, status, rotation, position}  (slots 0..3)
    def tracker_mask():
        b.StartObject(13)
        b.PrependBoolSlot(0, True, False)
        b.PrependBoolSlot(1, True, False)
        b.PrependBoolSlot(2, True, False)
        b.PrependBoolSlot(3, True, False)
        return b.EndObject()
    synth_mask = tracker_mask()
    dev_tracker_mask = tracker_mask()
    # DeviceDataMask {tracker_data (0), device_data (1)}
    b.StartObject(2)
    b.PrependUOffsetTRelativeSlot(0, dev_tracker_mask, 0)
    b.PrependBoolSlot(1, True, False)
    dev_mask = b.EndObject()
    # DataFeedConfig {minimum_time_since_last(0), data_mask(1), synthetic_trackers_mask(2), bone_mask(3)}
    b.StartObject(6)
    b.PrependUOffsetTRelativeSlot(1, dev_mask, 0)
    b.PrependUOffsetTRelativeSlot(2, synth_mask, 0)
    b.PrependBoolSlot(3, True, False)
    cfg = b.EndObject()
    # PollDataFeed {config(0)}
    b.StartObject(1)
    b.PrependUOffsetTRelativeSlot(0, cfg, 0)
    poll = b.EndObject()
    # DataFeedMessageHeader {message_type(0)=PollDataFeed(1), message(1)}
    b.StartObject(2)
    b.PrependUint8Slot(0, 1, 0)
    b.PrependUOffsetTRelativeSlot(1, poll, 0)
    hdr = b.EndObject()
    b.StartVector(4, 1, 4)
    b.PrependUOffsetTRelative(hdr)
    vec = b.EndVector()
    # MessageBundle {data_feed_msgs(0)}
    b.StartObject(3)
    b.PrependUOffsetTRelativeSlot(0, vec, 0)
    bundle = b.EndObject()
    b.Finish(bundle)
    return bytes(b.Output())


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else None
    candidates = [path] if path else [f"/run/user/{os.getuid()}/SlimeVRRpc",
                                      os.path.expanduser("~/.local/share/dev.slimevr.SlimeVR/SlimeVRRpc")]
    s = None
    for c in candidates:
        try:
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            s.connect(c)
            print("connected to", c)
            break
        except OSError:
            s = None
    if s is None:
        sys.exit("SlimeVR socket not found")
    body = build_poll()
    s.sendall(struct.pack("<I", len(body) + 4) + body)
    s.settimeout(3)
    buf = b""
    while True:
        try:
            chunk = s.recv(65536)
        except socket.timeout:
            break
        if not chunk:
            break
        buf += chunk
        if len(buf) >= 4 and len(buf) >= struct.unpack_from("<I", buf)[0]:
            break
    n = struct.unpack_from("<I", buf)[0]
    for rec in dc.decode_bundle(buf[4:n]):
        if rec["kind"] != "DataFeedUpdate":
            print(rec); continue
        print("synthetic trackers:")
        for t in rec["trackers"]:
            print(f"  dev={t['dev']} num={t['num']} part={dc.BODY_PART.get(t['part'], t['part'])} name={t['name']!r} pos={dc.fmt3(t['pos'])}")
        print("devices:")
        for d in rec["devices"]:
            print(f"  id={d['id']} name={d['name']!r}")
            for t in d["trackers"]:
                print(f"    dev={t['dev']} num={t['num']} part={dc.BODY_PART.get(t['part'], t['part'])} name={t['name']!r} pos={dc.fmt3(t['pos'])}")
        print("bones:", ", ".join(dc.BODY_PART.get(b["part"], str(b["part"])) for b in rec["bones"]))
    s.close()


if __name__ == "__main__":
    main()
