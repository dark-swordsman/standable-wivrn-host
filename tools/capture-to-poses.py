#!/usr/bin/env python3
"""Convert a slimevr-wivrn-proxy capture pair into a standable-host pose stream.

  capture-to-poses.py CAPTURE_PREFIX OUT.poses [--rate HZ]

CAPTURE_PREFIX is the path without "-SlimeVRRpc.cap"/"-SlimeVRInput.cap".

Pose stream format (also what standable-host reads on stdin): 40-byte records,
  uint64 t_ns (monotonic, informational) | uint8 key | 3 pad | float32 px py pz | float32 qx qy qz qw
Keys: 0 HMD, 1 left controller, 2 right controller (from WiVRn's feeder messages),
10 hip, 11 chest, 12 left knee, 13 right knee, 14 left foot, 15 right foot,
16 left elbow, 17 right elbow (SlimeVR's computed trackers).
"""
import importlib.util, os, struct, sys

spec = importlib.util.spec_from_file_location("dc", os.path.join(os.path.dirname(os.path.abspath(__file__)), "decode-capture.py"))
dc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dc)

BRIDGE_KEYS = {0: 0, 1: 1, 3: 2}
PART_KEYS = {"HIP": 10, "UPPER_CHEST": 11, "LEFT_UPPER_LEG": 12, "RIGHT_UPPER_LEG": 13, "LEFT_FOOT": 14,
             "RIGHT_FOOT": 15, "LEFT_UPPER_ARM": 16, "RIGHT_UPPER_ARM": 17}
REC = struct.Struct("<QB3x3f4f")


def main():
    args = sys.argv[1:]
    rate = 250.0
    if "--rate" in args:
        i = args.index("--rate"); rate = float(args[i + 1]); del args[i:i + 2]
    if len(args) != 2:
        print(__doc__); sys.exit(2)
    prefix, out = args
    min_dt = int(1e9 / rate)
    events = []
    last = {}

    def add(t, key, pos, rot):
        if t - last.get(key, -10**18) < min_dt:
            return
        last[key] = t
        events.append((t, key, pos, rot))

    for t, d, body in dc.read_records(prefix + "-SlimeVRInput.cap"):
        if d != "W":
            continue
        try:
            for r in dc.decode_bridge(body):
                if r["kind"] == "Position" and r["id"] in BRIDGE_KEYS:
                    add(t, BRIDGE_KEYS[r["id"]], r["pos"], r["rot"])
        except Exception:
            pass
    for t, d, body in dc.read_records(prefix + "-SlimeVRRpc.cap"):
        if d != "S":
            continue
        try:
            for r in dc.decode_bundle(body):
                for tr in r.get("trackers", []):
                    if tr["dev"] != 0 or not tr["pos"] or not tr["rot"]:
                        continue
                    key = PART_KEYS.get(dc.BODY_PART.get(tr["part"]))
                    if key is not None:
                        add(t, key, tr["pos"], tr["rot"])
        except Exception:
            pass
    events.sort(key=lambda e: e[0])
    with open(out, "wb") as f:
        for t, key, pos, rot in events:
            f.write(REC.pack(t, key, *pos, *rot))
    print(f"{len(events)} records, {(events[-1][0] - events[0][0]) / 1e9:.1f} s -> {out}")


if __name__ == "__main__":
    main()
