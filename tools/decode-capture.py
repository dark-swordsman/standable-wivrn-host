#!/usr/bin/env python3
"""Decode slimevr-wivrn-proxy captures (see docs/how-it-works.md, "Capture").

  decode-capture.py summary FILE.cap      counts, tracker list, rates
  decode-capture.py dump FILE.cap [N]     first N decoded records (default 40)
  decode-capture.py poses FILE.cap        CSV of poses: t, source, id/part, px py pz qx qy qz qw

SlimeVRRpc frames carry a SolarXR MessageBundle (flatbuffers, decoded by hand
against SolarXR-Protocol's schema; only the fields we need). SlimeVRInput frames
carry the SlimeVR driver bridge protobuf (ProtobufMessage), decoded by hand too.
"""
import struct, sys
from collections import Counter, defaultdict

import flatbuffers
from flatbuffers.table import Table

BODY_PART = {0: "NONE", 1: "HEAD", 2: "NECK", 3: "CHEST", 4: "WAIST", 5: "HIP", 6: "LEFT_UPPER_LEG", 7: "RIGHT_UPPER_LEG",
             8: "LEFT_LOWER_LEG", 9: "RIGHT_LOWER_LEG", 10: "LEFT_FOOT", 11: "RIGHT_FOOT", 14: "LEFT_LOWER_ARM",
             15: "RIGHT_LOWER_ARM", 16: "LEFT_UPPER_ARM", 17: "RIGHT_UPPER_ARM", 18: "LEFT_HAND", 19: "RIGHT_HAND",
             20: "LEFT_SHOULDER", 21: "RIGHT_SHOULDER", 22: "UPPER_CHEST", 23: "LEFT_HIP", 24: "RIGHT_HIP"}
# SlimeVR's computed ("synthetic") trackers are device 0; the update stream carries no
# info table, so label them by tracker_num (from slimevr-tracker-list.py).
COMPUTED = {1: "HEAD", 2: "UPPER_CHEST", 3: "HIP", 4: "LEFT_UPPER_LEG", 5: "RIGHT_UPPER_LEG", 6: "LEFT_FOOT",
            7: "RIGHT_FOOT", 8: "LEFT_UPPER_ARM", 9: "RIGHT_UPPER_ARM", 10: "LEFT_HAND", 11: "RIGHT_HAND"}
DF_TYPES = {1: "PollDataFeed", 2: "StartDataFeed", 3: "DataFeedUpdate", 4: "DataFeedConfig"}


def read_records(path):
    data = open(path, "rb").read()
    i = 0
    while i + 13 <= len(data):
        t, = struct.unpack_from("<Q", data, i)
        d = data[i + 8:i + 9].decode()
        n, = struct.unpack_from("<I", data, i + 9)
        body = data[i + 13:i + 9 + n]
        yield t, d, body
        i += 9 + n


# ---------------------------------------------------------------- flatbuffers helpers
def table_at(buf, pos):
    return Table(buf, pos)


def root(buf):
    return Table(buf, flatbuffers.encode.Get(flatbuffers.packer.uoffset, buf, 0))


def field_off(t, slot):
    return t.Offset(4 + 2 * slot)


def sub_table(t, slot):
    o = field_off(t, slot)
    return Table(t.Bytes, t.Indirect(o + t.Pos)) if o else None


def vector_tables(t, slot):
    o = field_off(t, slot)
    if not o:
        return []
    n = t.VectorLen(o)
    start = t.Vector(o)
    return [Table(t.Bytes, t.Indirect(start + 4 * k)) for k in range(n)]


def scalar(t, slot, fmt, default=0):
    o = field_off(t, slot)
    if not o:
        return default
    return struct.unpack_from("<" + fmt, t.Bytes, t.Pos + o)[0]


def struct_floats(t, slot, count):
    o = field_off(t, slot)
    if not o:
        return None
    return struct.unpack_from("<%df" % count, t.Bytes, t.Pos + o)


def string(t, slot):
    o = field_off(t, slot)
    return t.String(o + t.Pos).decode(errors="replace") if o else None


def tracker_data(td):
    tid = sub_table(td, 0)
    dev = scalar(tid, 0, "B") if tid else None  # DeviceId struct (1 byte) inline
    num = scalar(tid, 1, "B") if tid else None
    info = sub_table(td, 1)
    part = scalar(info, 1, "B") if info else None
    if part is None and dev == 0:
        part = {v: k for k, v in BODY_PART.items()}.get(COMPUTED.get(num))
    name = (string(info, 7) or string(info, 8)) if info else None
    return {"dev": dev, "num": num, "part": part, "name": name, "status": scalar(td, 2, "B"),
            "rot": struct_floats(td, 3, 4), "pos": struct_floats(td, 4, 3)}


def decode_bundle(body):
    buf = bytearray(body)
    mb = root(buf)
    out = []
    for h in vector_tables(mb, 0):
        typ = scalar(h, 0, "B")
        msg = sub_table(h, 1)
        rec = {"kind": DF_TYPES.get(typ, f"df?{typ}")}
        if typ == 3 and msg:
            rec["trackers"] = [tracker_data(td) for td in vector_tables(msg, 1)]
            rec["bones"] = []
            for b in vector_tables(msg, 2):
                rec["bones"].append({"part": scalar(b, 0, "B"), "rot": struct_floats(b, 1, 4),
                                     "len": scalar(b, 2, "f"), "head": struct_floats(b, 3, 3)})
            devs = []
            for dd in vector_tables(msg, 0):
                devs.append({"id": scalar(dd, 0, "B"), "name": string(dd, 1),
                             "trackers": [tracker_data(td) for td in vector_tables(dd, 4)]})
            rec["devices"] = devs
        out.append(rec)
    rpc = vector_tables(mb, 1)
    if rpc:
        out.append({"kind": f"rpc x{len(rpc)}"})
    return out


# ---------------------------------------------------------------- protobuf (bridge) helpers
def varint(b, i):
    v = s = 0
    while True:
        c = b[i]; i += 1
        v |= (c & 0x7F) << s
        if not c & 0x80:
            return v, i
        s += 7


def pb_fields(b):
    i, out = 0, []
    while i < len(b):
        key, i = varint(b, i)
        f, wt = key >> 3, key & 7
        if wt == 0:
            v, i = varint(b, i)
        elif wt == 5:
            v = struct.unpack_from("<f", b, i)[0]; i += 4
        elif wt == 1:
            v = struct.unpack_from("<d", b, i)[0]; i += 8
        elif wt == 2:
            n, i = varint(b, i); v = bytes(b[i:i + n]); i += n
        else:
            raise ValueError(f"wire type {wt}")
        out.append((f, wt, v))
    return out


PB_KINDS = {1: "Position", 2: "UserAction", 3: "TrackerAdded", 4: "TrackerStatus", 5: "Battery", 6: "Version"}


def decode_bridge(body):
    out = []
    for f, wt, v in pb_fields(body):
        kind = PB_KINDS.get(f, f"pb?{f}")
        rec = {"kind": kind}
        if wt == 2:
            inner = {ff: vv for ff, _, vv in pb_fields(v)}
            if kind == "Position":
                rec.update(id=inner.get(1, 0), pos=(inner.get(2, 0.0), inner.get(3, 0.0), inner.get(4, 0.0)),
                           rot=(inner.get(5, 0.0), inner.get(6, 0.0), inner.get(7, 0.0), inner.get(8, 0.0)),
                           data_source=inner.get(9))
            elif kind == "TrackerAdded":
                rec.update(id=inner.get(1), serial=inner.get(2, b"").decode(errors="replace"),
                           name=inner.get(3, b"").decode(errors="replace"), role=inner.get(4),
                           manufacturer=inner.get(5, b"").decode(errors="replace"))
            else:
                rec.update({f"f{k}": vv for k, vv in inner.items()})
        out.append(rec)
    return out


def decode(path, body):
    return decode_bundle(body) if "SlimeVRRpc" in path else decode_bridge(body)


# ---------------------------------------------------------------- commands
def fmt3(v):
    return "(" + " ".join("%.3f" % x for x in v) + ")" if v else "-"


def cmd_summary(path):
    recs = list(read_records(path))
    if not recs:
        print("empty"); return
    t0, t1 = recs[0][0], recs[-1][0]
    print(f"{path}: {len(recs)} frames over {(t1 - t0) / 1e9:.1f} s")
    kinds = Counter()
    parts = {}
    ids = defaultdict(int)
    for t, d, body in recs:
        try:
            for r in decode(path, body):
                kinds[(d, r["kind"])] += 1
                for tr in r.get("trackers", []):
                    parts[(tr["dev"], tr["num"])] = (BODY_PART.get(tr["part"], tr["part"]), tr["name"])
                for dv in r.get("devices", []):
                    for tr in dv["trackers"]:
                        parts.setdefault((tr["dev"], tr["num"]), (BODY_PART.get(tr["part"], tr["part"]), tr["name"]))
                if r["kind"] == "Position":
                    ids[(d, r["id"])] += 1
                if r["kind"] == "TrackerAdded":
                    print(f"  TrackerAdded [{d}] id={r['id']} serial={r['serial']!r} name={r['name']!r} role={r['role']}")
        except Exception as e:
            kinds[(d, f"undecodable: {type(e).__name__}")] += 1
    dur = max((t1 - t0) / 1e9, 1e-9)
    for (d, k), n in sorted(kinds.items()):
        print(f"  [{d}] {k}: {n} ({n / dur:.1f}/s)")
    for k, v in sorted(parts.items(), key=lambda kv: str(kv[0])):
        print(f"  tracker dev={k[0]} num={k[1]}: part={v[0]} name={v[1]!r}")
    for (d, i), n in sorted(ids.items()):
        print(f"  Position [{d}] id={i}: {n} ({n / dur:.1f}/s)")


def cmd_dump(path, n=40):
    for k, (t, d, body) in enumerate(read_records(path)):
        if k >= n:
            break
        try:
            recs = decode(path, body)
        except Exception as e:
            recs = [{"kind": f"undecodable {e!r}", "len": len(body)}]
        for r in recs:
            r = dict(r)
            for key in ("trackers",):
                if key in r:
                    r[key] = [f"{BODY_PART.get(x['part'], x['part'])}:{x['dev']}/{x['num']} pos={fmt3(x['pos'])}" for x in r[key]]
            if "bones" in r:
                r["bones"] = f"{len(r['bones'])} bones"
            if "devices" in r:
                r["devices"] = [f"{x['id']}:{x['name']} ({len(x['trackers'])} trk)" for x in r["devices"]]
            print(f"{t / 1e9:.3f} [{d}] {r}")


def cmd_poses(path):
    print("t,dir,source,key,px,py,pz,qx,qy,qz,qw")
    for t, d, body in read_records(path):
        try:
            recs = decode(path, body)
        except Exception:
            continue
        for r in recs:
            if r["kind"] == "Position":
                print(f"{t / 1e9:.4f},{d},bridge,{r['id']}," + ",".join("%.4f" % x for x in r["pos"] + r["rot"]))
            for tr in r.get("trackers", []):
                if tr["pos"] and tr["rot"]:
                    print(f"{t / 1e9:.4f},{d},synthetic,{BODY_PART.get(tr['part'], tr['part'])}," +
                          ",".join("%.4f" % x for x in tr["pos"] + tr["rot"]))


if __name__ == "__main__":
    if len(sys.argv) < 3:
        print(__doc__); sys.exit(2)
    c, p = sys.argv[1], sys.argv[2]
    if c == "summary": cmd_summary(p)
    elif c == "dump": cmd_dump(p, int(sys.argv[3]) if len(sys.argv) > 3 else 40)
    elif c == "poses": cmd_poses(p)
    else: print(__doc__); sys.exit(2)
