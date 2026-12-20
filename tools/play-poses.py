#!/usr/bin/env python3
"""Stream a .poses file to stdout in real time (for: play-poses.py F | standable-host --pose-stdin).

  play-poses.py FILE.poses [--speed X] [--start SECONDS] [--loop]
"""
import struct, sys, time

REC = 40


def main():
    args = sys.argv[1:]
    speed, start, loop = 1.0, 0.0, False
    if "--speed" in args:
        i = args.index("--speed"); speed = float(args[i + 1]); del args[i:i + 2]
    if "--start" in args:
        i = args.index("--start"); start = float(args[i + 1]); del args[i:i + 2]
    if "--loop" in args:
        args.remove("--loop"); loop = True
    data = open(args[0], "rb").read()
    out = sys.stdout.buffer
    while True:
        t_first = struct.unpack_from("<Q", data, 0)[0] + int(start * 1e9)
        wall0 = time.monotonic()
        for off in range(0, len(data) - REC + 1, REC):
            t = struct.unpack_from("<Q", data, off)[0]
            if t < t_first:
                continue
            due = wall0 + (t - t_first) / 1e9 / speed
            delay = due - time.monotonic()
            if delay > 0.0005:
                out.flush()
                time.sleep(delay)
            out.write(data[off:off + REC])
        out.flush()
        if not loop:
            break


if __name__ == "__main__":
    try:
        main()
    except BrokenPipeError:
        pass
