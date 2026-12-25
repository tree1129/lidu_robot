"""V2 point cloud reader. Sent over the existing verified link, in memory only."""
import base64
import json
import select
import sys
import time

import numpy as np
from tf2_ros import TransformException
from sensors import Inputs, move, rclpy, stamp, xyz


def stream():
    rclpy.init(args=[])
    io = Inputs()
    try:
        io.wait_ready()
        print("CLOUD READY", flush=True)
        last = 0.
        while select.select([sys.stdin], [], [], 18)[0]:
            if sys.stdin.buffer.readline(16) != b"scan\n":
                break
            try:
                s = io.status()
                scan = io.get("laser", 0.55)
                t = stamp(scan)
                if (t <= last or not -.10 <= time.time()-t <= .55
                        or abs(t-s["stamp"]) > .42 or scan.header.frame_id != "lidar"):
                    print("CLOUD SKIP", flush=True)
                    continue
                tf = io.transform("base_link", "lidar", scan)
                p = move(xyz(scan), tf)
                p = p[np.isfinite(p).all(axis=1)]
                if not 500 <= len(p) <= 50000:
                    raise ValueError("invalid scan")
                # Millimetres in body axes. Discard values outside the displayed sensor range.
                p = p[(np.abs(p) < 30).all(axis=1)]
                packet = np.rint(p*1000).astype("<i2").tobytes()
                s.update(scan_time=t, raw_count=scan.width, scan_age=time.time()-t)
                print("CLOUD", json.dumps(s, allow_nan=False, separators=(",",":")),
                      base64.b64encode(packet).decode("ascii"), flush=True)
                last = t
            except (RuntimeError, ValueError, TransformException):
                print("CLOUD SKIP", flush=True)
    finally:
        io.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    stream()
