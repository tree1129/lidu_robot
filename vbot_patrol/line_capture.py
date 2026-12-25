"""Finite passive lidar capture from the stationary robot. No control or mode clients."""

import base64
import io
import json
import math
import time

import numpy as np

from sensors import Inputs, move, rclpy, stamp, xyz


def sample(robot, name, seq, ref):
    start = time.monotonic()
    frames = []
    meta = []
    last = 0
    while len(frames) < 18 and time.monotonic() - start < 19:
        time.sleep(0.04)
        try:
            s = robot.status()
            scan = robot.get("laser", 0.5)
        except RuntimeError as exc:
            if str(exc).startswith("数据过期") or str(exc) == "TF 已过期":
                # Discard the incomplete batch. Never register through a data gap.
                frames.clear()
                meta.clear()
                continue
            raise
        if (
            (s["mode"], s["map"], s["map_status"], s["seq"], s["odom"], s["version"])
            != (3, name, 4, seq, 2, "V1.6.0-17")
            or s["fault"]
            or s["charging"]
        ):
            raise RuntimeError("地图或设备状态有变化")
        if (
            math.hypot(s["x"] - ref["x"], s["y"] - ref["y"]) > 0.09
            or abs(math.remainder(s["yaw"] - math.radians(ref["yaw"]), 2 * math.pi))
            > 0.06
            or s["speed"] > 0.18
            or abs(s["turn"]) > 0.08
        ):
            raise RuntimeError("起跑线机位有变化，请重新确认")
        t = stamp(scan)
        if t <= last or s["speed"] > 0.08:
            continue
        if abs(time.time() - t) > 0.6 or abs(s["stamp"] - t) > 0.45:
            continue
        if t - last > 0.55:
            frames.clear()
            meta.clear()
        if scan.header.frame_id != "lidar":
            raise ValueError("雷达坐标系改变")
        pts = move(xyz(scan), robot.transform("base_link", "lidar", scan))
        valid = np.linalg.norm(pts, axis=1)
        pts = pts[(valid > 0.46) & (valid < 28)]
        if len(pts) < 500:
            continue
        last = t
        frames.append(pts.astype("<f4"))
        meta.append({"state": s, "lidar_stamp": t, "points": len(pts)})
    if len(frames) != 18:
        raise RuntimeError("有效点云帧不足")
    b = io.BytesIO()
    np.savez_compressed(
        b,
        meta=json.dumps(meta),
        frame="base_link",
        **{"f%02d" % i: f for i, f in enumerate(frames)},
    )
    print("CLOUD " + base64.b64encode(b.getvalue()).decode(), flush=True)


def main(anchor=None):
    rclpy.init(args=[])
    robot = Inputs()
    try:
        robot.wait_ready()
        sample(
            robot,
            "Lidu_V2_20261225_0911_4b7412",
            4,
            anchor or dict(x=1.02, y=-0.127, yaw=2.21),
        )
    finally:
        robot.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
