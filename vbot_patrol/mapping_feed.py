"""Read-only ROS 2 monitor run in memory over SSH. No project session lock."""

import base64
import json
import math
import select
import sys
import time


def monitor():
    from foxglove_msgs.msg import CompressedImage
    from rclpy.qos import qos_profile_sensor_data as sensor
    from sensor_msgs.msg import Imu
    from software_msgs.msg import LocomotionStatus, SystemStateMachineStatus
    from uwb_msgs.msg import Status

    from sensors import Inputs, rclpy, stamp

    rclpy.init(args=[])
    io = Inputs()
    latest = {}

    def sub(key, msg, topic):
        def receive(m):
            latest[key] = (time.monotonic(), m)

        io.node.create_subscription(msg, topic, receive, sensor)

    def recent(key, age):
        t, m = latest.get(key, (0, None))
        if m is None or time.monotonic() - t > age:
            return None
        if hasattr(m, "header") and not -0.1 <= time.time() - stamp(m) < age + 0.08:
            return None
        return m

    def inertial(key):
        m = recent(key, 0.4)
        return bool(
            m
            and all(
                math.isfinite(getattr(v, ax))
                for v in (m.angular_velocity, m.linear_acceleration)
                for ax in "xyz"
            )
        )

    try:
        sub("imu", Imu, "/imu_raw")
        sub("limu", Imu, "/lidar_imu")
        sub("locomotion", LocomotionStatus, "/locomotion/status")
        sub("system", SystemStateMachineStatus, "/sm/status")
        sub("remote", Status, "/uwb/state")
        sub("grid", CompressedImage, "/grid_map/compressed")
        last_grid = 0
        prev_ref = None
        print("LIDU READY", flush=True)
        while select.select([sys.stdin.buffer], [], [], 15)[0]:
            if sys.stdin.buffer.readline(12) != b"sample\n":
                break
            try:
                if "version" not in io.latest:
                    raise ValueError("等待固件版本")
                s = io.status()
                if s["version"] != "V1.6.0-17":
                    raise ValueError("固件版本与当前项目不符")
                p = recent("locomotion", 0.5)
                h = recent("system", 2.5)
                r = recent("remote", 3.0)
                label = {1: "站立", 2: "趴下", 3: "切换中"}.get(
                    getattr(p, "posture", None), "未知"
                )
                if p and p.motion:
                    label = "恢复或紧急状态"
                remote = "UWB 未知"
                if r:
                    remote = {0: "UWB 空闲", 1: "UWB 已连接", 2: "UWB 测距中"}.get(
                        r.state, "UWB 未知"
                    )
                    if r.state in (1, 2) and 0 < r.battery_percentage <= 100:
                        remote += f" · {r.battery_percentage}%"
                imu_body, imu_lidar = inertial("imu"), inertial("limu")
                active = bool(
                    h
                    and h.is_active
                    and h.severity == 0
                    and h.status == 0
                    and h.category == 0
                    and "NORMAL" in h.active_state_path_names
                )
                services = dict(io.node.get_service_names_and_types())
                out = dict(
                    s=s,
                    posture=label,
                    remote=remote,
                    system_ok=active,
                    imu_body=imu_body,
                    imu_lidar=imu_lidar,
                    imu=imu_body and imu_lidar,
                    service=services.get("/slam/set_slam_mode")
                    == ["slam_msgs/srv/SetSlamMode"],
                    odom_stamp=stamp(io.get("odom", 0.5)),
                    lidar_stamp=stamp(io.get("laser", 0.65)),
                )
                ref = s["mode"], s["map"], s["seq"]
                if ref != prev_ref:
                    last_grid = 0
                    prev_ref = ref
                t, img = latest.get("grid", (0, None))
                if (
                    s["mode"] in (2, 3)
                    and t > last_grid
                    and time.monotonic() - t < 4
                    and img
                    and len(img.data) <= 5_000_000
                    and img.format.lower().startswith("png")
                    and bytes(img.data[:8]) == b"\x89PNG\r\n\x1a\n"
                ):
                    out.update(
                        png=base64.b64encode(bytes(img.data)).decode(),
                        grid_meta=img.format[:200],
                        frame=img.frame_id[:80],
                        grid_stamp=img.timestamp.sec + img.timestamp.nanosec * 1e-9,
                    )
                    last_grid = t
                line = json.dumps(
                    out, allow_nan=False, ensure_ascii=False, separators=(",", ":")
                )
            except Exception as error:
                line = json.dumps({"error": str(error)[:160] or "等待传感器"})
            print("LIDU " + line, flush=True)
    finally:
        io.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    monitor()
