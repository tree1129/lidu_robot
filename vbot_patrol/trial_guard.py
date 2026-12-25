"""Passive Vbot trial interlocks. The caller owns the running ROS executor."""

import math
import time
from collections import deque


def _stamp(m):
    h = m.header.stamp
    return h.sec + h.nanosec * 1e-9


class TrialGuard:
    def __init__(self, io):
        from rclpy.qos import qos_profile_sensor_data as sensor
        from sensor_msgs.msg import Imu
        from software_msgs.msg import LocomotionStatus, SystemStateMachineStatus

        self.io = io
        self.frames = {}
        self.subscriptions = []
        for topic, kind in (
            ("/locomotion/status", LocomotionStatus),
            ("/sm/status", SystemStateMachineStatus),
            ("/imu_raw", Imu),
            ("/lidar_imu", Imu),
        ):

            def receive(msg, key=topic):
                self.frames[key] = (time.monotonic(), msg)

            self.subscriptions.append(
                io.node.create_subscription(kind, topic, receive, sensor)
            )

    def _frame(self, topic, limit):
        record = self.frames.get(topic)
        if record is None:
            raise RuntimeError("等待数据 " + topic)
        received, msg = record
        if not (
            0 <= time.monotonic() - received <= limit
            and -0.1 <= time.time() - _stamp(msg) <= limit + 0.08
        ):
            raise RuntimeError("传感器或系统状态过期 " + topic)
        return msg

    def check(self, s):
        try:
            health = self._frame("/sm/status", 2.5)
            if (
                not health.is_active
                or health.severity != 0
                or health.status != 0
                or health.category != 0
                or "NORMAL" not in health.active_state_path_names
            ):
                raise RuntimeError("系统状态异常")
            pose = self._frame("/locomotion/status", 0.5)
            if pose.posture != 1 or pose.motion != 0:
                raise RuntimeError("站姿异常、切换中或处于恢复状态")
            for topic in ("/imu_raw", "/lidar_imu"):
                m = self._frame(topic, 0.4)
                if not all(
                    math.isfinite(getattr(v, axis))
                    for v in (m.angular_velocity, m.linear_acceleration)
                    for axis in "xyz"
                ):
                    raise RuntimeError("惯导读数异常 " + topic)
            o = self.io.get("odom", 0.5)
            if not (
                -0.1 <= time.time() - s["stamp"] <= 0.55
                and abs(_stamp(o) - s["stamp"]) <= 0.45
            ):
                raise RuntimeError("位姿过期或不同步")
            q = o.pose.pose.orientation
            if not 0.995 <= q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w <= 1.005:
                raise RuntimeError("里程计姿态无效")
            # Same conservative trial limit as straight_ros. No terrain inference.
            if 1 - 2 * (q.x * q.x + q.y * q.y) <= math.cos(math.radians(12)):
                raise RuntimeError("机身倾斜达到试跑上限")
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError) as exc:
            raise RuntimeError("状态字段不完整或无效") from exc

    def wait_ready(self):
        end = time.monotonic() + 8.0
        recent = deque(maxlen=3)
        last = "等待连续状态"
        while time.monotonic() < end:
            try:
                s = self.io.status()
                self.check(s)
                ts = s["stamp"]
                if recent and not 0 <= ts - recent[-1] <= 0.55:
                    recent.clear()
                if not recent or ts > recent[-1]:
                    recent.append(ts)
                if len(recent) == 3:
                    return
            except RuntimeError as exc:
                recent.clear()
                last = str(exc)
            time.sleep(0.04)
        raise RuntimeError("试跑监测未就绪：" + last)


def verify_stop(io, beat):
    """Observe motion after STOP acknowledgement. Never issues a command."""
    after = time.time()
    deadline = time.monotonic() + 3.0
    samples = deque(maxlen=64)
    previous = None
    try:
        while time.monotonic() < deadline:
            beat()
            s = io.status()
            ts = s["stamp"]
            if not all(
                math.isfinite(s[k]) for k in ("stamp", "speed", "turn", "yaw", "x", "y")
            ):
                raise RuntimeError("位姿无效")
            if not -0.1 <= time.time() - ts <= 0.55:
                raise RuntimeError("位姿过期")
            if previous is not None:
                if s["seq"] != previous["seq"] or ts < previous["stamp"]:
                    raise RuntimeError("里程计重置")
                if ts - previous["stamp"] > 0.55:
                    samples.clear()
            if ts <= after or not (0 <= s["speed"] <= 0.08 and abs(s["turn"]) <= 0.12):
                samples.clear()
            elif previous is None or ts > previous["stamp"]:
                samples.append(s)
                while samples and any(
                    math.hypot(a["x"] - s["x"], a["y"] - s["y"]) > 0.055
                    or abs(math.remainder(a["yaw"] - s["yaw"], math.tau)) > 0.035
                    for a in samples
                ):
                    samples.popleft()
                if len(samples) >= 4 and ts - samples[0]["stamp"] >= 0.5:
                    return s
            previous = s
            time.sleep(0.04)
    except Exception as exc:
        raise RuntimeError("无法确认停车，请立即现场急停：" + str(exc)) from exc
    raise RuntimeError("停车确认超时，请立即现场急停")
