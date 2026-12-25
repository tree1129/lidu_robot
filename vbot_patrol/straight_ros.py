"""Vbot EDU ROS bridge adapter. Constructing this monitor creates subscribers only."""

import math
import time

if "ZERO" not in globals():
    from straight import ZERO, geometry


class StraightPort:
    def __init__(self, io):
        from diagnostic_msgs.msg import DiagnosticArray
        from rclpy.qos import qos_profile_sensor_data as sensor
        from software_msgs.msg import LocomotionStatus, SystemStateMachineStatus

        from sensors import stamp

        self.io = io
        self.writer = None
        self.frames = {}
        self.wrote = False
        self.invalid = ""
        self.stable = 0
        self.last_pose_ns = 0

        def observe(key, topic, kind):
            def receive(m):
                ts = stamp(m)
                if key in self.frames and ts <= self.frames[key][0]:
                    return
                if key == "stance":
                    ok = (
                        m.posture == 1
                        and m.motion == 0
                        and m.current_action == "RL_TROT"
                        and 0 < m.stamp_ns - self.last_pose_ns < 400_000_000
                        and abs(m.stamp_ns * 1e-9 - ts) < 0.3
                    )
                    self.stable = self.stable + 1 if ok else 0
                    self.last_pose_ns = m.stamp_ns
                if key == "bridge":
                    m = {
                        r.name: {p.key: p.value for p in r.values}
                        for r in m.status
                        if r.hardware_id == "aorta_ros2_bridge"
                        and r.name in ("locomotion.vel_cmd", "locomotion.joy")
                        and r.level in (0, b"\x00")
                    }
                self.frames[key] = (ts, m)

            io.node.create_subscription(kind, topic, receive, sensor)

        observe("stance", "/locomotion/status", LocomotionStatus)
        observe("system", "/sm/status", SystemStateMachineStatus)
        observe("bridge", "/aorta_bridge/diagnostics", DiagnosticArray)

    def frame(self, key, age):
        ts, m = self.frames.get(key, (0, None))
        return m if -0.08 <= time.time() - ts <= age else None

    def posture(self):
        m = self.frame("stance", 0.38)
        return {1: "站立", 2: "趴下", 3: "姿态切换中"}.get(
            getattr(m, "posture", None), "未知"
        )

    def read(self):
        from sensors import blocked

        s = self.io.status()
        s["blocked"] = bool(blocked(self.io))
        return s

    def check(self, s, active):
        from sensors import stamp

        m = self.frame("stance", 0.38)
        if m is None:
            return "等待实时站姿"
        if m.posture != 1:
            return "请在现场用原厂控制器站稳，对准前方后交出控制权"
        if m.motion != 0 or m.current_action != "RL_TROT" or self.stable < 3:
            return "等待正常站立和空闲状态"
        state = self.frame("system", 2.4)
        if (
            not state
            or not state.is_active
            or state.category != 0
            or state.severity != 0
            or state.status != 0
            or state.state_name != "FUNCTION"
            or "NORMAL" not in state.active_state_path_names
        ):
            return "系统状态不满足直行条件"
        try:
            o = self.io.get("odom", 0.40)
            self.io.get("laser", 0.60)
            self.io.get("slam", 0.85)
            q = o.pose.pose.orientation
            if (
                not -0.06 <= time.time() - s["stamp"] <= 0.46
                or abs(stamp(o) - s["stamp"]) > 0.27
                or not 0.995 <= q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w <= 1.005
            ):
                return "位姿不同步"
            if not 1.0 - 2.0 * (q.x * q.x + q.y * q.y) > math.cos(math.radians(12)):
                return "机身倾斜过大"
        except Exception:
            return "里程计、雷达或姿态数据超时"
        return self.bridge_check(active)

    def bridge_check(self, active):
        node = self.io.node
        routes = self.frame("bridge", 0.68) or {}
        vel, joy = [routes.get("locomotion." + key, {}) for key in ("vel_cmd", "joy")]
        if any(
            r.get("safety_allowed") != "true"
            or r.get("data_session_connected") != "true"
            or r.get("activation") not in ("armed", "live")
            for r in (vel, joy)
        ):
            return "控制桥未就绪或安全条件不满足"
        if (
            joy.get("owner_held") != "false"
            or joy.get("matched_writers") != "0"
            or node.count_publishers("/joy")
        ):
            return "摇杆控制正在占用"
        if node.count_publishers("/vel_cmd") != int(self.writer is not None):
            return "速度控制正在占用或连接已变化"
        if not active and (
            vel.get("owner_held") != "false"
            or (self.writer is None and vel.get("matched_writers") != "0")
        ):
            return "速度控制权未释放"
        if self.writer is None:
            endpoints = node.get_subscriptions_info_by_topic("/vel_cmd")
            if (
                len(endpoints) != 1
                or endpoints[0].node_name != "aorta_ros2_bridge"
                or endpoints[0].topic_type != "geometry_msgs/msg/Twist"
            ):
                return "未找到唯一匹配的机载速度桥"
        elif self.writer.get_subscription_count() != 1:
            return "速度通道异常"
        if active:
            if self.rejects(vel) != self.baseline:
                return "控制桥已拒绝指令或触发保护"
            if self.wrote and time.monotonic() - self.first_send > 0.63:
                if (
                    vel.get("owner_held") != "true"
                    or vel.get("matched_writers") != "1"
                    or int(vel.get("published", 0)) <= self.before
                    or not 0 <= int(vel.get("last_command_age_ms", -1)) <= 200
                ):
                    return "速度通道未确认，已中止"
        return ""

    @staticmethod
    def rejects(route):
        return {k: v for k, v in route.items() if k.isupper()}

    def begin(self, ensure_live):
        from geometry_msgs.msg import Twist
        from rclpy.duration import Duration
        from rclpy.qos import (
            DurabilityPolicy,
            LivelinessPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )

        why = self.bridge_check(False)
        if why:
            raise ValueError(why)
        vel = self.frame("bridge", 0.68)["locomotion.vel_cmd"]
        self.baseline = self.rejects(vel)
        self.before = int(vel["published"])
        # Match this unit's offered/requested QoS. Never fall back to another transport.
        self.message = Twist
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            deadline=Duration(nanoseconds=100_000_000),
            lifespan=Duration(nanoseconds=150_000_000),
            liveliness=LivelinessPolicy.MANUAL_BY_TOPIC,
            liveliness_lease_duration=Duration(nanoseconds=240_000_000),
        )
        ensure_live()
        self.writer = self.io.node.create_publisher(Twist, "/vel_cmd", qos)
        limit = time.monotonic() + 0.85
        while (
            self.writer.get_subscription_count() != 1
            or self.io.node.count_publishers("/vel_cmd") != 1
        ):
            ensure_live()
            if time.monotonic() > limit:
                raise ValueError("未匹配到唯一的速度接收端")
            time.sleep(0.02)

    def send(self, velocity):
        vx, vy, w = velocity
        if not (0 <= vx <= 0.12 and abs(vy) <= 0.045 and abs(w) <= 0.18):
            raise ValueError("纠偏输出超限")
        msg = self.message()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(w)
        if not self.wrote:
            self.first_send = time.monotonic()
            self.wrote = True
        self.writer.publish(msg)

    def finish(self):
        """Stop own stream, observe fresh stationary odometry, then release publisher."""
        try:
            good = 0
            last = None
            failed = False
            start = time.monotonic()
            after = time.time()
            while time.monotonic() - start < 2.65:
                if self.wrote:
                    try:
                        self.send(ZERO)
                    except Exception:
                        failed = True
                try:
                    s = self.io.status()
                    if s["stamp"] > after and (not last or s["stamp"] > last["stamp"]):
                        steady = (
                            self.posture() == "站立"
                            and 0 <= s["speed"] < 0.08
                            and abs(s["turn"]) < 0.12
                        )
                        if last:
                            x, y, h = geometry(last, s)
                            steady = (
                                steady and math.hypot(x, y) < 0.018 and abs(h) < 0.035
                            )
                        good = good + 1 if steady else 0
                        last = s
                        if good >= 3:
                            return None if failed else s
                except Exception:
                    good = 0
                time.sleep(0.04)
        finally:
            if self.writer is not None:
                self.io.node.destroy_publisher(self.writer)
                self.writer = None
            self.wrote = False
