"""Vbot V1.6.0-17 Humble bridge. Passive telemetry and explicit JPEG requests only."""

import math, threading, time
from collections import deque
import cv2, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data as sensor
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, CameraInfo
from slam_msgs.msg import SlamStatus
from lowlevel_msg.msg import BmsState
from std_msgs.msg import String
from camera_msgs.msg import JpegRequest
from camera_msgs.srv import GetJpegImages

clock = time.monotonic


def stamp(m):
    s = m.header.stamp
    return s.sec + s.nanosec * 1e-9


def rotation(t):
    q = t.rotation
    v = np.array([q.x, q.y, q.z, q.w])
    if not abs(np.linalg.norm(v) - 1) < 0.002:
        raise ValueError("TF 四元数异常")
    return (
        np.eye(3)
        if np.linalg.norm(v[:3]) < 1e-8
        else cv2.Rodrigues(
            v[:3] / np.linalg.norm(v[:3]) * 2 * math.atan2(np.linalg.norm(v[:3]), q.w)
        )[0]
    )


def move(p, t):
    a = t.translation
    return p @ rotation(t).T + [a.x, a.y, a.z]


def xyz(m):
    fs = {f.name: f.offset for f in m.fields if f.datatype == 7 and f.count == 1}
    if (
        m.height != 1
        or m.is_bigendian
        or [fs.get(k) for k in "xyz"] != [0, 4, 8]
        or m.point_step < 12
    ):
        raise ValueError("不支持的点云布局")
    pts = np.ndarray((m.width, 3), "<f4", m.data, strides=(m.point_step, 4))
    return pts[np.isfinite(pts).all(1)]


class Scene:
    def __init__(self, io, frame):
        self.jpeg = bytes(frame.data)
        self.ts = stamp(frame)
        self.frame_id = frame.header.frame_id
        self.size = (frame.width, frame.height)
        img = cv2.imdecode(np.frombuffer(self.jpeg, np.uint8), 0)
        if (
            img is None
            or img.shape[::-1] != self.size
            or self.frame_id != "stereo_left"
        ):
            raise ValueError("JPEG 几何或来源错误")
        self.cloud = None
        self.sync = None
        self.error = ""
        try:
            scans = list(io.scans)
            scan = min(scans, key=lambda m: abs(stamp(m) - self.ts))
            self.sync = round(abs(stamp(scan) - self.ts), 4)
            if self.sync > 0.12:
                raise ValueError("雷达不同步")
            info = io.latest["info"][1]
            if (
                info.header.frame_id != self.frame_id
                or info.distortion_model != "rational_polynomial"
            ):
                raise ValueError("相机内参不匹配")
            k = np.array(info.k).reshape(3, 3).copy()
            w, h = self.size
            if w * info.height != h * info.width:
                raise ValueError("画幅比例变化")
            k[:2] *= w / info.width
            points = xyz(scan)
            cam = move(points, io.transform(self.frame_id, scan.header.frame_id, scan))
            ok = (cam[:, 2] > 0.45) & (cam[:, 2] < 5.5)
            if not ok.any():
                raise ValueError("近景无点")
            self.world = move(
                points[ok], io.transform("map", scan.header.frame_id, scan)
            )
            self.uv = cv2.projectPoints(
                cam[ok], np.zeros(3), np.zeros(3), k, np.array(info.d)
            )[0].reshape(-1, 2)
            self.cloud = cam[ok, 2]
        except Exception as ex:
            self.error = str(ex)

    def locate(self, hit):
        if self.cloud is None or tuple(hit["size"]) != self.size:
            return
        x, y, X, Y = hit["region"]
        u, v = self.uv.T
        mask = (
            (abs(u - (x + X) / 2) < (X - x) * 0.15)
            & (v > y + 0.32 * (Y - y))
            & (v < y + 0.85 * (Y - y))
        )
        if mask.sum() < 8:
            return
        z = self.cloud[mask]
        near = np.percentile(z, 30)
        group = self.world[mask, :2][abs(z - near) < 0.45]
        if len(group) < max(6, 0.3 * len(z)):
            return
        p = np.median(group, axis=0)
        if np.isfinite(p).all() and np.median(np.linalg.norm(group - p, axis=1)) < 0.55:
            return tuple(p.tolist())


class Inputs:
    def __init__(self):
        self.node = rclpy.create_node("lidu_inputs")
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node)
        self.latest = {}
        self.scans = deque(maxlen=8)
        self.last_jpeg = 0
        self.client = self.node.create_client(GetJpegImages, "/get_jpeg_images")

        def sub(name, msg, topic):
            def cb(m):
                if hasattr(m, "header") and name != "info":
                    if name in self.latest and stamp(m) <= stamp(self.latest[name][1]):
                        return
                if name == "laser":
                    self.scans.append(m)
                self.latest[name] = (clock(), m)

            self.node.create_subscription(msg, topic, cb, sensor)

        sub("slam", SlamStatus, "/slam/status")
        sub("odom", Odometry, "/odometry")
        sub("battery", BmsState, "/bms_state")
        sub("laser", PointCloud2, "/lidar_points")
        sub("info", CameraInfo, "/stereo_left/camera_info")
        sub("version", String, "/ota_version")
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.worker = threading.Thread(target=self.executor.spin, daemon=True)
        self.worker.start()

    def close(self):
        self.executor.shutdown(timeout_sec=2)
        self.worker.join(timeout=2)
        self.node.destroy_node()

    def transform(self, to, frm, m):
        from tf2_ros import ExtrapolationException

        try:
            return self.tf.lookup_transform(
                to, frm, Time.from_msg(m.header.stamp)
            ).transform
        except ExtrapolationException:
            latest = self.tf.lookup_transform(to, frm, Time())
            if abs(stamp(m) - stamp(latest)) > 0.01:
                raise
            return latest.transform

    def get(self, k, limit):
        if k not in self.latest:
            raise RuntimeError("缺少 " + k)
        t, m = self.latest[k]
        if clock() - t > limit or (
            hasattr(m, "header") and not -0.2 <= time.time() - stamp(m) <= limit + 0.1
        ):
            raise RuntimeError("数据过期 " + k)
        return m

    def wait_ready(self):
        from tf2_ros import TransformException

        end = clock() + 12
        stamps = set()
        required = {"slam", "battery", "laser", "odom", "info", "version"}
        last = "等待传感器"
        while clock() < end:
            if "version" in self.latest and self.version() != "V1.6.0-17":
                raise RuntimeError("版本不符 " + self.version())
            missing = required.difference(self.latest)
            if not missing and len(self.scans) >= 4:
                try:
                    s = self.status()
                    stamps.add(s["stamp"])
                    if len(stamps) >= 3:
                        return
                except (RuntimeError, TransformException) as e:
                    last = str(e)
                    stamps.clear()
            time.sleep(0.05)
        raise RuntimeError(f"启动超时，缺少 {sorted(missing)}，{last}")

    def version(self):
        return self.latest["version"][1].data.split("~")[0]

    def status(self):
        s = self.get("slam", 1.5)
        o = self.get("odom", 0.5)
        b = self.get("battery", 4)
        l = self.get("laser", 0.65)
        if (o.header.frame_id, o.child_frame_id, l.header.frame_id) != (
            "map",
            "base_link",
            "lidar",
        ):
            raise RuntimeError("坐标系变化")
        tf = self.tf.lookup_transform("map", "base_link", Time())
        if (
            not -0.1 <= time.time() - stamp(tf) < 0.55
            or abs(stamp(tf) - stamp(o)) > 0.45
        ):
            raise RuntimeError("TF 已过期")
        t = tf.transform
        r = rotation(t)
        yaw = math.atan2(r[1, 0], r[0, 0])
        v = o.twist.twist.linear
        a = o.twist.twist.angular.z
        nums = [
            t.translation.x,
            t.translation.y,
            yaw,
            math.hypot(v.x, v.y),
            a,
            b.soc_percent,
        ]
        if not all(map(math.isfinite, nums)):
            raise RuntimeError("非有限遥测值")
        return dict(
            version=self.version(),
            mode=s.operation_mode,
            loc=s.loc_status,
            odom=s.odom_status,
            map_status=s.map_status,
            map=s.current_map_name,
            keyframes=s.num_keyframes,
            seq=s.odom_status_seq,
            battery=b.soc_percent,
            charging=b.is_charger_connected or b.charge_state == 2,
            fault=bool(b.request_shutdown or b.alarm),
            lidar=l.width,
            stamp=stamp(tf),
            x=nums[0],
            y=nums[1],
            yaw=yaw,
            speed=nums[3],
            turn=a,
        )

    def jpeg(self):
        if not self.client.wait_for_service(timeout_sec=1):
            raise RuntimeError("JPEG 服务不可用")
        req = JpegRequest(
            channel_id=0, width=960, height=540, quality=90, undistort=False
        )
        response = call(self.client, GetJpegImages.Request(request=[req]), 1.5).response
        if len(response) != 1 or response[0].status != 0:
            raise RuntimeError("JPEG 返回错误")
        frame = response[0]
        if (
            stamp(frame) <= self.last_jpeg
            or not -0.1 <= time.time() - stamp(frame) < 0.8
        ):
            raise RuntimeError("相机帧重复或过期")
        self.last_jpeg = stamp(frame)
        # Wait for the nearest cloud and dynamic TF, without blocking ROS callbacks.
        end = clock() + 0.44
        while clock() < end:
            if (
                self.scans
                and stamp(self.scans[-1]) >= self.last_jpeg
                and stamp(self.latest["odom"][1]) >= stamp(self.scans[-1])
            ):
                break
            time.sleep(0.01)
        return Scene(self, frame)


def call(c, req, timeout):
    done = threading.Event()
    f = c.call_async(req)
    f.add_done_callback(lambda _: done.set())
    if not done.wait(timeout):
        f.cancel()
        raise TimeoutError(c.srv_name + " 响应超时，结果未知")
    return f.result()


def blocked(io):
    scan = io.get("laser", 0.65)
    tf = io.transform("base_link", scan.header.frame_id, scan)
    pts = move(xyz(scan), tf)
    if len(pts) < 100:
        raise RuntimeError("雷达有效点不足")
    x, y, z = pts.T
    # Last-resort stop only. Route following and path selection stay on Vbot.
    return (
        int(
            ((x > 0.35) & (x < 1.05) & (abs(y) < 0.44) & (z > -0.14) & (z < 0.75)).sum()
        )
        >= 6
    )
