import math
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from trial_guard import TrialGuard, verify_stop


def header(t):
    return NS(stamp=NS(sec=int(t), nanosec=round((t - int(t)) * 1e9)))


class TrialTest(unittest.TestCase):
    def setUp(self):
        self.ts = 100.0
        tm = patch("trial_guard.time")
        clock = tm.start()
        self.addCleanup(tm.stop)
        clock.monotonic.side_effect = clock.time.side_effect = lambda: self.ts
        clock.sleep.side_effect = lambda dt: setattr(self, "ts", self.ts + dt)
        self.g = TrialGuard.__new__(TrialGuard)
        self.io = self.g.io = Mock()
        self.beat = Mock()
        self.io.status.side_effect = self.status
        zero = NS(x=0.0, y=0.0, z=0.0)
        self.imu = NS(
            header=header(100), angular_velocity=zero, linear_acceleration=zero
        )
        self.pose = NS(header=header(100), posture=1, motion=0)
        self.system = NS(
            header=header(100),
            is_active=True,
            category=0,
            severity=0,
            status=0,
            active_state_path_names=["NORMAL"],
        )
        self.g.frames = {
            "/imu_raw": (100, self.imu),
            "/lidar_imu": (100, self.imu),
            "/locomotion/status": (100, self.pose),
            "/sm/status": (100, self.system),
        }
        self.q = NS(x=0.0, y=0.0, z=0.0, w=1.0)
        self.io.get.return_value = NS(
            header=header(100), pose=NS(pose=NS(orientation=self.q))
        )

    def status(self, **kw):
        s = {
            "stamp": self.ts,
            "seq": 2,
            "x": 0.0,
            "y": 0.0,
            "yaw": 0.0,
            "turn": 0.01,
            "speed": 0.02,
        }
        s.update(kw)
        return s

    def test_ready(self):
        self.g.wait_ready()
        self.assertIsNone(self.g.check(self.status()))
        self.g.frames.pop("/lidar_imu")
        with self.assertRaisesRegex(RuntimeError, "未就绪"):
            self.g.wait_ready()
        self.assertLess(self.ts, 109)

    def test_interlocks(self):
        for obj, attr, val in (
            (self.pose, "posture", 2),
            (self.pose, "motion", 1),
            (self.imu.angular_velocity, "x", math.nan),
            (self.system, "is_active", False),
            (self.system, "category", 1),
            (self.system, "active_state_path_names", []),
            (self.q, "w", 0.0),
            (self.imu, "header", header(99)),
        ):
            with (
                self.subTest(attr=attr),
                patch.object(obj, attr, val),
                self.assertRaises(RuntimeError),
            ):
                self.g.check(self.status())
        self.q.y = math.sin(math.radians(7))
        self.q.w = math.cos(math.radians(7))
        with self.assertRaisesRegex(RuntimeError, "倾斜"):
            self.g.check(self.status())

    def test_stop_after_moving(self):
        self.io.status.side_effect = lambda: self.status(
            speed=0.2 if self.ts < 100.4 else 0.01,
            stamp=100 + round(math.floor((self.ts - 100) * 5) / 5, 2),
        )
        stopped = verify_stop(self.io, self.beat)
        self.assertGreaterEqual(stopped["stamp"], 101.0)
        self.assertGreater(self.beat.call_count, 10)

    def test_reject_bad_stop(self):
        for cb in (
            lambda: self.status(stamp=100.0),
            lambda: self.status(speed=0.2),
            lambda: self.status(turn=0.23),
            lambda: self.status(x=self.ts * 0.2),
            lambda: self.status(seq=int(self.ts * 10)),
            lambda: self.status(yaw=math.nan),
        ):
            self.ts = 100.0
            self.io.status.side_effect = cb
            with self.subTest(cb=cb), self.assertRaisesRegex(RuntimeError, "现场急停"):
                verify_stop(self.io, self.beat)
            self.assertLess(self.ts, 104.0)


if __name__ == "__main__":
    unittest.main()
