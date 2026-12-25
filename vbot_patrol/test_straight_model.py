"""Offline planar kinematics only. No ROS, browser, audio or motor access."""

import math
import unittest

from straight import geometry, steer

DT = 0.2  # 5 Hz pose samples
KICK_Y = 0.03
KICK_YAW = math.radians(5)


def _pose(anchor, x, y, yaw):
    """Render the simulated state in the sensor frame, wrapping heading at pi."""
    a = anchor["yaw"]
    c, s = math.cos(a), math.sin(a)
    return dict(
        x=anchor["x"] + c * x - s * y,
        y=anchor["y"] + s * x + c * y,
        yaw=math.atan2(math.sin(a + yaw), math.cos(a + yaw)),
    )


def _advance(state, velocity):
    """Exact body twist integration for a command held over one sample."""
    x, y, theta = state
    vx, vy, omega = velocity
    half = 0.5 * omega * DT
    gain = DT * (math.sin(half) / half if half else 1.0)
    c, s = math.cos(theta + half), math.sin(theta + half)
    return (
        x + gain * (c * vx - s * vy),
        y + gain * (s * vx + c * vy),
        theta + omega * DT,
    )


class StraightModelTests(unittest.TestCase):
    def test_geometry_signed_and_wrapped(self):
        for sign in (-1, 1):
            anchor = dict(x=17.949, y=-4.5, yaw=sign * math.radians(178))
            for truth in (
                (0, 0, 0),
                (0.6, sign * KICK_Y, sign * KICK_YAW),
                (-0.4, -sign * 0.08, -sign * 0.1),
            ):
                with self.subTest(sign=sign, truth=truth):
                    actual = geometry(anchor, _pose(anchor, *truth))
                    self.assertEqual(len(actual), 3)
                    for value, expected in zip(actual, truth):
                        self.assertAlmostEqual(value, expected, places=7)

    def _check_velocity(self, command):
        vx, vy, w = command
        self.assertTrue(all(math.isfinite(v) for v in command))
        self.assertTrue(0 <= vx <= 0.12 + 1e-10, command)
        self.assertLessEqual(abs(vy), 0.045 + 1e-10, command)
        self.assertLessEqual(abs(w), 0.18 + 1e-10, command)

    def test_speed_limits_and_stop_band(self):
        for remaining in (-0.05, 0.0, 0.025, 0.03, 0.3, 1.0):
            for offset in (-0.12, 0.0, 0.12):
                for yaw in (-0.25, 0.0, 0.25):
                    with self.subTest(remaining=remaining, y=offset, yaw=yaw):
                        command = steer(remaining, offset, yaw)
                        self._check_velocity(command)
                        if remaining <= 0.025:
                            self.assertEqual(tuple(command), (0, 0, 0))

    def _closed_loop(self, distance, sign):
        # Ground truth is relative to the start, independently of geometry().
        anchor = dict(x=17.949, y=-4.5, yaw=(sign or 1) * math.radians(178))
        truth = (0.0, 0.0, 0.0)
        delayed = _pose(anchor, *truth)
        kicked = False
        for _ in range(150):
            if sign and not kicked and truth[0] >= 0.2 * distance:
                truth = (truth[0], truth[1] + sign * KICK_Y, truth[2] + sign * KICK_YAW)
                kicked = True
            # One full sample of sensor delay. A kick is invisible for 200 ms.
            along, left, heading = geometry(anchor, delayed)
            delayed = _pose(anchor, *truth)
            command = steer(distance - along, left, heading)
            self._check_velocity(command)
            truth = _advance(truth, command)
            if distance - along <= 0.025 and not any(command):
                break
        else:
            self.fail(f"30 秒内未进入停车带，目标 {distance} 米，末位姿 {truth}")
        x, y, yaw = truth
        self.assertLessEqual(math.hypot(distance - x, y), 0.08, truth)
        if sign:
            self.assertTrue(kicked)
            # Dimensionless combined error allows different steering strategies.
            self.assertLess(math.hypot(y / KICK_Y, yaw / KICK_YAW), math.sqrt(2), truth)
        return truth

    def test_delayed_straight(self):
        for distance in (0.30, 0.50, 1.00):
            with self.subTest(distance=distance):
                self._closed_loop(distance, 0)

    def test_delayed_recovery_across_pi(self):
        for distance in (0.30, 0.50, 1.00):
            for sign in (-1, 1):
                with self.subTest(distance=distance, sign=sign):
                    self._closed_loop(distance, sign)
