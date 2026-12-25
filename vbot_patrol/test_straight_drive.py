"""Exercise the real StraightDrive state machine against a virtual clock and port."""

import fcntl
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import straight


class FakePort:
    """In-memory telemetry. Only the worker's simulated waits advance the run."""

    def __init__(self):
        self.now = 100.0
        self.state = dict(
            version="V1.6.0-17",
            x=0.0,
            y=0.0,
            yaw=0.0,
            speed=0.0,
            turn=0.0,
            mode=1,
            loc=0,
            odom=2,
            seq=1,
            map_status=0,
            map="",
            fault=False,
            charging=False,
            battery=80,
            lidar=9600,
            blocked=False,
        )
        self.standing = True
        self.begins = self.finishes = 0
        self.sent = []
        self.fail_send = False
        self.parked = True

    def monotonic(self):
        return self.now

    def read(self):
        return dict(self.state, stamp=self.now)

    def posture(self):
        return "站立" if self.standing else "趴下"

    def check(self, s, active):
        return "" if self.standing else "站姿异常"

    def begin(self, ensure_live):
        self.begins += 1
        ensure_live()

    def send(self, velocity):
        self.sent.append(velocity)
        if self.fail_send:
            raise RuntimeError("模拟发送异常")
        self.state["speed"] = velocity[0]

    def finish(self):
        self.finishes += 1
        self.state["speed"] = 0
        return self.read() if self.parked else None


class StraightDriveTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.port = FakePort()
        self.drive = straight.StraightDrive(self.port, Path(temp.name) / ".session")
        # Do not replace time.monotonic globally. Thread.join retains its true timeout.
        clock = patch.object(straight, "time", self.port)
        clock.start()
        self.addCleanup(clock.stop)
        self.addCleanup(self.drive.close)
        self.drive.cancel.wait = self._wait
        self.on_wait = None
        self.pulse = "beat"
        self.ticks = 0

    def _wait(self, delay):
        self.ticks += 1
        if self.ticks > 1000:
            raise RuntimeError("模拟循环未结束")
        self.port.now += delay
        self.port.state["x"] += self.port.state["speed"] * delay
        if self.on_wait:
            self.on_wait()
        if self.pulse is not None and self.ticks % 3 == 0:
            self._step(self.pulse)
        return self.drive.cancel.is_set()

    def _step(self, op="", fresh=True, **kwargs):
        return self.drive.step(dict(op=op, **kwargs), self.port.read(), fresh=fresh)

    def _ready(self, cm=30):
        for _ in range(3):
            self.port.now += 0.1
            self._step()
        self.port.now += 0.1
        v = self._step("origin", cm=cm)
        self.assertEqual(v["phase"], "ready", v)
        self.assertTrue(v["ticket"])
        self.assertEqual(v["cm"], cm)
        return v["ticket"]

    def _launch(self, ticket):
        v = self._step("launch", confirm=True, ticket=ticket)
        self.assertEqual(v["phase"], "starting", v)
        self.assertFalse(v["ticket"])
        self.drive.worker.join(timeout=2)
        self.assertFalse(self.drive.alive())
        return dict(self.drive.view)

    def _no_motion(self):
        self.assertEqual(self.port.begins, 0)
        self.assertFalse(self.port.sent)

    def test_stationary_stamps_origin_and_cancel(self):
        for _ in range(5):
            self.assertFalse(self._step()["can_set"])
        self.assertEqual(self._step("origin", cm=30)["phase"], "error")
        for cm in (True, 0, 30.0, 31, 200):
            self.port.now += 0.1
            self.assertEqual(self._step("origin", cm=cm)["phase"], "error")
        self.assertEqual(self._step("origin", fresh=False, cm=30)["phase"], "error")
        first = self._ready(50)
        self.assertEqual(self._step("origin", cm=30)["phase"], "error")
        self.assertFalse(self.drive.view["ticket"])
        self.assertNotEqual(self._ready(100), first)
        v = self._step("halt", fresh=False)
        self.assertIsNone(v["anchor"])
        self.assertFalse(v["ticket"])
        self._no_motion()

    def test_confirmation_expiry_and_ticket_reuse(self):
        for confirmation, fresh in ((False, True), (1, True), (True, False)):
            ticket = self._ready()
            v = self._step("launch", fresh=fresh, ticket=ticket, confirm=confirmation)
            self.assertEqual(v["phase"], "error")
            self.assertFalse(v["ticket"])
        old = self._ready()
        self.port.now += straight.ANCHOR_S + 0.1
        self.assertEqual(
            self._step("launch", ticket=old, confirm=True)["phase"], "error"
        )
        self._ready()
        self.assertEqual(
            self._step("launch", ticket=old, confirm=True)["phase"], "error"
        )
        self._no_motion()

    def test_interlocks_invalidate_ready(self):
        for changes in (
            dict(charging=True),
            dict(blocked=True),
            dict(blocked=None),
            dict(lidar=0),
            dict(fault=True),
            dict(battery=10),
            dict(odom=3),
            dict(seq=2),
            dict(x=0.05),
            dict(yaw=0.08),
            dict(map="LIDO_SIM_ONLY"),
            dict(mode=3, loc=3, map_status=4, map="changed"),
        ):
            with self.subTest(changes=changes):
                ticket = self._ready()
                original = self.port.state.copy()
                self.port.state.update(changes)
                v = self._step("launch", ticket=ticket, confirm=True)
                self.assertEqual(v["phase"], "error")
                self.assertFalse(v["ticket"])
                self.port.state = original
        ticket = self._ready()
        self.port.standing = False
        self.assertEqual(
            self._step("launch", ticket=ticket, confirm=True)["phase"], "error"
        )
        self._no_motion()

    def test_external_lock(self):
        with self.drive.lock_path.open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            v = self._launch(self._ready())
            self.assertEqual(v["phase"], "error")
        self._no_motion()

    def test_no_heartbeat_before_begin(self):
        self.pulse = ""  # Polling alone must not renew the lease.
        v = self._launch(self._ready())
        self.assertEqual(v["phase"], "stopped")
        self.assertIn("心跳", v["reason"])
        self._no_motion()
        self.assertEqual(self.port.finishes, 1)

    def test_preflight_rejects_one_backwards_stamp(self):
        ticket = self._ready()
        original = self.port.read

        def delayed_frame():
            s = original()
            if self.ticks == 3:
                # At 45 ms intervals this stamp regresses 40 ms, then recovers.
                s["stamp"] -= 0.085
            return s

        with patch.object(self.port, "read", delayed_frame):
            v = self._launch(ticket)
        self.assertEqual(v["phase"], "error")
        self._no_motion()
        self.assertEqual(self.port.finishes, 1)

    def test_regression_across_begin_prevents_first_send(self):
        ticket = self._ready()
        original = self.port.read

        def changed_clock():
            s = original()
            if self.port.begins:
                s["stamp"] -= 0.04
            return s

        with patch.object(self.port, "read", changed_clock):
            v = self._launch(ticket)
        self.assertEqual(v["phase"], "error")
        self.assertEqual((self.port.begins, self.port.finishes), (1, 1))
        self.assertFalse(self.port.sent)

    def test_success_then_replay(self):
        ticket = self._ready()
        v = self._launch(ticket)
        self.assertEqual(v["phase"], "done", v)
        self.assertTrue(v["verified"])
        self.assertLessEqual(abs(v["along"] - 0.30), 0.08)
        self.assertTrue(self.port.sent)
        self.assertTrue(all(0 < vx <= 0.12 for vx, _, _ in self.port.sent))
        rejected = self._step("launch", ticket=ticket, confirm=True)
        self.assertEqual(rejected["phase"], "error")
        self.assertFalse(rejected["verified"])
        self.assertIsNone(rejected["anchor"])
        self.assertFalse(rejected["ticket"])
        self.assertEqual(rejected["expires"], 0)
        self.assertEqual((self.port.begins, self.port.finishes), (1, 1))

    def test_invalid_origin_after_success_discards_prior_confirmation(self):
        self.assertTrue(self._launch(self._ready())["verified"])
        rejected = self._step("origin", cm=30, fresh=False)
        self.assertEqual(rejected["phase"], "error")
        self.assertIsNone(rejected["anchor"])
        self.assertFalse(rejected["verified"])
        self.assertFalse(rejected["ticket"])
        self.assertEqual(rejected["expires"], 0)

    def test_heartbeat_lost_in_motion(self):
        def lose_lease():
            if self.port.sent:
                self.pulse = None

        self.on_wait = lose_lease
        v = self._launch(self._ready())
        self.assertTrue(self.port.sent)
        self.assertEqual(v["phase"], "stopped")
        self.assertIn("心跳", v["reason"])
        self.assertLess(v["along"], 0.15)
        self.assertEqual(self.port.finishes, 1)

    def test_halt_stops_even_if_stale(self):
        def halt():
            if len(self.port.sent) == 3:
                self._step("halt", fresh=False)

        self.on_wait = halt
        v = self._launch(self._ready())
        self.assertEqual(v["phase"], "stopped")
        self.assertTrue(v["verified"])
        self.assertEqual(len(self.port.sent), 3)
        self.assertEqual(self.port.finishes, 1)

    def test_obstacle_interrupts_active_run(self):
        def obstacle():
            if len(self.port.sent) == 3:
                self.port.state["blocked"] = True

        self.on_wait = obstacle
        v = self._launch(self._ready())
        self.assertEqual(v["phase"], "error")
        self.assertEqual(len(self.port.sent), 3)
        self.assertEqual(self.port.finishes, 1)

    def test_lost_origin_during_active_run(self):
        def reset_odom():
            if self.port.sent:
                self.port.state["seq"] += 1

        self.on_wait = reset_odom
        v = self._launch(self._ready())
        self.assertEqual(v["phase"], "error")
        self.assertFalse(v["verified"])
        self.assertEqual((len(self.port.sent), self.port.finishes), (1, 1))

    def test_replayed_launch_interrupts_active_run(self):
        ticket = self._ready()

        def replay():
            if self.port.sent:
                self._step("launch", confirm=True, ticket=ticket)

        self.on_wait = replay
        v = self._launch(ticket)
        self.assertEqual(v["phase"], "stopped")
        self.assertEqual((len(self.port.sent), self.port.finishes), (1, 1))

    def test_send_exception_still_calls_finish(self):
        self.port.fail_send = True
        v = self._launch(self._ready())
        self.assertEqual(v["phase"], "error")
        self.assertIn("模拟发送异常", v["reason"])
        self.assertEqual((len(self.port.sent), self.port.finishes), (1, 1))

    def test_unconfirmed_stop_is_never_success(self):
        self.port.parked = False
        v = self._launch(self._ready())
        self.assertTrue(self.port.sent)
        self.assertEqual(v["phase"], "error")
        self.assertFalse(v["verified"])
        self.assertEqual(self.port.finishes, 1)

    def test_invalid_or_moving_stop_snapshot_is_not_verified(self):
        original = self.port.finish
        for bad in (
            dict(x=float("nan")),
            dict(y=float("inf")),
            dict(yaw=float("nan")),
            dict(stamp=float("inf")),
            dict(speed=0.1),
            dict(turn=-0.2),
        ):
            with self.subTest(bad=bad):
                ticket = self._ready()
                before = len(self.port.sent)
                with patch.object(self.port, "finish", lambda: dict(original(), **bad)):
                    v = self._launch(ticket)
                self.assertGreater(len(self.port.sent), before)
                self.assertEqual(v["phase"], "error")
                self.assertFalse(v["verified"])
