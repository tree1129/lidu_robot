"""Live map regression checks. Local dummy server only, no hardware or SSH."""

import base64
import http.client
import threading
import time
import unittest
from unittest.mock import patch

from live_feed import idle_robot
from live_map import HOST, Link, ThreadingHTTPServer, handler, make_page, remote_source


def packet(**values):
    s = dict(
        version="V1.6.0-17",
        x=0.2,
        y=0.4,
        yaw=0.1,
        speed=0.0,
        turn=0.0,
        stamp=12.0,
        battery=74.0,
        map="",
        loc=0,
        odom=2,
        mode=1,
        map_status=0,
        seq=1,
        fault=False,
        lidar=9600,
    )
    s.update(values)
    return dict(
        tick=2.2,
        s=s,
        voice_ready=True,
        voice=None,
        busy=False,
        mission=None,
        preview=False,
    )


class LiveTests(unittest.TestCase):
    def setUp(self):
        self.link = Link()
        self.link.accept(packet(), time.monotonic(), 0)

    def test_voice_one_shot(self):
        for body in [
            dict(point="S"),
            dict(point="P7"),
            dict(point="P1", text="a"),
            dict(text="123"),
            dict(point=3),
        ]:
            with self.assertRaises(ValueError):
                self.link.request("/voice", body)
        self.link.request("/voice", {"point": "P5"})
        with self.assertRaises(ValueError):
            self.link.request("/voice", {"point": "P1"})
        self.assertTrue(self.link.snapshot()["busy"])
        self.assertEqual(self.link.poll_request()[0]["point"], "P5")
        self.assertNotIn("point", self.link.poll_request()[0])
        self.assertFalse(idle_robot(packet(speed=0.15)["s"]))
        self.assertFalse(idle_robot(packet(fault=True)["s"]))

    def test_camera_memory_only(self):
        b = b"\xff\xd8test"

        def img():
            return dict(packet(), jpeg=base64.b64encode(b).decode())

        self.link.accept(img(), time.monotonic(), 0)
        self.assertFalse(self.link.image)
        self.link.request("/camera", {"enabled": True})
        gen = self.link.generation
        self.link.accept(img(), time.monotonic(), gen)
        self.assertTrue(self.link.snapshot()["frame"])
        self.link.request("/camera", {"enabled": False})
        self.link.accept(img(), time.monotonic(), gen)
        self.assertFalse(self.link.image)
        self.assertEqual(self.link.snapshot()["frame"], 0)

    def test_no_stale_state_or_commands(self):
        l = self.link
        l.request("/camera", dict(enabled=True))
        l.request("/voice", dict(point="P1"))
        with patch("live_map.clock", return_value=time.monotonic() + 4):
            self.assertFalse(l.snapshot()["online"])
            self.assertFalse(l.snapshot()["voice_ready"])
            self.assertFalse(l.snapshot()["s"])
            self.assertNotIn("point", l.poll_request()[0])
            self.assertFalse(l.camera)
        l.accept(packet(map="LIDO_SIM_ONLY"), time.monotonic(), 0)
        self.assertFalse(l.snapshot()["online"])
        with self.assertRaises(ValueError):
            l.request("/voice", dict(point="P2"))

    def test_reset_track(self):
        for stamp, seq, x, n in [
            (13, 1, 0.3, 2),
            (14, 2, 0.3, 1),
            (15, 2, 4.0, 1),
            (12, 2, 4.0, 1),
        ]:
            self.link.accept(packet(stamp=stamp, seq=seq, x=x), time.monotonic(), 0)
            self.assertEqual(len(self.link.snapshot()["trail"]), n)

    def test_content_and_no_unsolicited_motion(self):
        page = make_page("abc")
        self.assertNotIn(b"speechSynthesis", page)
        self.assertNotIn(b"SESSION_TOKEN", page)
        self.assertNotIn(b"MAP_INLINE", page)
        self.assertIn(b"trackBox", page)
        self.assertIn(b"X-Lidu-Token", page)
        src = base64.b64decode(remote_source())
        compile(src, "live", "exec")
        for term in [
            b"ControlFollowing",
            b"SetSlamMode",
            b"actuator",
            b"from app import",
        ]:
            self.assertNotIn(term, src)
        self.assertIn(b"/vel_cmd", src)
        self.assertNotIn(
            b"create_publisher",
            src.split(b"class StraightPort:")[1].split(b"def begin(")[0],
        )
        for _ in range(3):
            self.assertNotIn("op", self.link.poll_request()[0])
            self.assertNotIn("lease", self.link.snapshot())
        for path, body in [
            ("/origin", {"cm": 30}),
            ("/depart", {"ticket": "guess", "confirm": True}),
            ("/pulse", {"lease": None}),
        ]:
            with self.assertRaises(ValueError):
                self.link.request(path, body)

    def arm(self):
        l = self.link
        p = packet()
        p["drive"] = dict(phase="idle", can_set=True)
        l.accept(p, time.monotonic(), 0)
        for body in (
            {"cm": 0},
            {"cm": 30.0},
            {"cm": True},
            {"cm": 101},
            {"cm": 30, "yaw": 0},
        ):
            with self.assertRaises(ValueError):
                l.request("/origin", body)
        l.request("/origin", {"cm": 30})
        self.assertEqual(l.snapshot()["drive"]["phase"], "arming")
        self.assertEqual(l.poll_request()[0]["op"], "origin")
        p = packet()
        p["drive"] = dict(phase="ready", ticket="target", expires=30, can_set=False)
        l.accept(p, time.monotonic(), 0)
        self.assertNotIn("op", l.poll_request()[0])
        for path, body in [
            ("/camera", {"enabled": True}),
            ("/voice", {"point": "P1"}),
            ("/depart", {"ticket": "target", "confirm": 1}),
            ("/depart", {"ticket": "other", "confirm": True}),
        ]:
            with self.assertRaises(ValueError):
                l.request(path, body)
        lease = l.request("/depart", {"ticket": "target", "confirm": True})
        self.assertNotIn("op", l.poll_request()[0])
        with self.assertRaises(ValueError):
            l.request("/depart", {"ticket": "target", "confirm": True})
        self.assertNotIn(lease["lease"], str(l.snapshot()))
        return lease

    def test_motion_needs_tab_heartbeat_and_stop_preempts_it(self):
        lease = self.arm()
        l = self.link
        l.request("/pulse", lease)
        self.assertEqual(l.poll_request()[0]["op"], "launch")
        p = packet()
        p["drive"] = dict(phase="starting")
        l.accept(p, time.monotonic(), 0)
        self.assertNotIn("op", l.poll_request()[0])
        with self.assertRaises(ValueError):
            l.request("/pulse", {"lease": "wrong"})
        l.request("/pulse", lease)
        self.assertEqual(l.poll_request()[0]["op"], "beat")
        self.assertNotIn("op", l.poll_request()[0])
        l.request("/pulse", lease)
        l.request("/halt", {})
        self.assertEqual(l.poll_request()[0]["op"], "halt")
        with self.assertRaises(ValueError):
            l.request("/pulse", lease)

    def test_expired_departure_cannot_resume(self):
        lease = self.arm()
        with patch("live_map.clock", return_value=time.monotonic() + 0.72):
            self.assertEqual(self.link.poll_request()[0]["op"], "halt")
        with self.assertRaises(ValueError):
            self.link.request("/pulse", lease)

    def test_stop_cancels_queued_departure_before_dispatch(self):
        l = self.link
        l.request("/pulse", self.arm())
        l.request("/halt", {})
        self.assertEqual(l.poll_request()[0]["op"], "halt")
        self.assertNotIn("op", l.poll_request()[0])

    def test_http_boundaries(self):
        from http.server import BaseHTTPRequestHandler

        with ThreadingHTTPServer((HOST, 0), BaseHTTPRequestHandler) as server:
            port = server.server_port
            authority = HOST + ":" + str(port)
            server.RequestHandlerClass = handler(self.link, b"page", "key", authority)
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()

            def call(path, **changes):
                c = http.client.HTTPConnection(HOST, port, timeout=1)
                headers = {
                    "Origin": "http://" + authority,
                    "X-Lidu-Token": "key",
                    "Content-Type": "application/json",
                }
                headers.update(changes)
                c.request("POST", path, body='{"point":"P1"}', headers=headers)
                resp = c.getresponse()
                resp.read()
                c.close()
                return resp.status

            try:
                self.assertEqual(call("/voice", Origin="http://example.org"), 403)
                self.assertEqual(call("/voice", Host="localhost"), 403)
                self.assertEqual(call("/voice", **{"X-Lidu-Token": "no"}), 403)
                for path in [
                    "/start",
                    "/move",
                    "/run",
                    "/navigate",
                    "/control",
                    "/origin",
                    "/depart",
                    "/halt",
                    "/pulse",
                    "/vel_cmd",
                ]:
                    self.assertEqual(call(path), 400)
                self.assertEqual(call("/voice"), 200)
                self.assertEqual(call("/voice"), 400)
            finally:
                server.shutdown()
                t.join(2)
