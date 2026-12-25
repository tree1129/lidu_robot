"""Pure replay and mocked voice. No ROS clients, microphone or motion."""

import json
from pathlib import Path
import tempfile
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock
from announcements import (
    Playback,
    SpeechQueue,
    LINES,
    OBSERVATIONS,
    COMPLETE,
    ACCEPTED,
    UNKNOWN,
    INTERRUPTED,
    CANCELLED,
)
from field import Mission, save
from patrol import KINDS
from route import load, plan, STOPS
from voice_test import test_line as sample_line


class SpeechTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name)
        ids = [k for k, _ in STOPS]
        ids.insert(6, "P3")
        self.cfg = plan(
            "temporary",
            [
                dict(id=k, x=i * 2.0, y=0.0, yaw=0.0, radius=0.28)
                for i, k in enumerate(ids)
            ],
        )
        self.m = Mission(self.cfg, self.path / "mock")

    def test_checks_and_final(self):
        m = self.m
        for i, p in enumerate(self.cfg["steps"][1:], 1):
            t = i * 20
            self.assertIsNone(m.pose(t - 0.1, p["x"], p["y"]))
            key = p["id"]
            item = m.pose(
                t,
                p["x"],
                p["y"],
                key.startswith("P") and key != "PASS" or key == "END",
                arrival=key,
            )
            if key not in LINES:
                self.assertIsNone(item)
                continue
            self.assertEqual(item["id"], key)
            self.assertNotIn("火情", item["speech"])
            m.voice_update(key, ACCEPTED, t + 0.1)
            m.voice_update(key, COMPLETE, t + 5)
        self.assertEqual(len(m.runner.hits), 5)
        self.assertFalse(m.notices)
        self.assertEqual(len(m.announcements), 12)
        self.assertFalse(m.stop)
        m.close("已到终点", t + 6)
        data = json.loads((m.folder / "report.json").read_text())
        self.assertEqual(data["time"], t)
        self.assertEqual(data["announcements"][-1]["voice"], COMPLETE)
        self.assertEqual(data["announcements"][-1]["ended"], t + 5)

    def test_no_premature_checkin(self):
        with self.assertRaises(RuntimeError):
            self.m.pose(1, 6, 0, True, arrival="P2")
        self.assertEqual(self.m.announcements, [])
        with self.assertRaises(RuntimeError):
            self.m.pose(2, 30, 0, True, arrival="END")
        self.assertEqual(self.m.announcements, [])

    def test_static_lines_and_look_points(self):
        self.assertTrue(all(sample_line(k).startswith("播报测试") for k in LINES))
        self.assertIn("模拟", sample_line("P1"))
        for i, key in enumerate(OBSERVATIONS):
            self.m.pose(i, 0, 0, arrival=key)
            self.assertIsNone(self.m.pose(i, 0, 0, arrival=key))
        self.assertEqual(len(self.m.announcements), 6)
        self.assertEqual(self.m.runner.events, {})

    def test_receipt_correlation(self):
        p = Playback("第一句")

        def event(t, **options):
            p.event(
                NS(
                    payload_type=t,
                    PAYLOAD_TYPE_TTS_START_EVENT=4,
                    PAYLOAD_TYPE_TTS_PLAYBACK_COMPLETE_EVENT=13,
                    PAYLOAD_TYPE_TTS_AUDIO_TIMEOUT_EVENT=14,
                    **options,
                )
            )

        def start(text):
            event(4, payload_tts_start_event=NS(text=text, audio_session_id=18, link=2))

        def done(id, link=2, interrupted=False):
            event(
                13,
                payload_tts_playback_complete_event=NS(
                    audio_session_id=id,
                    link=link,
                    interrupted=interrupted,
                    reason="completed",
                ),
            )

        start("其它声音")
        done(18)
        self.assertFalse(p.done.is_set())
        start("第一句")
        event(12)
        done(18, 1)
        done(19)
        self.assertFalse(p.done.is_set())
        done(18)
        self.assertEqual(p.status, COMPLETE)
        p = Playback("第一句")
        start("第一句")
        done(18, interrupted=True)
        self.assertEqual(p.status, INTERRUPTED)
        p = Playback("第一句")
        start("第一句")
        event(14, payload_tts_audio_timeout_event=NS(audio_session_id=18))
        self.assertTrue(p.done.is_set())
        self.assertEqual(p.status, UNKNOWN)

    def test_alarm_priority_and_dedupe(self):
        spoken = []

        def speak(text, accepted, cancel):
            accepted()
            spoken.append(text)
            return COMPLETE

        m = self.m
        voice = SpeechQueue(NS(speak=speak), time.monotonic() - 5)
        arrival = m.pose(0, 4, 0, True, arrival="P1")
        voice.put(arrival)
        voice.put(arrival)
        for t in [1, 2, 3]:
            alarm = m.observe(t, KINDS[1], 0.99, 4.0, 0.0, b"dummy", t)
        voice.put(alarm)
        voice.thread.start()
        voice.finish(m, True)
        self.assertEqual(spoken, [alarm["speech"], arrival["speech"]])
        self.assertEqual(m.runner.report()["events"][0]["status"], "按时")
        self.assertEqual(m.announcements[0]["voice"], COMPLETE)
        self.assertIn("accepted", alarm)
        self.assertIn("ended", alarm)

    def test_alarm_not_success_on_service_accept(self):
        for t in [1, 2, 3]:
            alarm = self.m.observe(t, KINDS[0], 0.95, 2, 1, b"dummy", t)
        for status in [ACCEPTED, UNKNOWN]:
            self.m.voice_update(alarm["id"], status, 4)
            self.assertIsNone(self.m.runner.events[alarm["id"]]["sent"])

    def test_cancel(self):
        device = Mock()
        queue = SpeechQueue(device, time.monotonic())
        a = self.m.pose(0, 4, 0, True, arrival="P1")
        queue.put(a)
        queue.finish(self.m, False)
        self.assertEqual(a["voice"], CANCELLED)
        device.speak.assert_not_called()

    def test_simulated_flags(self):
        f = self.path / "sim.json"
        for k in (dict(map="LIDO_SIM_ONLY"), dict(simulation=True)):
            save(f, dict(self.cfg, source="vbot-survey", **k))
            with self.assertRaises(ValueError):
                load(f)


if __name__ == "__main__":
    unittest.main()
