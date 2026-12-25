"""Offline checks only. No SSH, ROS, or actual speaker calls."""
import io
import base64
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace

from manual_voice import Panel, BANKS, phrase
from manual_speaker import Speaker, announce_and_capture, jpeg_payload


class VoiceChecks(unittest.TestCase):
    def setUp(self):
        self.pad = Panel()
        self.stream = io.BytesIO()
        self.pad.proc = SimpleNamespace(stdin=self.stream)
        self.pad.update({"stamp": 123.0, "block": ""})

    def play(self, bank=0, n=1, gen=0):
        return self.pad.play(dict(bank=bank, number=n, generation=gen))

    def test_every_key(self):
        for bank in range(2):
            for key in range(1, 7):
                self.setUp()
                self.assertTrue(self.play(bank, key))
                self.assertEqual(json.loads(self.stream.getvalue()), [bank, key, 123.0])
                self.assertEqual(phrase(bank,key), BANKS[bank][key-1][1])
                self.assertNotIn("完成本地签到", phrase(bank,key))
        self.assertIn("终点", phrase(0, 6))
        self.assertIn("模拟", phrase(1, 3))

    def test_camera_word_padding(self):
        jpg = b"\xff\xd8data\xff\xd9"
        for size in range(8):
            self.assertEqual(jpeg_payload(jpg + b"\0"*size), jpg)
        for bad in (jpg[:-1], jpg + b"x", b"\0"*8):
            with self.assertRaises(RuntimeError):
                jpeg_payload(bad)

    def test_shutter_does_not_speak(self):
        self.assertFalse(self.play(2,0))
        self.pad.update({"stamp":123.0, "block":"大头正在播报", "camera":True})
        with tempfile.TemporaryDirectory() as folder:
            self.pad.directory = Path(folder)
            self.assertTrue(self.play(2,0))
            self.assertEqual(json.loads(self.stream.getvalue()),[2,0,123.0])
            speaker,camera=Mock(),Mock()
            camera.capture.return_value=b"\xff\xd8test\xff\xd9"
            with patch("manual_speaker.send", side_effect=lambda **data: self.pad.update(data)):
                self.pad.update({"result":announce_and_capture(speaker,camera,phrase(2,0))})
            speaker.speak.assert_not_called()
            camera.capture.assert_called_once()
            self.assertTrue(self.pad.last["filename"].endswith("_手动拍照.jpg"))

    def test_invalid(self):
        for args in [(0,0), (True,2), (1,7), (1,"1"), (2,1), (0, False)]:
            with self.assertRaises(ValueError):
                self.play(*args)
        with self.assertRaises(ValueError):
            self.pad.play({"text":"test"})
        self.assertEqual(self.stream.getvalue(), b"")

    def test_no_replay_and_no_overlap(self):
        self.assertTrue(self.play())
        self.assertFalse(self.play(gen=1))
        self.pad.update({"accepted":True})
        self.assertTrue(self.pad.state()["busy"])
        self.pad.update({"result":"播放完成"})
        self.assertEqual(self.pad.state()["last"]["result"], "播放完成")
        self.pad.update({"stamp":124.0, "block":""})
        self.assertFalse(self.play(gen=1))
        self.pad.cooldown = 0
        self.assertFalse(self.play())
        self.assertTrue(self.play(gen=1))
        self.pad.disconnect()
        self.assertFalse(self.pad.state()["online"])
        self.assertIn("未确认完成",self.pad.state()["last"]["result"])
        self.assertEqual(len(self.stream.getvalue().splitlines()),2)

    def test_stale_or_occupied(self):
        self.pad.heartbeat = time.monotonic()-5
        self.assertFalse(self.play())
        self.pad.update({"stamp":124.0, "block":"大头正在播报"})
        self.assertFalse(self.play())
        self.assertEqual(self.stream.getvalue(), b"")

    def test_other_audio_session(self):
        voice = Speaker.__new__(Speaker)
        voice.current = None
        voice.client = SimpleNamespace(service_is_ready=lambda:True)
        voice.node = SimpleNamespace(count_publishers=lambda topic:1)
        start = SimpleNamespace(payload_type=1,PAYLOAD_TYPE_TTS_START_EVENT=1,
                                payload_tts_start_event=SimpleNamespace(audio_session_id="auto"))
        voice.event(start)
        self.assertTrue(voice.unavailable())
        voice.clear("different")
        self.assertTrue(voice.unavailable())
        voice.clear("auto")
        self.assertFalse(voice.unavailable())

    def test_one_photo_per_press(self):
        with tempfile.TemporaryDirectory() as folder:
            self.pad.directory = Path(folder)
            jpeg = b"\xff\xd8mock\xff\xd9"
            camera, speaker = Mock(), Mock()
            camera.capture.return_value = jpeg
            speaker.speak.return_value = "播放完成"
            with patch("manual_speaker.send", side_effect=lambda **data: self.pad.update(data)):
                for n in range(2):
                    self.pad.update({"stamp":123.0, "block":"", "camera":True})
                    self.pad.cooldown = 0
                    self.assertTrue(self.play(1,6,n))
                    result = announce_and_capture(speaker, camera, phrase(1,6))
                    self.pad.update({"jpeg": base64.b64encode(jpeg).decode()})
                    self.pad.update({"result":result})
                    last = self.pad.state()["last"]
                    self.assertEqual(last["photo"], "已保存")
                    self.assertTrue(last["filename"].endswith("_6_绿化带.jpg"))
                    self.assertEqual((Path(folder)/last["filename"]).read_bytes(),jpeg)
            self.assertEqual(len(list(Path(folder).glob("*.jpg"))),2)
            self.assertEqual(camera.capture.call_count,2)
            self.assertEqual(speaker.speak.call_count,2)

    def test_failed_capture_does_not_hide_voice_result(self):
        with tempfile.TemporaryDirectory() as folder:
            self.pad.directory = Path(folder)
            self.assertTrue(self.play())
            self.pad.update({"jpeg":"bad"})
            self.pad.update({"result":"播放完成"})
            self.assertIn("未保存",self.pad.last["photo"])
            self.assertEqual(self.pad.last["result"], "播放完成")
            self.assertFalse(list(Path(folder).iterdir()))

    def test_photo_without_voice(self):
        with tempfile.TemporaryDirectory() as folder:
            self.pad.directory = Path(folder)
            self.assertTrue(self.play())
            self.pad.update({"jpeg":base64.b64encode(b"\xff\xd8mock\xff\xd9").decode()})
            self.pad.disconnect()
            self.assertEqual(self.pad.last["photo"],"已保存")
            self.assertIn("未确认",self.pad.last["result"])


if __name__ == "__main__":
    unittest.main()
