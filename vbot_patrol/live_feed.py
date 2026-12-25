"""Ephemeral SSH monitor, preset speech and explicitly confirmed short straight runs."""

import base64
import fcntl
import json
import select
import sys
import threading
import time
import urllib.request
from pathlib import Path

# The Mac launcher embeds the verified parser before this module.
if "parse_status" not in globals():
    from live_mission import parse_status
if "StraightDrive" not in globals():
    from straight import ACTIVE, StraightDrive
    from straight_ros import StraightPort


def read_console(opener, name, limit):
    with opener.open("http://127.0.0.1:8788/" + name, timeout=1.2) as reply:
        data = reply.read(limit + 1)
        if len(data) > limit:
            raise ValueError("机载数据过大")
        return data


def idle_robot(s):
    return not s["fault"] and 0 <= s["speed"] <= 0.08 and abs(s["turn"]) <= 0.12


class LiveFeed:
    def __init__(self, io):
        self.io = io
        self.voice = None
        self.worker = None
        self.service = None
        self.cancel = threading.Event()
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.last_test = -100
        self.last_image = -100
        self.token = None
        self.drive = StraightDrive(StraightPort(io))

    def busy(self):
        return self.worker is not None and self.worker.is_alive()

    def occupied(self):
        if self.busy() or self.drive.alive():
            return False
        lock = Path(".session")
        if not lock.exists():
            return False
        try:
            with lock.open("rb") as f:
                fcntl.flock(f, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
        return False

    def test(self, key):
        from announcements import ACCEPTED, DeviceVoice
        from voice_test import test_line

        line = test_line(key)

        def speak():
            start = time.monotonic()

            def accepted():
                self.voice = dict(point=key, speech=line, voice=ACCEPTED)

            try:
                # Only own the project session for one explicit, stationary test.
                with Path(".session").open("a") as f:
                    fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    if self.service is None:
                        self.service = DeviceVoice(self.io.node)
                        self.cancel.wait(0.4)
                    if not idle_robot(self.io.status()) or self.cancel.is_set():
                        outcome = "未执行，请确认设备静止"
                    else:
                        outcome = self.service.speak(line, accepted, self.cancel)
            except BlockingIOError:
                outcome = "设备正在执行任务"
            except Exception:
                outcome = "播报未确认，请检查设备"
            self.voice = dict(
                point=key,
                speech=line,
                voice=outcome,
                elapsed_s=round(time.monotonic() - start, 3),
            )

        self.last_test = time.monotonic()
        self.voice = dict(point=key, speech=line, voice="播报中")
        self.worker = threading.Thread(target=speak, daemon=True)
        self.worker.start()

    def sample(self, cmd):
        from announcements import LINES
        from sensors import blocked

        now = time.monotonic()
        key = cmd.get("point")
        if cmd.get("op") == "halt":
            self.drive.halt("已请求停止")
        fresh = (
            self.token is not None
            and cmd.get("tick") == self.token
            and 0 <= now - self.token < 3
        )
        mirror = self.occupied()
        out = dict(
            preview=False,
            mission=None,
            busy=self.busy(),
            voice_ready=False,
            camera_error="",
            voice=self.voice,
        )
        if mirror:
            data = json.loads(read_console(self.opener, "status.json", 4_000_000))
            out.update(parse_status(data, time.time()))
            out["preview"] = out["mission"] is None
            out["busy"] = True
            s = out["s"]
        else:
            s = self.io.status()
            out["s"] = s
            try:
                s["blocked"] = bool(blocked(self.io))
            except Exception:
                s["blocked"] = None
            voice_available = (
                ("/set_speak", ["function_msgs/srv/SetSpeak"])
                in self.io.node.get_service_names_and_types()
                and self.io.node.count_publishers("/voice/event") > 0
            )
            out["voice_ready"] = bool(
                voice_available
                and not out["busy"]
                and idle_robot(s)
                and now - self.last_test >= 2
            )
        conflict = (
            "机载任务正在运行"
            if mirror
            else "请等待语音结束"
            if self.busy() or key
            else "请先关闭相机预览"
            if cmd.get("camera")
            else ""
        )
        limit = 1.1 if cmd.get("op") == "origin" else 0.49
        drive = self.drive.step(cmd, s, conflict, fresh and now - self.token < limit)
        out["drive"] = drive
        engaged = drive["phase"] in ACTIVE or self.drive.alive()
        if engaged:
            out.update(busy=True, voice_ready=False)
        if key:
            if not fresh or not out["voice_ready"] or key not in LINES:
                out["voice"] = dict(
                    point=key, voice="未执行，请检查连接和静止状态", speech=""
                )
            else:
                self.test(key)
                out.update(voice=self.voice, busy=True, voice_ready=False)
        if (
            not engaged
            and cmd.get("camera") is True
            and fresh
            and now - self.last_image >= 0.95
        ):
            self.last_image = now
            try:
                if mirror:
                    if (
                        not 0 <= data["time"] - data.get("frame_time", -100) < 2.5
                        or data["frame_time"] < 0
                    ):
                        raise ValueError("暂无新相机帧")
                    image = read_console(self.opener, "latest.jpg", 1_500_000)
                else:
                    image = self.io.jpeg().jpeg
                if not image.startswith(b"\xff\xd8") or len(image) > 1_500_000:
                    raise ValueError("无效预览帧")
                out["jpeg"] = base64.b64encode(image).decode("ascii")
            except Exception:
                out["camera_error"] = "相机帧不可用，正在重试"
        out["tick"] = self.token = now
        return out

    def close(self):
        self.drive.close()
        self.cancel.set()
        if self.busy():
            self.worker.join(timeout=1.0)


def live_main():
    from sensors import Inputs, rclpy

    rclpy.init(args=[])
    io = Inputs()
    feed = LiveFeed(io)
    try:
        print("LIDU READY", flush=True)
        while select.select([sys.stdin.buffer], [], [], 20)[0]:
            line = sys.stdin.buffer.readline(1024)
            if not line or not line.endswith(b"\n"):
                break
            cmd = json.loads(line)
            if cmd.get("close"):
                break
            try:
                if "version" not in io.latest or io.version() != "V1.6.0-17":
                    raise ValueError("等待匹配的 Vbot 版本与遥测")
                packet = feed.sample(cmd)
                text = json.dumps(
                    packet, allow_nan=False, ensure_ascii=False, separators=(",", ":")
                )
            except Exception as ex:
                feed.drive.halt("机载遥测异常")
                feed.token = None
                text = json.dumps(
                    {"error": str(ex)[:130] or "状态暂不可用"}, ensure_ascii=False
                )
            print("LIDU " + text, flush=True)
    finally:
        feed.close()
        io.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    live_main()
