"""Onboard V2 proximity events. Inputs, a JPEG request and TTS only."""

import argparse
import base64
import json
import math
import queue
import re
import select
import sys
import threading
import time
from pathlib import Path

from announcements import ACCEPTED, FAILED, UNKNOWN, DeviceVoice
from field import ROOT, save, session_name
from route import located
from trial_start import MAP_NAME

RADIUS = 0.50
LINES = {
    **{
        f"P{i}": f"已到达{n}号签到点，已记录本地到点。"
        for i, n in enumerate("一二三四五", 1)
    },
    "BIN1": "到达一号垃圾桶巡检点，请检查垃圾是否满溢。",
    "BIKE": "到达自行车巡检点，请留意通道占用。",
    "FIRE": "巡检演练，此处为模拟异常火源点，请保持距离。",
    "ROAD": "到达道路障碍巡检点，请注意前方障碍，确认安全后绕行。",
    "BIN2": "到达二号垃圾桶巡检点，请及时清运垃圾，防止满溢。",
    "GREEN": "到达绿化带巡检点，请留意黑色异物。",
    "END": "已到达终点，请核对本轮巡检记录。",
}
ROUND = re.compile(r"[0-9]{8}-[0-9]{6}-[0-9]{6}")
PENDING = "拍摄中"
QUEUED = "待播报"


def invalid(s, now):
    if not s:
        return "等待新鲜机载位姿"
    if s["version"] != "V1.6.0-17":
        return "机载版本不符"
    if (
        s["map"] != MAP_NAME
        or s["mode"] != 3
        or s["map_status"] != 4
        or s["keyframes"] != 125
    ):
        return "等待加载 V2 比赛图"
    if not located(s, MAP_NAME):
        return "等待 V2 机载定位恢复"
    if s["fault"] or s["charging"]:
        return "电池报警或充电中，暂停触发"
    if (
        s["lidar"] < 100
        or not all(math.isfinite(s[k]) for k in ("x", "y", "stamp", "speed", "yaw"))
        or not -0.1 <= now - s["stamp"] <= 0.55
    ):
        return "等待新鲜定位和雷达数据"
    return ""


class Gate:
    """Two distinct in-radius TF updates after a continuous localization warmup."""

    def __init__(self, cfg):
        self.points = {
            p["id"]: (p["x"], p["y"]) for p in cfg["steps"] if p["id"] in LINES
        }
        if (
            cfg["map"] != MAP_NAME
            or self.points.keys() != LINES.keys()
            or len(cfg["steps"]) != 47
        ):
            raise ValueError("比赛点位不完整")
        self.reset("等待 V2 定位")

    def reset(self, reason):
        self.previous = self.inside = None
        self.count = 0
        self.info = dict(ready=False, reason=reason, nearest="", distance=None)

    def feed(self, s, now, done):
        err = invalid(s, now)
        if err:
            self.reset(err)
            return
        p = self.previous
        if p:
            dt = s["stamp"] - p["stamp"]
            ds = math.hypot(s["x"] - p["x"], s["y"] - p["y"])
            if (
                s["seq"] != p["seq"]
                or not 0 <= dt <= 0.55
                or ds > min(0.60, 0.12 + 2.5 * dt)
            ):
                self.reset("定位跳变，重新核对")
                return
            if dt == 0:
                return
        self.previous = dict(s)
        self.count += 1
        if self.count < 4:
            self.info["reason"] = "核对连续位姿"
            return
        d, key = min(
            (math.hypot(s["x"] - x, s["y"] - y), k) for k, (x, y) in self.points.items()
        )
        self.info = dict(
            ready=True, reason="正在监听到点", nearest=key, distance=round(d, 3)
        )
        if d > RADIUS or key in done:
            self.inside = None
            return
        if not self.inside or self.inside[0] != key:
            self.inside = key, s["stamp"]
        elif s["stamp"] - self.inside[1] >= 0.075:
            self.inside = None
            return key


class Book:
    """Claim before side effects. A prior uncertain playback is never sent twice."""

    def __init__(self, root, new=False):
        self.root = root
        pointer = root / "current.json"
        self.events = {}
        if new or not pointer.exists():
            self.name = session_name()
            self.folder = root / self.name
            self.folder.mkdir(mode=0o700, parents=True)
            self.commit()
            save(pointer, {"round": self.name})
        else:
            self.name = json.loads(pointer.read_text())["round"]
            if not ROUND.fullmatch(self.name):
                raise ValueError("无效轮次")
            self.folder = root / self.name
            document = json.loads((self.folder / "events.json").read_text())
            if document["map"] != MAP_NAME or document["round"] != self.name:
                raise ValueError("轮次与地图不匹配")
            for e in document["events"]:
                key = e["id"]
                if key not in LINES or key in self.events:
                    raise ValueError("无效到点记录")
                self.events[key] = e
            self.settle()

    def commit(self):
        save(
            self.folder / "events.json",
            dict(round=self.name, map=MAP_NAME, events=list(self.events.values())),
        )

    def settle(self):
        for key, e in self.events.items():
            if e["photo"] == PENDING:
                e["photo"] = (
                    "已保存" if (self.folder / (key + ".jpg")).is_file() else "未完成"
                )
            if e["voice"] in (ACCEPTED, QUEUED):
                e["voice"] = UNKNOWN
        self.commit()

    def claim(self, key, s):
        if key in self.events:
            return False
        self.events[key] = dict(
            id=key,
            time=time.strftime("%H:%M:%S"),
            stamp=s["stamp"],
            seq=s["seq"],
            x=s["x"],
            y=s["y"],
            yaw=s["yaw"],
            speech=LINES[key],
            photo=PENDING,
            voice=QUEUED,
        )
        self.commit()
        return True


def capture(io, gate, key, initial, cancel):
    # Never retry after leaving the zone or crossing a localization reset.
    x, y = gate.points[key]

    def at_point(s):
        return (
            not invalid(s, time.time())
            and s["seq"] == initial["seq"]
            and 0 <= s["stamp"] - initial["stamp"] <= 1.5
            and math.hypot(x - s["x"], y - s["y"]) <= RADIUS
        )

    for _ in range(2):
        if cancel.is_set():
            break
        s = io.status()
        if not at_point(s):
            break
        try:
            frame = io.jpeg()
        except (RuntimeError, ValueError):
            continue
        # The camera service can return the previous frame. Verify its acquisition
        # time against the in-zone pose rather than the end of JPEG processing.
        if (
            frame.ts < initial["stamp"] - 0.09
            or abs(frame.ts - s["stamp"]) > 0.45
            or not frame.jpeg.startswith(b"\xff\xd8")
            or not frame.jpeg.endswith(b"\xff\xd9")
        ):
            continue
        post = io.status()
        if invalid(post, time.time()) or post["seq"] != s["seq"]:
            break
        if frame.ts > s["stamp"] + 0.1 and not at_point(post):
            break
        return frame
    raise RuntimeError("没有取得点位内的新鲜照片")


class Actions:
    def __init__(self, io, gate):
        self.io, self.gate = io, gate
        self.cancel = threading.Event()
        self.speech, self.camera, self.results = (
            queue.Queue(),
            queue.Queue(),
            queue.Queue(),
        )
        self.threads = [
            threading.Thread(target=self.work, args=(kind, q), daemon=True)
            for kind, q in (("voice", self.speech), ("photo", self.camera))
        ]
        for th in self.threads:
            th.start()

    def enqueue(self, key, s):
        self.camera.put((key, s))
        self.speech.put((key, s))

    def work(self, kind, q):
        voice = None
        while not self.cancel.is_set():
            try:
                key, s = q.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                if kind == "photo":
                    result = capture(self.io, self.gate, key, s, self.cancel)
                else:
                    if voice is None:
                        voice = DeviceVoice(self.io.node)

                    def accepted(key=key):
                        self.results.put((key, "voice", ACCEPTED))

                    result = voice.speak(LINES[key], accepted, self.cancel)
            except Exception as exc:
                result = FAILED if kind == "voice" else "拍摄失败"
                print(key, kind, type(exc).__name__, str(exc)[:120], file=sys.stderr)
            self.results.put((key, kind, result))

    def close(self):
        self.cancel.set()
        for th in self.threads:
            th.join(5)


def send(kind, data):
    print(
        "ARRIVAL "
        + kind
        + " "
        + json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")),
        flush=True,
    )


def image(book, key):
    jpg = (book.folder / (key + ".jpg")).read_bytes()
    send(
        "image",
        dict(round=book.name, id=key, jpeg=base64.b64encode(jpg).decode("ascii")),
    )


def collect(book, actions, transmit=True):
    updated = False
    while not actions.results.empty():
        key, kind, result = actions.results.get_nowait()
        event = book.events[key]
        if kind == "photo" and not isinstance(result, str):
            try:
                save(book.folder / (key + ".jpg"), result.jpeg)
            except OSError:
                event[kind] = "存储失败"
            else:
                event.update(photo="已保存", photo_stamp=result.ts)
                if transmit:
                    image(book, key)
        else:
            event[kind] = result
        book.commit()
        updated = True
    return updated


def run(io, cfg, new):
    gate = Gate(cfg)
    book = Book(ROOT / "arrival-runs", new)

    def publish(running):
        send(
            "state",
            dict(
                **gate.info,
                round=book.name,
                running=running,
                radius=RADIUS,
                events=list(book.events.values()),
            ),
        )

    publish(True)
    for key, e in book.events.items():
        if e["photo"] == "已保存":
            image(book, key)
    actions = Actions(io, gate)
    next_report = 0
    deadline = time.monotonic() + 7200
    try:
        while time.monotonic() < deadline:
            if select.select([sys.stdin], [], [], 0.045)[0]:
                break  # Explicit stop or the controlling SSH session closed.
            dirty = collect(book, actions)
            try:
                s = io.status()
            except Exception:
                s = None
            key = gate.feed(s, time.time(), book.events)
            if key and book.claim(key, s):
                actions.enqueue(key, s)
                dirty = True
            if dirty or time.monotonic() >= next_report:
                publish(True)
                next_report = time.monotonic() + 0.4
    finally:
        actions.close()
        collect(book, actions, False)
        book.settle()
        gate.reset("已暂停，保留本轮记录")
        publish(False)


def main():
    from trial_route import load_trial
    from sensors import Inputs, rclpy

    parser = argparse.ArgumentParser()
    parser.add_argument("route", type=Path)
    parser.add_argument("action", choices=("resume", "new", "probe"))
    args = parser.parse_args()
    cfg = load_trial(args.route)
    rclpy.init(args=[])
    io = None
    try:
        io = Inputs()
        io.wait_ready()
        if args.action == "probe":
            gate = Gate(cfg)
            s = io.status()
            print(
                "只读探测",
                len(gate.points),
                invalid(s, time.time()) or "V2定位正常",
                "相机",
                io.client.service_is_ready(),
                "语音",
                any(
                    n == "/set_speak" for n, _ in io.node.get_service_names_and_types()
                ),
            )
            return
        run(io, cfg, args.action == "new")
    finally:
        if io:
            io.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
