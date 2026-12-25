"""Mac-only field console. Monitor SLAM without opening any robot control route."""

import argparse
import base64
import json
import math
import signal
import subprocess
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from vbot_link import IP, ROOT, open_link

HOST = "127.0.0.1"
PORT = 8791
URL = f"http://{HOST}:{PORT}/"
STALE = 2.6
clock = time.monotonic


def phase(info):
    s = info["s"]
    code = s["map_status"]
    if code == 5:
        return "保存失败", "原地停稳，先核对机载状态。不要重复提交。", "bad"
    if code == 3:
        return "正在保存", "保持静止，等待自动转入定位。不要重复提交。", "warn"
    if s["mode"] == 2 and code == 2:
        return "回环优化中", "请先停稳，等待机载优化结束。", "warn"
    if info.get("interrupted"):
        return "建图中断", "请停止移动，检查跟踪和建图会话。不会自动重启。", "bad"
    if not info["tracking"]:
        return "等待稳定跟踪", "请保持静止，等待里程计和雷达连续更新。", "warn"
    if not info["imu"] or s["lidar"] < 100:
        return "传感器数据异常", "请停止移动，检查雷达与 IMU。", "bad"
    if s["fault"] or not info["system_ok"]:
        return "检查设备状态", "请停止移动，核查系统与电池状态。", "bad"
    if s["charging"]:
        return "充电线已连接", "请保持静止，拔线后再准备。", "warn"
    if not info["service"]:
        return "未发现建图服务", "保持静止，等服务恢复后再检查。", "warn"
    if s["mode"] == 3 and code == 4 and s["loc"] == 3 and s["map"]:
        return "已定位", "核对地图名称和实际位置。正式采点前请复核起点及朝向。", "good"
    if s["mode"] == 3:
        return "等待定位", "先在已建图区域核对定位，暂不采点。", "warn"
    if info["posture"] != "站立":
        return "等待站稳", "保持现场监护，确认设备姿态和遥控器。", "warn"
    if s["mode"] == 2 and code == 1:
        if s["loc"] in (4, 6):
            return "跟踪异常", "停止移动，核对机载定位与跟踪。", "bad"
        return "正在建图", "由现场人员遥控，留意关键帧。到终点停稳后再保存。", "good"
    if s["mode"] == 1 and code == 0:
        if not info["stable"]:
            return "尚未建图", "到起点后停稳，机头对准出发方向，等待确认。", "warn"
        return (
            "起点待确认",
            "尚未建图。确认已到起点、遥控和急停可用后，在对话中请求开始。",
            "warn",
        )
    return "等待模式确认", "请保持静止，核对机载状态。", "warn"


class Record:
    def __init__(self, folder):
        self.folder = folder
        self.path = folder / "poses.jsonl"
        self.lock = threading.RLock()
        self.reason = "正在连接大头"
        self.data = {}
        self.sent = None
        self.previous = None
        self.trail = deque(maxlen=8000)
        self.grid = b""
        self.grid_id = 0
        self.grid_time = None
        self.meta = ""
        self.distance = 0.0
        self.ref = None
        self.segment = 0
        self.samples = self.still = 0
        self.interrupted = False
        self.mapping_started = False

    def lost(self, reason):
        with self.lock:
            self.reason = reason
            self.samples = self.still = 0
            self.previous = None
            self.grid = b""
            self.sent = None

    def accept(self, info, sent):
        if "error" in info or clock() - sent > STALE:
            self.lost(info.get("error") or "传输超时，请停止移动")
            return
        s = info["s"]
        if (
            s["version"] != "V1.6.0-17"
            or s["map"] == "LIDO_SIM_ONLY"
            or not all(
                math.isfinite(s[k])
                for k in ("x", "y", "yaw", "speed", "turn", "stamp", "battery")
            )
        ):
            self.lost("设备或位姿数据不符合要求")
            return
        with self.lock:
            ref = (s["mode"], s["seq"], s["map"])
            if self.ref != ref:
                if (
                    self.ref
                    and self.ref[0] == 2
                    and (
                        s["mode"] == 1
                        or (
                            s["mode"] == 2
                            and self.mapping_started
                            and self.ref[1] != s["seq"]
                        )
                    )
                ):
                    self.interrupted = True
                elif s["mode"] == 3 or (
                    s["mode"] == 2 and (not self.ref or self.ref[0] != 2)
                ):
                    self.interrupted = False
                if s["mode"] != 2:
                    self.mapping_started = False
                self.ref = ref
                self.previous = None
                self.trail.clear()
                self.distance = 0.0
                self.grid = b""
                self.meta = ""
                self.segment += 1
                self.samples = self.still = 0
            # Initial switch to mapping may report resetting, then a new odometry sequence.
            if (s["mode"], s["map_status"], s["odom"]) == (2, 1, 2):
                self.mapping_started = True
            last = self.previous
            xy = (s["x"], s["y"])
            if last:
                elapsed = info["odom_stamp"] - last["odom_stamp"]
                step = math.dist(xy, (last["s"]["x"], last["s"]["y"]))
                advanced = (
                    0 < elapsed <= 2.2
                    and s["stamp"] > last["s"]["stamp"]
                    and info["lidar_stamp"] > last["lidar_stamp"]
                    and step < max(1.0, elapsed * 2.5)
                )
                if not advanced:
                    self.samples = self.still = 0
            if s["odom"] == 2:
                self.samples += 1
            else:
                self.samples = 0
            self.still = (
                self.still + 1
                if s["speed"] <= 0.08 and abs(s["turn"]) <= 0.12 and self.samples
                else 0
            )
            if self.samples and (
                not self.trail or math.dist(self.trail[-1], xy) > 0.065
            ):
                if self.trail and self.samples > 1:
                    self.distance += math.dist(self.trail[-1], xy)
                self.trail.append(xy)
            if "png" in info:
                png = base64.b64decode(info.pop("png"), validate=True)
                if (
                    len(png) <= 5_000_000
                    and png.startswith(b"\x89PNG\r\n\x1a\n")
                    and s["mode"] in (2, 3)
                ):
                    self.grid_id += 1
                    self.grid = png
                    self.meta = info["grid_meta"]
                    self.grid_time = sent
                    file = self.folder / f"grid-{self.segment:03d}.png"
                    tmp = file.with_suffix(".tmp")
                    tmp.write_bytes(png)
                    tmp.replace(file)
                    file.with_suffix(".json").write_text(
                        json.dumps(
                            {
                                k: info[k]
                                for k in ("frame", "grid_meta", "grid_stamp", "s")
                            },
                            ensure_ascii=False,
                            indent=2,
                        )
                    )
            info.update(
                tracking=self.samples >= 3,
                stable=self.still >= 3,
                interrupted=self.interrupted,
                distance=round(self.distance, 2),
                ip=IP,
                segment=self.segment,
            )
            info["phase"], info["advice"], info["level"] = phase(info)
            with self.path.open("a", encoding="utf-8") as f:
                f.write(
                    json.dumps(
                        dict(info, received=time.time()),
                        allow_nan=False,
                        ensure_ascii=False,
                    )
                    + "\n"
                )
            self.previous = self.data = info
            self.reason = ""
            self.sent = sent

    def state(self):
        with self.lock:
            now = clock()
            age = now - self.sent if self.sent is not None else None
            d = dict(
                ip=IP,
                online=False,
                reason=self.reason or "数据超时，请停止移动并检查连接",
                age=age,
                s={},
                trail=[],
                grid=0,
                grid_age=None,
                grid_meta="",
                log=self.folder.name + "/poses.jsonl",
            )
            if age is not None and age < STALE and not self.reason:
                d.update(self.data)
                step = max(1, len(self.trail) // 950)
                d.update(
                    online=True,
                    age=round(age, 2),
                    reason="",
                    trail=list(self.trail)[::step],
                )
                if self.grid:
                    d.update(
                        grid=self.grid_id,
                        grid_age=round(now - self.grid_time, 1),
                        grid_meta=self.meta,
                    )
            return d


def receive(proc):
    while True:
        line = proc.stdout.readline(7_000_000)
        if not line or not line.endswith(b"\n"):
            raise EOFError
        if line.startswith(b"LIDU "):
            return line[5:].strip()


def worker(rec, proc, end):
    try:
        if receive(proc) != b"READY":
            raise EOFError
        while not end.is_set():
            sent = clock()
            proc.stdin.write(b"sample\n")
            proc.stdin.flush()
            rec.accept(json.loads(receive(proc)), sent)
            end.wait(max(0.05, 0.65 - (clock() - sent)))
    except (EOFError, BrokenPipeError):
        rec.lost("连接已中断，请停止移动并重新打开建图监看。")
    except Exception as exc:
        rec.lost("监看异常，请停止移动并核查记录。")
        print(type(exc).__name__, str(exc)[:100], flush=True)
    finally:
        proc.stdin.close()


def handler(rec, authority):
    class Page(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.headers.get("Host") != authority:
                return self.send_error(403)
            p = self.path.partition("?")[0]
            if p == "/":
                data = (ROOT / "lidu_sim" / "mapping.html").read_bytes()
                mime = "text/html; charset=utf-8"
            elif p == "/state":
                data = json.dumps(
                    rec.state(), ensure_ascii=False, allow_nan=False
                ).encode()
                mime = "application/json; charset=utf-8"
            elif p == "/grid.png":
                with rec.lock:
                    if not rec.state()["grid"]:
                        return self.send_error(404)
                    data = rec.grid
                mime = "image/png"
            elif p == "/favicon.ico":
                self.send_response(204)
                self.end_headers()
                return
            else:
                return self.send_error(404)
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; img-src 'self' blob: data:; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
            )
            self.end_headers()
            try:
                self.wfile.write(data)
            except OSError:
                pass

    return Page


def main():
    parser = argparse.ArgumentParser(description="只读建图监看")
    parser.add_argument("--no-open", action="store_true")
    args = parser.parse_args()
    name = time.strftime("现场-%Y%m%d-%H%M%S")
    folder = ROOT / "survey-log" / name
    rec = Record(folder)
    try:
        server = ThreadingHTTPServer((HOST, PORT), handler(rec, f"{HOST}:{PORT}"))
    except OSError:
        print("8791 端口占用，请先确认并结束原会话。")
        return 1
    end = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: end.set())
    server.timeout = 0.5
    folder.mkdir(parents=True, exist_ok=False)
    print("大头建图监看", IP, URL, "本地记录", folder, flush=True)
    proc = open_link(base64.b64encode((ROOT / "mapping_feed.py").read_bytes()) + b"\n")
    reader = threading.Thread(target=worker, args=(rec, proc, end), daemon=True)
    reader.start()
    if not args.no_open:
        webbrowser.open(URL)
    try:
        while not end.is_set() and reader.is_alive():
            server.handle_request()
    finally:
        end.set()
        server.server_close()
        reader.join(1.8)
        if proc.poll() is None:
            try:
                proc.wait(2)
            except subprocess.TimeoutExpired:
                proc.terminate()
        print("只读监看已结束，未切换建图模式。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
