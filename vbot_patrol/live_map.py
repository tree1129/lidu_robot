"""Local Vbot map with one-shot, supervised short-distance departure."""

import argparse
import base64
import json
import math
import secrets
import signal
import subprocess
import sys
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from announcements import LINES
from straight import ACTIVE, DISTANCES, LEASE_S
from vbot_link import IP, open_link

ROOT = Path(__file__).resolve().parent
HOST = "127.0.0.1"
PORT = 8791
STALE = 3.0
MONITOR_IDLE = 180
SESSION_MAX = 2 * 3600
clock = time.monotonic


def make_page(token):
    folder = ROOT / "lidu_sim"
    template = (folder / "live.html").read_text()
    # Use exactly the same vector layers as the existing simulation. No player code.
    demo = (folder / "丽都巡检模拟地图.html").read_text()
    svg = demo.split('<div class="frame">', 1)[1].split("</svg>", 1)[0] + "</svg>"
    raw = demo.split('<script type="application/json" id="payload">', 1)[1].split(
        "</script>", 1
    )[0]
    data = json.loads(raw)
    data.pop("photos", None)
    payload = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace(
        "<", "\\u003c"
    )
    if any(k not in template for k in ("MAP_INLINE", "ROUTE_DATA", "SESSION_TOKEN")):
        raise RuntimeError("真机界面模板缺少字段")
    return (
        template.replace("MAP_INLINE", svg)
        .replace("ROUTE_DATA", payload)
        .replace("SESSION_TOKEN", token)
        .encode()
    )


def remote_source():
    source = "\n".join(
        (ROOT / file).read_text()
        for file in (
            "live_mission.py",
            "straight.py",
            "straight_ros.py",
            "live_feed.py",
        )
    )
    return base64.b64encode(source.encode()) + b"\n"


def read_packet(pipe):
    while True:
        line = pipe.readline(3_000_000)
        if not line or not line.endswith(b"\n"):
            raise EOFError("SSH 连接已结束，请重新打开真机地图")
        if line.startswith(b"LIDU "):
            return line[5:].strip()


class Link:
    def __init__(self):
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.wake = threading.Event()
        self.now = self.seen = clock()
        self.last = None
        self.tick = None
        self.packet = {}
        self.reason = "正在通过 SSH 连接机器狗"
        self.camera = False
        self.image = b""
        self.image_time = 0
        self.frame = 0
        self.generation = 0
        self.pending = None
        self.inflight = False
        self.trail = deque(maxlen=450)
        self.reference = None
        self.request_time = -10
        self.ended = False
        self.action = None
        self.dispatching = ""
        self.lease = None
        self.last_pulse = 0.0
        self.renew = False
        self.queued_at = 0.0

    def driving(self):
        return bool(
            self.action
            or self.dispatching
            or self.lease
            or self.packet.get("drive", {}).get("phase") in ACTIVE
        )

    def halt(self):
        self.lease = None
        self.renew = False
        self.action = {"op": "halt"}
        self.wake.set()

    def snapshot(self):
        with self.lock:
            now = clock()
            age = now - self.last if self.last is not None else 999
            online = age <= STALE and not self.reason and not self.stop.is_set()
            data = dict(
                ip=IP,
                online=online,
                age=round(age, 2) if self.last is not None else None,
                reason="" if online else self.reason or "遥测超时，停止显示旧数据",
                s={},
                trail=[],
                voice_ready=False,
                voice=None,
                busy=False,
                camera=False,
                frame=0,
                camera_error="",
                mission=None,
                preview=False,
            )
            if online:
                data.update(self.packet)
                data.update(trail=list(self.trail), camera=self.camera)
                if self.driving():
                    data.update(busy=True, voice_ready=False)
                    d = dict(data.get("drive") or {}, can_set=False)
                    op = (self.action or {}).get("op", self.dispatching)
                    if op == "origin":
                        d.update(phase="arming", reason="核对起点和朝向", ticket="")
                    if op == "launch":
                        d.update(
                            phase="starting",
                            reason="等待控制页面心跳与机载复核",
                            ticket="",
                        )
                    if op == "halt":
                        d.update(
                            phase="stopping",
                            reason="正在取消或停止，请核对现场",
                            ticket="",
                        )
                    data["drive"] = d
                if self.pending or self.inflight:
                    data.update(
                        busy=True,
                        voice_ready=False,
                        voice=dict(
                            point=self.pending or self.inflight or "",
                            voice="播报中",
                            speech="等待机载回执",
                        ),
                    )
                if self.camera and self.image and now - self.image_time < STALE:
                    data["frame"] = self.frame
                elif (
                    self.camera
                    and now - self.image_time >= STALE
                    and not data.get("camera_error")
                ):
                    data["camera_error"] = "等待机载画面"
            return data

    def reset(self, reason):
        with self.lock:
            if self.driving():
                self.halt()
            self.dispatching = ""
            self.reason = reason
            self.last = self.tick = None
            self.reference = None
            self.trail.clear()
            self.packet = {}
            self.pending = None
            self.inflight = False
            self.camera = False
            self.generation += 1
            self.image = b""

    def request(self, path, body):
        with self.lock:
            if not isinstance(body, dict):
                raise ValueError("无效请求")
            if path == "/halt" and not body:
                self.halt()
                return
            if path == "/disconnect" and not body:
                self.stop.set()
                self.wake.set()
                return
            if (
                path == "/camera"
                and body == {"enabled": False}
                and body["enabled"] is False
            ):
                self.camera = False
                self.image = b""
                self.generation += 1
                return
            s = self.snapshot()
            if not s["online"]:
                raise ValueError("请等待真机连接")
            d = s.get("drive", {})
            now = clock()
            if path == "/pulse" and set(body) == {"lease"}:
                if not self.lease or body["lease"] != self.lease:
                    raise ValueError("本次控制已结束")
                if now - self.last_pulse >= LEASE_S or now - self.last > 0.50:
                    self.halt()
                    raise ValueError("心跳或设备连接超时")
                self.last_pulse = now
                self.renew = True
            elif path == "/depart" and set(body) == {"ticket", "confirm"}:
                if (
                    body["confirm"] is not True
                    or not d.get("ticket")
                    or body["ticket"] != d["ticket"]
                    or d.get("phase") != "ready"
                    or not d.get("expires", 0) > 0.6
                    or now - self.last > 0.43
                    or self.lease
                    or self.action
                    or self.dispatching
                    or self.camera
                    or self.pending
                    or self.inflight
                ):
                    raise ValueError("起点或出发确认已失效，请核对设备并重设起点")
                self.lease = secrets.token_hex(16)
                self.last_pulse = self.queued_at = now
                self.renew = False
                self.action = dict(op="launch", ticket=d["ticket"], confirm=True)
                self.wake.set()
                return {"lease": self.lease}
            elif self.driving():
                raise ValueError("短距测试已占用，请先停止或取消起点")
            elif path == "/origin" and set(body) == {"cm"}:
                if type(body["cm"]) != int or body["cm"] not in DISTANCES:
                    raise ValueError("请选择 30、50 或 100 厘米")
                if (
                    s["busy"]
                    or self.camera
                    or now - self.last > 1.0
                    or d.get("can_set") is not True
                ):
                    raise ValueError(d.get("reason") or "请先确认站姿、净空与控制权")
                self.action = dict(op="origin", cm=body["cm"])
                self.queued_at = now
            elif (
                path == "/voice"
                and set(body) == {"point"}
                and isinstance(body["point"], str)
                and body["point"] in LINES
            ):
                if s["busy"] or not s["voice_ready"] or clock() - self.request_time < 2:
                    raise ValueError("请确认机器狗静止、空闲，且语音服务就绪")
                self.pending = body["point"]
                self.request_time = clock()
            elif (
                path == "/camera"
                and set(body) == {"enabled"}
                and body["enabled"] is True
            ):
                self.camera = True
                self.generation += 1
            else:
                raise ValueError("不支持该操作或参数")
            self.wake.set()

    def poll_request(self):
        with self.lock:
            if clock() - self.seen > 12 and self.camera:
                self.camera = False
                self.image = b""
                self.generation += 1
            if self.last and clock() - self.last > STALE:
                self.reset("遥测超时，等待恢复")
            cmd = dict(tick=self.tick, camera=self.camera)
            if self.lease and clock() - self.last_pulse >= LEASE_S:
                self.halt()
            if (
                self.action
                and self.action["op"] != "halt"
                and clock() - self.queued_at > 0.60
            ):
                self.halt()
            if self.action and (self.action["op"] != "launch" or self.renew):
                cmd.update(self.action)
                self.dispatching = self.action["op"]
                self.action = None
                self.renew = False
            elif self.lease and self.renew:
                cmd["op"] = "beat"
                self.renew = False
            if self.pending:
                if clock() - self.request_time < STALE:
                    cmd["point"] = self.pending
                    self.inflight = self.pending
                self.pending = None
            return cmd, self.generation

    def accept(self, packet, sent, generation):
        with self.lock:
            if clock() - sent > STALE:
                self.reset("传输延迟过大，等待新数据")
                return
            if packet.get("error"):
                self.reset(packet["error"])
                return
            s = packet["s"]
            if s["version"] != "V1.6.0-17" or s.get("map") == "LIDO_SIM_ONLY":
                self.reset("设备版本或数据来源不符合要求")
                return
            values = [
                s[k] for k in ("stamp", "x", "y", "yaw", "battery", "speed", "turn")
            ]
            if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
                self.reset("机载数据无效")
                return
            self.inflight = False
            self.dispatching = ""
            phase = packet.get("drive", {}).get("phase")
            if self.lease and not self.action and phase not in ("starting", "running"):
                self.lease = None
                self.renew = False
            if phase in ("starting", "running") and not self.lease:
                self.halt()
            self.tick = packet.pop("tick")
            self.reason = ""
            self.last = sent
            ref = tuple(s.get(k) for k in ("seq", "map", "mode", "loc", "map_status"))
            row = [s["stamp"], s["x"], s["y"]]
            if self.reference != ref or (
                self.trail
                and (
                    row[0] < self.trail[-1][0]
                    or math.dist(row[1:], self.trail[-1][1:]) > 1.0
                )
            ):
                self.trail.clear()
            self.reference = ref
            if not self.trail or row[0] > self.trail[-1][0]:
                self.trail.append(row)
            img = packet.pop("jpeg", None)
            if self.camera and generation == self.generation and img:
                decoded = base64.b64decode(img, validate=True)
                if decoded.startswith(b"\xff\xd8") and len(decoded) <= 1_500_000:
                    self.image = decoded
                    self.frame += 1
                    self.image_time = sent
            if packet.get("camera_error"):
                self.image = b""
            self.packet = packet

    def run(self, proc):
        try:
            if read_packet(proc.stdout) != b"READY":
                raise RuntimeError("启动机载读取程序失败")
            while not self.stop.is_set():
                self.wake.clear()
                cmd, generation = self.poll_request()
                sent = clock()
                proc.stdin.write(json.dumps(cmd).encode() + b"\n")
                proc.stdin.flush()
                packet = json.loads(read_packet(proc.stdout))
                self.accept(packet, sent, generation)
                with self.lock:
                    period = 0.14 if self.driving() else 0.68
                self.wake.wait(max(0.045, period - (clock() - sent)))
        except (OSError, ValueError, RuntimeError, EOFError, KeyError, TypeError) as ex:
            print("机载连接结束", str(ex), flush=True)
            self.reset("SSH 已断开，请重新打开真机地图")
        finally:
            self.ended = True
            try:
                proc.stdin.close()
            except OSError:
                pass


def handler(link, page, token, authority):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def setup(self):
            super().setup()
            self.connection.settimeout(5)

        def send(self, status, body, kind="application/json; charset=utf-8"):
            if isinstance(body, dict):
                body = json.dumps(body, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'none'; img-src 'self' data: blob:; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'; base-uri 'none'; frame-ancestors 'none'; form-action 'none'",
            )
            self.end_headers()
            try:
                self.wfile.write(body)
            except OSError:
                pass

        def allowed(self):
            return (
                self.headers.get("Host") == authority
                and self.headers.get("Origin", "http://" + authority)
                == "http://" + authority
                and self.headers.get("Sec-Fetch-Site")
                not in ("cross-site", "same-site")
            )

        def do_GET(self):
            path = self.path.split("?")[0]
            if not self.allowed() and not (
                path == "/"
                and self.headers.get("Host") == authority
                and self.headers.get("Sec-Fetch-Mode") == "navigate"
            ):
                return self.send(403, {})
            if path == "/":
                link.seen = clock()
                return self.send(200, page, "text/html; charset=utf-8")
            if path == "/state":
                link.seen = clock()
                return self.send(200, link.snapshot())
            if path == "/frame.jpg":
                with link.lock:
                    image = link.image if link.snapshot()["frame"] else None
                if image:
                    return self.send(200, image, "image/jpeg")
            if path == "/favicon.ico":
                return self.send(204, b"")
            return self.send(404, {})

        def do_POST(self):
            if (
                not self.allowed()
                or self.headers.get("Origin") != "http://" + authority
                or self.headers.get("X-Lidu-Token") != token
                or self.headers.get_content_type() != "application/json"
            ):
                return self.send(403, {"error": "请求来源不匹配，请刷新页面"})
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if size <= 0 or size > 128 or "Transfer-Encoding" in self.headers:
                    raise ValueError("无效请求")
                reply = link.request(self.path, json.loads(self.rfile.read(size)))
                return self.send(200, {"ok": True, **(reply or {})})
            except (ValueError, TypeError) as e:
                return self.send(400, {"error": str(e)[:90]})

    return Handler


def main():
    parser = argparse.ArgumentParser(
        description="维他动力真机地图、试听与现场监护短距纠偏"
    )
    parser.add_argument("--no-open", action="store_true")
    args = parser.parse_args()
    token = secrets.token_urlsafe(32)
    link = Link()
    page = make_page(token)
    authority = f"{HOST}:{PORT}"
    url = "http://" + authority + "/"
    try:
        server = ThreadingHTTPServer(
            (HOST, PORT), handler(link, page, token, authority)
        )
    except OSError:
        print(f"端口 {PORT} 已占用，请查看已打开的真机地图或关闭旧会话。")
        return 1
    server.timeout = 0.4

    def stop(*_):
        link.stop.set()
        link.wake.set()

    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, stop)
    print("正在连接", IP, "。请在终端完成 SSH 登录。", flush=True)
    child = open_link(remote_source())
    reader = threading.Thread(target=link.run, args=(child,), daemon=True)
    reader.start()
    print("真机地图", url, "　关闭终端或在页面中断开即可结束。", flush=True)
    if not args.no_open:
        webbrowser.open(url)
    try:
        while not link.stop.is_set() and not link.ended:
            if clock() - link.seen > MONITOR_IDLE or clock() - link.now > SESSION_MAX:
                break
            server.handle_request()
    finally:
        stop()
        server.server_close()
        reader.join(timeout=2.5)
        if child.poll() is None:
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                child.terminate()
                try:
                    child.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
        print("已结束真机地图连接。", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
