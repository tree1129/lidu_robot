"""Loopback-only six-key controller. The SSH worker never receives arbitrary text."""
import argparse
import base64
from datetime import datetime
import json
import os
import secrets
import subprocess
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from manual_speaker import BANKS, phrase
from vbot_link import ROOT, open_link

HOST = "127.0.0.1"
PORT = 8803
URL = f"http://{HOST}:{PORT}"
TOKEN = secrets.token_hex(24)
PHOTO_DIR = ROOT.parent


def save_photo(directory, bank, number, encoded):
    raw = base64.b64decode(encoded, validate=True)
    if not (4 < len(raw) <= 4 * 1024 * 1024 and raw.startswith(b"\xff\xd8") and raw.endswith(b"\xff\xd9")):
        raise ValueError("照片不完整")
    label = "手动拍照" if bank == 2 else f"{number}_{BANKS[bank][number - 1][0]}"
    path = directory / f"大头_{datetime.now():%Y%m%d_%H%M%S_%f}_{label}.jpg"
    with path.open("xb") as file:
        try:
            file.write(raw)
            file.flush()
            os.fsync(file.fileno())
        except OSError:
            path.unlink(missing_ok=True)
            raise
    return path.name


class Panel:
    def __init__(self, directory=PHOTO_DIR):
        self.directory = directory
        self.camera = False
        self.lock = threading.RLock()
        self.proc = None
        self.busy = False
        self.last = None
        self.generation = 0
        self.heartbeat = 0
        self.block = "连接大头中"
        self.cooldown = 0
        self.started = 0

    def update(self, data):
        with self.lock:
            if "stamp" in data:
                self.stamp = data["stamp"]
                self.heartbeat = time.monotonic()
                self.block = data["block"]
                self.camera = data.get("camera", False)
            elif self.busy:
                if "result" in data:
                    self.finish(data["result"])
                elif "jpeg" in data and self.last["photo"] == "拍照中":
                    try:
                        filename = save_photo(self.directory, self.last["bank"], self.last["number"], data["jpeg"])
                    except (TypeError, ValueError):
                        self.last["photo"] = "照片损坏，未保存"
                    except OSError:
                        self.last["photo"] = "保存失败，请检查磁盘与目录权限"
                    else:
                        self.last.update(photo="已保存", filename=filename)
                elif "photo_error" in data and self.last["photo"] == "拍照中":
                    self.last["photo"] = data["photo_error"] + "，未保存"
                elif data.get("accepted"):
                    self.last["result"] = "设备已受理，等待播放回执"

    def finish(self, result):
        if self.last["photo"] == "拍照中":
            self.last["photo"] = "未收到照片"
        self.last.update(result=result, at=time.strftime("%H:%M:%S"))
        self.busy = False
        self.heartbeat = 0
        self.cooldown = time.monotonic() + 0.6

    def disconnect(self):
        with self.lock:
            if self.busy:
                self.finish("连接中断，未确认完成")
            self.proc = None
            self.heartbeat = 0
            self.block = "连接断开，正在重连"
            self.generation += 1

    def connect(self):
        source = base64.b64encode((ROOT / "manual_speaker.py").read_bytes()) + b"\n"
        while True:
            proc = None
            try:
                proc = open_link(source)
                with self.lock:
                    self.proc = proc
                    self.started = time.monotonic()
                for line in proc.stdout:
                    if line.startswith(b"PAD "):
                        self.update(json.loads(line[4:]))
            except (OSError, ValueError):
                pass
            finally:
                self.disconnect()
                if proc:
                    proc.stdin.close()
                    try:
                        proc.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
            time.sleep(3)

    def watch(self):
        while True:
            time.sleep(1)
            with self.lock:
                if self.proc and time.monotonic() - max(self.started, self.heartbeat) > 20:
                    self.proc.terminate()

    def state(self):
        with self.lock:
            now = time.monotonic()
            online = self.busy or bool(self.heartbeat and now - self.heartbeat < 1.8)
            status = self.block if online or not self.heartbeat else "等待连接恢复"
            if self.busy:
                status = "正在处理"
            elif now < self.cooldown:
                status = "准备下一条"
            if online and not status and not self.camera:
                status = "相机离线，仅播报"
            idle = online and not self.busy and now >= self.cooldown
            return dict(online=online, ready=idle and not self.block, shutter=idle and self.camera,
                        camera=online and self.camera, status=status or "语音与相机在线",
                        last=self.last and self.last.copy(), busy=self.busy,
                        generation=self.generation)

    def play(self, payload):
        if not isinstance(payload, dict) or set(payload) != {"bank", "number", "generation"}:
            raise ValueError
        bank, number = payload["bank"], payload["number"]
        action = "shutter" if phrase(bank, number) is None else "ready"
        with self.lock:
            if not self.state()[action] or payload["generation"] != self.generation:
                return False
            self.generation += 1
            self.busy = True
            self.started = time.monotonic()
            self.last = dict(bank=bank, number=number, at=time.strftime("%H:%M:%S"),
                             result="发送中", photo="拍照中", filename="")
            try:
                self.proc.stdin.write((json.dumps([bank, number, self.stamp]) + "\n").encode())
                self.proc.stdin.flush()
            except (OSError, ValueError):
                self.finish("连接中断，未确认完成")
                self.proc.terminate()
            return True


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, code, data):
        html = isinstance(data, str)
        body = (data if html else json.dumps(data, ensure_ascii=False)).encode()
        self.send_response(code)
        self.send_header("Content-Type", ("text/html" if html else "application/json") + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Content-Security-Policy", "default-src 'none'; connect-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        if self.headers.get("Host") != f"{HOST}:{PORT}":
            return self.reply(403, {})
        if self.path == "/":
            page = (ROOT / "manual_voice.html").read_text()
            return self.reply(200, page.replace("__TOKEN__", TOKEN).replace("__BANKS__", json.dumps(BANKS)))
        if self.path == "/state":
            return self.reply(200, self.server.panel.state())
        self.reply(404, {})

    def do_POST(self):
        if (self.path != "/play" or self.headers.get("Host") != f"{HOST}:{PORT}"
                or self.headers.get("Origin") != URL or self.headers.get("X-Voice-Key") != TOKEN
                or self.headers.get_content_type() != "application/json" or "Transfer-Encoding" in self.headers):
            return self.reply(403, {})
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 2 <= length <= 120:
                raise ValueError
            ok = self.server.panel.play(json.loads(self.rfile.read(length)))
        except (TypeError, ValueError):
            return self.reply(400, {})
        self.reply(202 if ok else 409, self.server.panel.state())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--open", action="store_true")
    args = parser.parse_args()
    with ThreadingHTTPServer((HOST, PORT), Handler) as http:
        panel = http.panel = Panel()
        for task in (panel.connect, panel.watch):
            threading.Thread(target=task, daemon=True).start()
        print("大头手动播报", URL)
        if args.open:
            webbrowser.open(URL)
        try:
            http.serve_forever()
        finally:
            if panel.proc:
                panel.proc.terminate()


if __name__ == "__main__":
    main()
