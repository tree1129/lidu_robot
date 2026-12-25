"""Local transport for the independent, non-driving V2 event stream."""

import base64
import copy
import json
import subprocess
import threading
import time

import saved_track as track
from arrival_watch import LINES, RADIUS, ROUND
from field import save


def blank():
    return dict(
        round="",
        running=False,
        ready=False,
        nearest="",
        distance=None,
        radius=RADIUS,
        events=[],
        reason="开启后按大头的机载位置触发，不控制行走。",
    )


class ArrivalLink:
    def __init__(self, folder=None):
        self.folder = folder or track.ROOT / "arrival-runs"
        self.lock = threading.RLock()
        self.proc = None
        self.current = blank()
        self.last = 0
        self.closing = False

    def status(self):
        with self.lock:
            d = copy.deepcopy(self.current)
            if self.proc is not None:
                d["running"] = True
                if self.closing or time.monotonic() - self.last > 3:
                    d.update(
                        ready=False,
                        nearest="",
                        distance=None,
                        reason="正在暂停监听"
                        if self.closing
                        else "等待机载监听回执，请检查连接",
                    )
            for event in d["events"]:
                key = event["id"]
                event["url"] = ""
                if (
                    event["photo"] == "已保存"
                    and (self.folder / d["round"] / (key + ".jpg")).is_file()
                ):
                    event["url"] = f"/evidence/{d['round']}/{key}.jpg"
            return d

    def evidence(self, path):
        # Never accept a caller-supplied filesystem path, even on loopback.
        d = self.status()
        for e in d["events"]:
            if e["url"] and e["url"] == path:
                p = self.folder / d["round"] / (e["id"] + ".jpg")
                if (
                    not p.is_symlink()
                    and p.resolve().parent == self.folder.resolve() / d["round"]
                ):
                    return p.read_bytes()
        return None

    def receive(self, line):
        if not line.startswith(b"ARRIVAL "):
            return
        _, kind, data = line.split(b" ", 2)
        obj = json.loads(data)
        tag = obj["round"]
        if not ROUND.fullmatch(tag):
            raise ValueError("无效轮次")
        with self.lock:
            if kind == b"image":
                k = obj["id"]
                if k not in LINES or tag != self.current["round"]:
                    raise ValueError("照片与轮次不匹配")
                raw = base64.b64decode(obj["jpeg"], validate=True)
                if not (raw.startswith(b"\xff\xd8") and raw.endswith(b"\xff\xd9")):
                    raise ValueError("图片不完整")
                save(self.folder / tag / (k + ".jpg"), raw)
            elif kind == b"state":
                events = obj["events"]
                keys = set(e["id"] for e in events)
                if len(events) != len(keys) or not keys.issubset(LINES):
                    raise ValueError("到点列表异常")
                if events != self.current["events"] or tag != self.current["round"]:
                    save(
                        self.folder / tag / "events.json",
                        dict(round=tag, map=track.NAME, events=events),
                    )
                self.current = obj
                self.last = time.monotonic()

    def pump(self, proc):
        failed = False
        try:
            with proc.stdout as stdout:
                while True:
                    line = stdout.readline(2_000_000)
                    if not line:
                        break
                    if not line.endswith(b"\n"):
                        raise ValueError("消息超长")
                    self.receive(line)
        except (ValueError, KeyError, OSError, TypeError):
            failed = True
            proc.terminate()
        finally:
            if not proc.stdin.closed:
                proc.stdin.close()
            try:
                code = proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
                code = proc.wait()
            with self.lock:
                if self.proc is proc:
                    reason = (
                        "已暂停，保留本轮记录"
                        if self.closing and code == 0
                        else "监听已结束，请核对记录"
                        if code == 0
                        else "已有巡检或监听任务"
                        if code in (73, 74)
                        else "回执或本机存储异常，请核对机载记录"
                        if failed
                        else "监听连接已断开，请核对大头和传感器后继续监听"
                    )
                    self.current.update(
                        running=False,
                        ready=False,
                        reason=reason,
                        nearest="",
                        distance=None,
                    )
                    self.proc = None
                    self.closing = False

    def control(self, op):
        with self.lock:
            if op == "arrival-stop":
                if self.proc is None:
                    return dict(ok=True, message="已暂停")
                self.closing = True
                # EOF also stops the worker when the desk exits. No stop/motor RPC.
                if not self.proc.stdin.closed:
                    self.proc.stdin.close()
                return dict(ok=True, message="已请求暂停监听")
            if op not in ("arrival-start", "arrival-new") or self.proc is not None:
                return dict(ok=False, message="已有任务或操作不支持")
            if op == "arrival-new" and not self.current["round"]:
                return dict(ok=False, message="请先开启监听")
            action = "arrival-new" if op == "arrival-new" else "arrival-resume"
            proc = subprocess.Popen(
                track.command(action, True),
                cwd=track.ROOT,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
            )
            self.proc = proc
            self.closing = False
            self.last = time.monotonic()
            self.current.update(
                running=True, ready=False, reason="正在连接大头，校验 V2 实测点位…"
            )
            threading.Thread(target=self.pump, args=(proc,), daemon=True).start()
            return dict(ok=True, message="已请求机载监听，不控制行走。")
