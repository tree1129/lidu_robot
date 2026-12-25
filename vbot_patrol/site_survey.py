"""Store measured samples on the Mac, independent of motion and SLAM control."""

import argparse
import http.client
import json
import math
import re
import secrets
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from field import save
from route import STOPS, estimate, located
from vbot_link import IP, ROOT

PORT = 8792
HOST = "127.0.0.1"
LABELS = dict(STOPS, P3="第三处签到贴纸中心", V="加一个途经点")
NOW = time.monotonic


def options_for(points, mapping=False):
    ids = [p["id"] for p in points if not p["id"].startswith("V-")]
    if mapping:
        order = [k for k, _ in STOPS]
        order.insert(order.index("FIRE"), "P3")
        keys = [k for k in order if k not in ids] + ["V"] if ids else ["S"]
        return [dict(id=k, label=LABELS[k]) for k in keys]
    left = [key for key, _ in STOPS if key not in ids]
    if not left:
        return []
    opts = left[:1]
    if "P2" in ids and "P3" not in ids:
        if opts[0] == "P4":
            opts = []
        opts.append("P3")
    if ids:
        opts.append("V")
    return [dict(id=k, label=LABELS[k]) for k in opts]


def same_mapping(row, binding):
    s = row["s"]
    return (
        row.get("log") == binding["log"]
        and row.get("segment") == binding["segment"]
        and s["seq"] == binding["seq"]
        and s["stamp"] >= binding["stamp"]
        and (s["mode"], s["map_status"], s["odom"]) == (2, 1, 2)
        and not s["map"]
        and s["loc"] not in (4, 6)
        and row.get("tracking")
        and not row.get("interrupted")
    )


def check(row, name, binding=None):
    s = row["s"]
    if not row.get("online") or row.get("ip") != IP or row.get("age", 99) > 1.7:
        return "监看连接中断或数据过期，请停稳并检查连接"
    if binding:
        if not same_mapping(row, binding):
            return "本轮建图已结束、会话已变化或跟踪异常，暂停记录草稿"
    elif s["map"] != name or s["mode"] != 3 or s["map_status"] != 4:
        return "请核对机载地图，当前不可采点"
    elif not located(s, name) or not row.get("tracking") or row.get("interrupted"):
        return (
            "等待地图重定位，暂不记录"
            if s["loc"] == 5
            else "地图定位未就绪，请停稳。仅有里程计时不写正式点位"
        )
    if not row["system_ok"] or row["posture"] != "站立" or s["charging"] or s["fault"]:
        return "请检查站姿、系统和电池状态"
    if (
        not row["imu"]
        or s["lidar"] < 100
        or not all(
            math.isfinite(s[k]) for k in ("x", "y", "yaw", "stamp", "turn", "speed")
        )
    ):
        return "传感器异常，请检查雷达和惯导"
    if not 0 <= s["speed"] <= 0.08 or abs(s["turn"]) > 0.12:
        return "请停稳后采集"
    return ""


def measure(samples):
    if len(samples) < 6:
        raise ValueError("等候连续 6 帧有效定位，请原地停稳")
    recent = list(samples)[-6:]
    if any(
        not 0.15 <= b["stamp"] - a["stamp"] <= 1.45 or a["seq"] != b["seq"]
        for a, b in zip(recent, recent[1:])
    ):
        raise ValueError("定位时间或参考系不连续")
    return estimate([(t["x"], t["y"], t["yaw"]) for t in recent])


def read_monitor():
    c = http.client.HTTPConnection(HOST, 8791, timeout=0.9)
    try:
        c.request("GET", "/state")
        r = c.getresponse()
        if r.status != 200:
            raise ValueError("监看不可用")
        d = json.loads(r.read(1_000_000))
        if not d.get("online") or not d.get("s") or not d.get("log"):
            raise ValueError("等待建图监看")
        return d
    finally:
        c.close()


class Store:
    def __init__(self, name, folder, reference, binding=None):
        self.name = name
        self.binding = binding
        source = "mapping-draft" if binding else "field-session"
        self.folder = folder
        self.file = folder / "points.partial"
        self.reference = reference
        self.lock = threading.RLock()
        self.samples = deque(maxlen=6)
        self.trail = deque(maxlen=1800)
        self.row = None
        self.received = None
        self.seen = None
        self.ref = None
        self.warning = "正在连接机载监看"
        self.doc = dict(
            map=name,
            source=source,
            binding=binding,
            ip=IP,
            version=0,
            points=[],
            history=[],
            last="",
        )
        if self.file.exists():
            self.doc = json.loads(self.file.read_text())
            if (
                self.doc["map"] != name
                or self.doc["source"] != source
                or self.doc.get("binding") != binding
                or self.doc["ip"] != IP
            ):
                raise ValueError("会话与地图不一致")
        else:
            save(self.file, self.doc)

    def refresh(self):
        try:
            sent = NOW()
            d = read_monitor()
            s = d["s"]
            problem = check(d, self.name, self.binding)
            ref = (s["map"], s["mode"], s["seq"], d["log"])
            with self.lock:
                if self.ref != ref:
                    self.samples.clear()
                    self.seen = None
                    self.trail.clear()
                if self.seen is not None and (
                    s["stamp"] < self.seen or s["stamp"] - self.seen > 1.45
                ):
                    self.samples.clear()
                if problem:
                    self.samples.clear()
                if s["stamp"] != self.seen:
                    if not problem:
                        self.samples.append(s)
                    if self.binding:
                        self.trail.clear()
                        if same_mapping(d, self.binding) and d.get("ip") == IP:
                            self.trail.extend(d.get("trail", []))
                    elif located(s, self.name) and d["tracking"]:
                        xy = (s["x"], s["y"])
                        if not self.trail or math.dist(xy, self.trail[-1]) > 0.10:
                            self.trail.append(xy)
                    self.seen = s["stamp"]
                    self.received = sent - d["age"]
                self.row = d
                self.ref = ref
                self.warning = problem
        except (OSError, http.client.HTTPException, ValueError, TypeError, KeyError):
            with self.lock:
                self.row = None
                self.samples.clear()
                self.warning = "等待 8791 建图监看恢复，请停稳"

    def watch(self):
        while True:
            self.refresh()
            time.sleep(0.21)

    def state(self):
        with self.lock:
            online = bool(
                self.row and self.received is not None and NOW() - self.received < 1.75
            )
            points = self.doc["points"]
            opts = options_for(points, bool(self.binding))
            d = self.row if online else {}
            problem = self.warning if online else "监看未连接或状态过期，请停止移动"
            if not problem:
                try:
                    measure(self.samples)
                except ValueError as ex:
                    problem = str(ex)
            if not opts:
                problem = "本轮记录完毕，待核对签到半径和路线"
            return dict(
                mapping=bool(self.binding),
                online=online,
                reason=problem,
                ready=not problem,
                advice=problem
                or (
                    "已停稳。按现场标识选择点名，记录建图草稿。"
                    if self.binding
                    else "已停稳。确认所选点与现场一致后记录。"
                ),
                ip=IP,
                map=self.name,
                posture=d.get("posture", ""),
                s=d.get("s", {}),
                next=opts[0] if opts else None,
                options=opts,
                points=points,
                version=self.doc["version"],
                reference=self.reference,
                trail=list(self.trail) if online else [],
                busy=False,
                last=self.doc["last"],
            )

    def change(self, path, data):
        with self.lock:
            if (
                type(data) != dict
                or type(data.get("version")) != int
                or data["version"] != self.doc["version"]
            ):
                raise ValueError("记录已更新，请核对当前点位")
            points = self.doc["points"][:]
            version = self.doc["version"] + 1
            if path == "/undo" and set(data) == {"version"} and points:
                old = points.pop()
                msg = "已撤回 " + old["id"]
                event = dict(op="undo", id=old["id"])
            elif path == "/capture" and set(data) == {"version", "id"}:
                d = self.state()
                if not d["ready"]:
                    raise ValueError(d["advice"])
                key = data["id"]
                if key not in [i["id"] for i in d["options"]]:
                    raise ValueError("请按照现场顺序记录")
                p = measure(self.samples)
                if self.binding:
                    s = self.samples[-1]
                    p.update(
                        stamp=s["stamp"],
                        distance=self.row["distance"],
                        keyframes=s["keyframes"],
                        verified=False,
                    )
                    if (
                        points
                        and math.hypot(
                            points[-1]["x"] - p["x"], points[-1]["y"] - p["y"]
                        )
                        < 0.25
                    ):
                        raise ValueError(
                            "距上一点不足 25 厘米，请核对点位；如需重采请先撤销上一点"
                        )
                elif points:
                    last = points[-1]
                    if (
                        not 0.25
                        <= math.hypot(last["x"] - p["x"], last["y"] - p["y"])
                        <= 25
                    ):
                        raise ValueError(
                            "相邻点需要间隔 0.25 至 25 米，过远请先采途中点"
                        )
                label = LABELS[key]
                if key == "V":
                    key = "V-" + str(version)
                p.update(id=key, label=label)
                points.append(p)
                msg = f"已记录 {key}　X {p['x']:.2f} m　Y {p['y']:.2f} m　朝向 {p['yaw']:.1f}°"
                event = dict(op="capture", point=p, samples=list(self.samples))
            else:
                raise ValueError("不支持的操作")
            doc = dict(
                self.doc,
                points=points,
                version=version,
                last=msg,
                history=self.doc["history"]
                + [dict(event, version=version, time=time.time())],
            )
            save(self.file, doc)
            self.doc = doc
            self.samples.clear()
            return msg


def handler(store, token, authority, folder):
    class Page(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def setup(self):
            super().setup()
            self.connection.settimeout(4)

        def reply(self, data, status=200, mime="application/json; charset=utf-8"):
            if isinstance(data, dict):
                data = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(status)
            for k, v in {
                "Content-Type": mime,
                "Content-Length": str(len(data)),
                "Cache-Control": "no-store",
                "X-Frame-Options": "DENY",
                "Cross-Origin-Resource-Policy": "same-origin",
                "Content-Security-Policy": "default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'; img-src 'self' data: blob:; base-uri 'none'; frame-ancestors 'none'; form-action 'none'",
            }.items():
                self.send_header(k, v)
            self.end_headers()
            try:
                self.wfile.write(data)
            except OSError:
                pass

        def do_GET(self):
            if self.headers.get("Host") != authority:
                return self.reply({}, 403)
            path = self.path.partition("?")[0]
            if path == "/":
                return self.reply(
                    (ROOT / "lidu_sim" / "survey.html")
                    .read_text()
                    .replace("SESSION_TOKEN", token)
                    .encode(),
                    mime="text/html; charset=utf-8",
                )
            if path == "/state":
                return self.reply(store.state())
            if path == "/grid.png" and not store.binding:
                return self.reply((folder / "grid.png").read_bytes(), mime="image/png")
            if path == "/favicon.ico":
                return self.reply(b"", 204)
            return self.reply({}, 404)

        def do_POST(self):
            if (
                self.headers.get("Host") != authority
                or self.headers.get("Origin") != "http://" + authority
                or self.headers.get("X-Lidu-Token") != token
                or self.headers.get_content_type() != "application/json"
            ):
                return self.reply(dict(error="来源无效，请刷新"), 403)
            try:
                n = int(self.headers.get("Content-Length", 0))
                if not 0 < n <= 128 or "Transfer-Encoding" in self.headers:
                    raise ValueError("请求格式无效")
                data = json.loads(self.rfile.read(n))
                msg = store.change(self.path, data)
                return self.reply(dict(ok=True, message=msg))
            except (ValueError, TypeError, KeyError, OSError) as ex:
                return self.reply(dict(error=str(ex)[:120]), 400)

    return Page


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-open", action="store_true")
    parser.add_argument("--map")
    parser.add_argument(
        "--mapping", action="store_true", help="记录建图中的临时点位，需指定 --map"
    )
    parser.add_argument("--session", default="field")
    args = parser.parse_args()
    if args.mapping and not args.map:
        raise SystemExit("请指定本轮建图会话名 --map")
    if not args.map:
        current = read_monitor()["s"]
        if current["mode"] != 3 or current["map_status"] != 4 or not current["map"]:
            raise SystemExit("地图尚未保存。请先完成建图，再打开正式采点。")
        args.map = current["map"]
    if not all(
        re.fullmatch("[A-Za-z0-9_-]{1,64}", k) for k in (args.map, args.session)
    ):
        raise ValueError("地图名或会话编号错误")
    folder = ROOT / "maps" / args.map
    if args.mapping:
        cfg = json.loads((folder / "mapping_session.json").read_text())
        if cfg["suggested_map_name"] != args.map or cfg["confirmed_saved"]:
            raise SystemExit("本轮会话不匹配或已保存")
        binding = dict(
            log=cfg["session"].split("/")[-1] + "/poses.jsonl",
            segment=cfg["segment"],
            seq=cfg["seq"],
            stamp=cfg["stamp"],
        )
        row = read_monitor()
        if row.get("ip") != IP or not same_mapping(row, binding):
            raise SystemExit("当前建图与指定会话不符，或跟踪未就绪")
        store = Store(args.map, ROOT / "surveys" / (args.map + "_mapping"), [], binding)
        return serve(store, folder, args.no_open)
    if not all(
        (folder / key).is_file()
        for key in ("grid.png", "grid.json", "mapping_poses.jsonl")
    ):
        raise SystemExit("请先同步当前机载地图的栅格和轨迹，再启动采点。")
    if json.loads((folder / "grid.json").read_text())["s"]["map"] != args.map:
        raise ValueError("参考地图名不一致")
    ref = []
    for line in (folder / "mapping_poses.jsonl").read_text().splitlines():
        s = json.loads(line)["s"]
        xy = [s["x"], s["y"]]
        if not ref or math.dist(ref[-1], xy) > 0.12:
            ref.append(xy)
    store = Store(args.map, ROOT / "surveys" / (args.map + "_" + args.session), ref)
    serve(store, folder, args.no_open)


def serve(store, folder, no_open):
    authority = f"{HOST}:{PORT}"
    url = "http://" + authority + "/"
    with ThreadingHTTPServer(
        (HOST, PORT), handler(store, secrets.token_urlsafe(32), authority, folder)
    ) as server:
        threading.Thread(target=store.watch, daemon=True).start()
        print("实测采点", url, store.file, flush=True)
        if not no_open:
            webbrowser.open(url)
        server.serve_forever()


if __name__ == "__main__":
    main()
