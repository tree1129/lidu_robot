"""Local live point cloud viewer, with a separate user-selected survey start."""
import base64
import argparse
import datetime as dt
import io
import json
import math
import os
import secrets
import signal
import subprocess
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from cloud_layers import classify
from line_fit import NAME, MAP, DATA, grid_cloud
from line_review import sha, enc, read, coords
from saved_track import selected
from trial_start import MANUAL_SHA256, PREFERENCE, PREFERENCE_SHA256
from trial_trace import error
from vbot_link import open_link, ROOT, IP

HOST, PORT = "127.0.0.1", 8797
URL = f"http://{HOST}:{PORT}"
LATEST = DATA / "cloud_selected_start.json"
TTL = 1.5


def config():
    c = selected("forward")
    if sha(PREFERENCE) != PREFERENCE_SHA256:
        raise ValueError("起点记录变更")
    for name in ("grid.png", "grid.json"):
        if sha(MAP/name) != read(PREFERENCE)["hashes"][name]:
            raise ValueError("请校验 V2 栅格")
    grid = grid_cloud()
    steps = [[a["id"], a["x"], a["y"]] for a in c["steps"]]
    return dict(map=NAME, marker=coords(c["start"]), original=coords(c["recorded_start"]),
                grid=grid.round(4).tolist(), layers=classify(grid, steps), radius=c["start"]["radius"],
                steps=steps)


def pose3(p):
    return (isinstance(p, list) and len(p) == 3
            and all(type(x) in (int,float) and math.isfinite(x) for x in p)
            and abs(p[2]) <= 180)


def confirmed(path):
    try:
        d = read(path)
        if (d["map"] == NAME and d["navigation"] is False and d["manual_sha256"] == MANUAL_SHA256
                and d["seq"] == 4 and pose3(d["marker"])):
            return d["marker"]
    except (OSError, KeyError, ValueError, TypeError):
        pass
    return None


def decode(line, *, review_seq=None):
    meta, raw = line.rsplit(b" ", 1)
    s = json.loads(meta)
    if ((s["map"], s["keyframes"], s["seq"], s["mode"], s["map_status"], s["odom"],
         s["version"]) != (NAME, 125, 4 if review_seq is None else review_seq, 3, 4, 2, "V1.6.0-17")
            or (review_seq is not None and s["loc"] not in (0, 3, 5))
            or not all(math.isfinite(s[k]) for k in ("x","y","yaw","stamp","speed","turn",
                                                      "battery","scan_time","scan_age"))
            or not -.1 <= s["scan_age"] <= .60 or abs(s["stamp"]-s["scan_time"]) > .42):
        raise ValueError("地图、版本或传感器时间不符")
    raw = base64.b64decode(raw, validate=True)
    points = np.frombuffer(raw, dtype="<i2").reshape(-1,3)
    if not 500 <= len(points) <= 50000:
        raise ValueError("无有效点云")
    xyz = points.astype(float) / 1000.
    r = np.linalg.norm(xyz[:,:2],axis=1)
    keep = (r > .8) & (r < 15)
    def band(lo,hi):
        p = xyz[keep & (xyz[:,2]>=lo) & (xyz[:,2]<=hi),:2]
        return np.unique(np.rint(p/.055).astype(int),axis=0)*.055
    return s, band(.06,1.23), band(1.6,4.5), xyz, raw


class Stream:
    def __init__(self, matcher, path=LATEST, *, review_seq=None):
        self.review_seq = review_seq
        self.lock = threading.RLock()
        self.matcher = matcher
        self.path = path
        self.chosen = confirmed(path)
        self.frames = deque(maxlen=12)
        self.message = "正在连接大头雷达…"
        self.count = 0
        self.last = 0.
        self.printed = 0.

    def clear(self, msg):
        with self.lock:
            self.message = msg
            self.frames.clear()

    def accept(self, line, sent):
        s, low, high, xyz, raw = decode(line, review_seq=self.review_seq)
        stamp = s["scan_time"]
        if stamp <= self.last:
            return
        self.last = stamp
        # Bound end-to-end age using robot-side age + round trip, independent of clock offset.
        origin = sent-max(0., s["scan_age"])
        if time.monotonic()-origin > TTL:
            self.clear("雷达数据延迟，等待新帧")
            return
        if self.review_seq is not None and s["loc"] != 3:
            # Review may inspect fresh body coordinates, never project an untracked pose.
            pose, source, score, stable = None, "none", None, False
        else:
            pose, source, score, stable = self.matcher.update(s, low, high)
        if pose is not None:
            pose = [float(n) for n in pose]
            if not pose3(pose):
                raise ValueError("无效位姿")
        if s["loc"] not in (0,3) or (source == "slam" and s["loc"] != 3):
            pose, source = None, "none"
        stable = bool(pose and stable and source in ("lidar","slam") and
                      not s["fault"] and not s["charging"] and s["speed"] <= .08
                      and abs(s["turn"]) <= .08 and s["loc"] in (0,3))
        if self.review_seq is not None:
            stable = False  # review-only, cannot select a new S
        self.count += 1
        utc = dt.datetime.fromtimestamp(stamp).astimezone()
        sample = xyz[::max(1,len(xyz)//6)][:6].tolist()
        f = dict(live=True, message="", review_seq=self.review_seq, seq=self.count, time=utc.strftime("%H:%M:%S.%f")[:-5],
                 stamp=stamp, loc=s["loc"], battery=s["battery"], stable=stable, pose=pose,
                 points=low.round(3).tolist(), upper=high.round(3).tolist(), sample=sample,
                 count=len(xyz), source=source, quality=None if score is None else float(score))
        if time.monotonic()-self.printed > 1.:
            self.printed = time.monotonic()
            print(f["time"],self.count,len(xyz),"XYZ",sample[0],source,
                  None if pose is None else np.round(pose,3).tolist(),"loc",s["loc"],"stable",stable,flush=True)
        with self.lock:
            self.frames.append((origin, f, raw, s))

    def state(self):
        with self.lock:
            if self.frames:
                birth, f, _, _ = self.frames[-1]
                age = time.monotonic()-birth
                if 0 <= age < TTL:
                    return dict(f, age=round(age,3), confirmed=self.chosen)
                msg = "点云已过期，已清除机位显示"
            else:
                msg = self.message
            return dict(live=False, stable=False, message=msg, confirmed=self.chosen,
                        points=[],upper=[],sample=[],pose=None,source="none",loc=None)

    def csv(self):
        with self.lock:
            if not self.state()["live"]:
                return None
            _, f, raw, _ = self.frames[-1]
        fp = io.BytesIO()
        np.savetxt(fp, np.frombuffer(raw, "<i2").reshape(-1, 3)/1000., fmt="%.3f",
                   delimiter=",", header="x_m,y_m,z_m", comments="")
        return f"base_link_{f['stamp']:.3f}.csv", fp.getvalue()

    def save(self, req):
        if self.review_seq is not None:
            raise ValueError("本次为定位会话复核，原起点保持不变")
        if (not isinstance(req,dict) or set(req) != {"seq","marker"} or type(req["seq"]) is not int
                or not pose3(req["marker"])):
            raise ValueError("请选择有效起点和朝向")
        chosen = req["marker"]
        c = selected("forward")
        default = coords(c["start"])
        with self.lock:
            match = next((entry for entry in self.frames if entry[1]["seq"]==req["seq"]), None)
            if match is None or not self.state()["live"] or not 0 <= time.monotonic()-match[0] < TTL:
                raise ValueError("该帧已过期，请重新核对")
            _, f, raw, s = match
            latest = self.frames[-1][1]
            if (not f["stable"] or not latest["stable"] or f["source"] != latest["source"]
                    or f["loc"] != latest["loc"] or math.dist(f["pose"][:2],latest["pose"][:2])>.08
                    or abs(math.remainder(f["pose"][2]-latest["pose"][2],360)) > 3):
                raise ValueError("大头尚未停稳或配准变化，请重新核对")
            if math.dist(chosen[:2], default[:2]) > 4:
                raise ValueError("请选择起跑线附近的机身中心")
            p = dict(x=chosen[0], y=chosen[1])
            record = dict(map=NAME, seq=4, marker=chosen, pose=f["pose"], source=f["source"],
                          scan_time=f["stamp"], frame=f["seq"], loc_status=f["loc"],
                          manual_sha256=MANUAL_SHA256, navigation=False, reference_only=True,
                          saved_at=dt.datetime.now().astimezone().isoformat(timespec="seconds"),
                          quality=f["quality"], original_route_error_m=error(p,c["recorded_start"],c["steps"][1]),
                          deployed_start=default, distance_to_scan_m=math.dist(chosen[:2],f["pose"][:2]))
            prefix = "cloud_choice_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            scanfile = self.path.parent / (prefix+".npz")
            with scanfile.open("xb") as fp:
                np.savez_compressed(fp, xyz_mm=np.frombuffer(raw,"<i2").reshape(-1,3),
                                    state=json.dumps(s),frame="base_link")
            record.update(scan_file=scanfile.name,scan_sha256=sha(scanfile))
            data = enc(record)
            with (self.path.parent / (prefix+".json")).open("xb") as fp:
                fp.write(data)
            tmp = self.path.parent / (prefix+".tmp")
            with tmp.open("xb") as fp:
                fp.write(data)
            os.replace(tmp, self.path)
            self.chosen = chosen
        return dict(ok=True, confirmed=chosen, navigation=False,
                    message="已保存本机起点和对应点云。机载路线保持原样，未发车。")


def receive(proc):
    while True:
        line = proc.stdout.readline(600000)
        if not line or not line.endswith(b"\n"):
            raise EOFError("雷达通道断开")
        if line.startswith(b"CLOUD "):
            return line[6:].strip()


def pump(stream, stop):
    proc = None
    try:
        proc = open_link(base64.b64encode((ROOT/"cloud_feed.py").read_bytes())+b"\n")
        if receive(proc) != b"READY":
            raise ValueError("雷达未就绪")
        while not stop.is_set():
            sent = time.monotonic()
            proc.stdin.write(b"scan\n")
            proc.stdin.flush()
            data = receive(proc)
            if data != b"SKIP":
                try:
                    stream.accept(data, sent)
                except ValueError as e:
                    stream.clear(str(e))
            stop.wait(max(.025, (.065 if data == b"SKIP" else .175)-(time.monotonic()-sent)))
    except Exception as exc:
        print(type(exc).__name__, str(exc)[:120], flush=True)
        stream.clear("点云连接中断，请检查大头网络并重新打开实时点云")
    finally:
        if proc is not None:
            try:
                proc.stdin.close()
                proc.wait(4)
            except (subprocess.TimeoutExpired, OSError):
                proc.terminate()


def handler(stream):
    token = secrets.token_urlsafe(32)
    config_text = enc(config()).decode().replace("<", r"\u003c")
    class View(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def setup(self):
            super().setup()
            self.connection.settimeout(4)

        def reply(self, code, value, filename=None):
            page = isinstance(value, bytes)
            body = value if page else enc(value)
            self.send_response(code)
            mime = "text/html" if page else "application/json"
            if filename:
                mime = "text/csv"
                self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
            self.send_header("Content-Type", mime+"; charset=utf-8")
            self.send_header("Content-Length",str(len(body)))
            self.send_header("Cache-Control","no-store")
            self.send_header("X-Content-Type-Options","nosniff")
            self.send_header("Content-Security-Policy",
                             "default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; "
                             "connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            if self.headers.get("Host") != f"{HOST}:{PORT}":
                return self.reply(403,{})
            if self.path == "/":
                template = (ROOT / "cloud_start.html").read_text()
                page = template.replace("__CLOUD_CONFIG__",config_text).replace("__CLOUD_TOKEN__",token)
                return self.reply(200,page.encode())
            if self.path == "/frame":
                return self.reply(200,stream.state())
            if self.path == "/cloud.csv":
                data = stream.csv()
                if not data:
                    return self.reply(409,dict(message="等待新的有效点云"))
                return self.reply(200, data[1], data[0])
            self.reply(404,{})

        def do_POST(self):
            if (self.path != "/select" or self.headers.get("Host") != f"{HOST}:{PORT}"
                    or self.headers.get("Origin") != URL or self.headers.get("X-Cloud-Token") != token
                    or self.headers.get_content_type() != "application/json"
                    or "Transfer-Encoding" in self.headers):
                return self.reply(403,dict(ok=False,message="仅支持本机起点选择，请刷新页面"))
            try:
                n = int(self.headers.get("Content-Length","0"))
                if not 2 <= n <= 512:
                    raise ValueError("无效标记")
                result = stream.save(json.loads(self.rfile.read(n)))
                self.reply(200,result)
            except (ValueError, OverflowError, RecursionError) as exc:
                self.reply(400,dict(ok=False,message=str(exc)[:96]))
            except OSError:
                self.reply(500,dict(ok=False,message="未能保存，请检查项目目录"))

    return View


def main():
    from cloud_estimate import Matcher
    parser = argparse.ArgumentParser(description="只读显示大头的 V2 实时雷达点云")
    parser.add_argument("--open", action="store_true")
    parser.add_argument("--review-seq",type=int,help="只读复核，禁止保存起点")
    args = parser.parse_args()
    if args.review_seq is not None:
        from site_survey import read_monitor
        d=read_monitor()
        s=d["s"]
        if not (d["ip"]==IP and d["tracking"] and not d["interrupted"] and d["age"]<1.5
                and s["seq"]==args.review_seq and s["map"]==NAME and s["loc"] in (0,3,5)
                and (s["mode"],s["map_status"],s["odom"],s["keyframes"],s["version"]) == (3,4,2,125,"V1.6.0-17")
                and sha(ROOT/"survey-log"/d["log"].split("/")[0]/("grid-%03d.png"%d["segment"]))==sha(MAP/"grid.png")):
            raise ValueError("机载栅格或会话不符，不能复核")
    stream = Stream(Matcher(),review_seq=args.review_seq)
    stop = threading.Event()
    with ThreadingHTTPServer((HOST, PORT),handler(stream)) as server:
        server.timeout = .4
        signal.signal(signal.SIGTERM,lambda *_: stop.set())
        signal.signal(signal.SIGINT,lambda *_: stop.set())
        t = threading.Thread(target=pump,args=(stream,stop),daemon=True)
        t.start()
        print(URL, IP, "实时点云与本机起点选择，无运动控制", flush=True)
        if args.open:
            webbrowser.open(URL + "/")
        try:
            while not stop.is_set():
                server.handle_request()
        finally:
            stop.set()
            t.join(5)


if __name__ == "__main__":
    main()
