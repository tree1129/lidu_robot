"""V2 launch desk. No remote velocity, synthetic keystrokes or background start."""
import argparse
import fcntl
import http.client
import json
import math
import os
import secrets
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import saved_track as track
from arrival_link import ArrivalLink
from route import located
from site_survey import read_monitor
from trial_route import validate_position
from trial_start import MANUAL_SHA256, MANUAL
from vbot_link import ROOT, IP

HOST, PORT = "127.0.0.1", 8798
URL = f"http://{HOST}:{PORT}"
ENTRY = ROOT / "五点巡检发车.command"
LOCK = ROOT / ".race-terminal.lock"
WINDOW = 45


def digest_set():
    files = [ENTRY, ROOT/"race_console.py", ROOT/"saved_track.py"]
    if any(p.is_symlink() or not p.is_file() for p in files):
        raise ValueError("发车程序异常")
    return [track.digest(p) for p in files]


def foreground():
    if not (sys.stdin.isatty() and sys.stdout.isatty()):
        raise ValueError("请由现场人员在前台终端操作")
    with LOCK.open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError("已有发车终端")
        return track.interactive("launch")


def terminal_busy():
    with LOCK.open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
        return False


def cloud(start):
    # Independent display estimate only. Never an input to the location guard.
    c = http.client.HTTPConnection(HOST, 8797, timeout=.55)
    try:
        c.request("GET", "/frame")
        r = c.getresponse()
        if r.status != 200:
            return None
        d = json.loads(r.read(650000))
        if not d.get("live") or not 0 <= d["age"] < 1.5:
            return None
        p = d.get("pose")
        out = dict(source=d["source"], stable=d["stable"], time=d["time"],
                   count=d["count"], confirmed=d.get("confirmed"))
        if d["source"] == "lidar" and p and len(p)==3 and all(map(math.isfinite,p)):
            out.update(cm=round(100*math.dist(p[:2],start[:2])),
                       deg=round(abs(math.remainder(p[2]-start[2],360)),1))
        return out
    except (OSError, http.client.HTTPException, KeyError, TypeError, ValueError):
        return None
    finally:
        c.close()


def telemetry(cfg):
    try:
        d = read_monitor()
        s = d["s"]
        if (d["ip"] != IP or not d["online"] or not 0 <= d["age"] <= 1.7
                or not all(math.isfinite(s[k]) for k in ("stamp","speed","turn","battery","x","y","yaw"))):
            raise ValueError
        same = (s["map"] == cfg["map"] and s["mode"] == 3 and s["map_status"] == 4
                and s["seq"] == cfg["odom_seq"] and s["keyframes"] == 125 and s["version"]=="V1.6.0-17")
        healthy = (d["system_ok"] and d["imu"] and d["posture"]=="站立"
                   and not s["fault"] and not s["charging"] and 20<=s["battery"]<=100)
        steady = d["stable"] and s["speed"]<=.08 and abs(s["turn"])<=.1
        sensors = d["tracking"] and not d["interrupted"] and s["lidar"]>=500 and s["odom"]==2
        tracked = same and located(s,cfg["map"])
        reason = ""
        if not same:
            reason = "请核对 V2 地图、固件与里程计会话"
        elif not healthy:
            reason = "请核对站姿、电池和惯导"
        elif not sensors:
            reason = "雷达或里程计数据异常"
        elif not tracked:
            reason = "V2 正在重定位" if s["loc"]==5 else "机载 SLAM 未跟踪 V2 地图"
        elif not steady:
            reason = "等待机身停稳"
        else:
            try:
                validate_position(cfg, s, None)
            except (ValueError,RuntimeError) as e:
                reason = str(e)
        position = [s["x"],s["y"],math.degrees(s["yaw"])] if tracked else None
        return dict(online=True, same=same, loc=s["loc"], tracked=tracked, steady=steady,
                    pose=position, posture=d["posture"], battery=s["battery"], sensors=sensors,
                    healthy=healthy, age=d["age"], stamp=s["stamp"], reason=reason,
                    session=[d["log"],d["segment"],s["seq"]], ready=not reason,
                    reloc=bool(same and healthy and sensors and steady and s["loc"]==0))
    except (OSError,ValueError,TypeError,KeyError,http.client.HTTPException):
        return dict(online=False,ready=False,reloc=False,reason="机载监看离线或数据过期")


def compatible(a,b):
    if not a.get("ready") or not b.get("ready") or a["session"]!=b["session"]:
        return False
    p,q=a["pose"],b["pose"]
    return (a["stamp"]<=b["stamp"] and math.dist(p[:2],q[:2])<=.09
            and abs(math.remainder(p[2]-q[2],360))<=3)


class Desk:
    def __init__(self):
        self.arrival = ArrivalLink()
        self.cfg = track.selected("forward")
        self.start = [self.cfg["start"][k] for k in ("x","y","yaw")]
        self.pins = digest_set()
        self.guard = threading.Lock()
        self.mutex = threading.RLock()
        self.ticket = None
        self.handoff = 0
        self.message = "请先检查机载定位、净空和相机。"
        self.operation = ""
        self.last = None

    def state(self):
        d = telemetry(self.cfg)
        with self.mutex:
            if self.ticket and (not compatible(self.ticket[1],d) or time.monotonic()>=self.ticket[2]):
                self.ticket = None
                self.message = "位置、连接或预检有效期变化，请重新检查。"
            d.update(operation=self.operation,message=self.message,last=self.last,
                     seconds=math.ceil(self.ticket[2]-time.monotonic()) if self.ticket else 0,
                     terminal=terminal_busy())
        d["cloud"] = cloud(self.start)
        d["arrival"] = self.arrival.status()
        return d

    def check(self):
        before = telemetry(self.cfg)
        result = track.inspect()
        after = telemetry(self.cfg)
        valid = (result.get("ok") is True and result.get("loc")==3
                 and result.get("map")==self.cfg["map"] and result.get("start_reference")==self.start
                 and result.get("start_radius_m")==self.cfg["start"]["radius"]
                 and compatible(before,after) and before["stamp"] < after["stamp"]
                 and type(result.get("stamp")) in (int,float)
                 and before["stamp"]-.55 <= result["stamp"] <= after["stamp"]+1.6
                 and result["stamp"]>=after["stamp"]-5)
        with self.mutex:
            self.last=dict(time=time.strftime("%H:%M:%S"),ok=valid)
            self.message = result["message"] if not result.get("ok") else (
                "机载预检通过。点击启动比赛，在前台终端完成发车确认。" if valid else
                "实时位姿与本次预检不一致，请复核。")
            if valid:
                self.ticket=(secrets.token_urlsafe(32),after,time.monotonic()+WINDOW)
            return dict(ok=valid, message=self.message, ticket=self.ticket[0] if valid else None)

    def launch(self, ticket, value):
        if not ticket or not secrets.compare_digest(ticket[0],value):
            raise ValueError("请先通过本轮机载预检")
        now=telemetry(self.cfg)
        if (time.monotonic()>=ticket[2] or not compatible(ticket[1],now)
                or digest_set()!=self.pins or track.digest(MANUAL)!=MANUAL_SHA256
                or track.selected("forward")!=self.cfg):
            raise ValueError("定位或配置已变化，需重新检查")
        # Opens the exact foreground launcher. No browser parameter enters a command.
        subprocess.run(["/usr/bin/open","-a","Terminal",str(ENTRY)],check=True,timeout=5)
        self.handoff=time.monotonic()+10
        self.message="已请求打开发车终端。请在现场完成确认，网页不会自动发车。"
        return dict(ok=True, message=self.message)

    def run(self,op,value):
        if not self.guard.acquire(False):
            return dict(ok=False,message="已有操作在进行")
        try:
            with self.mutex:
                old,self.ticket=self.ticket,None
                self.operation=op
            if op=="arrival-stop":
                return self.arrival.control(op)
            if terminal_busy() or time.monotonic()<self.handoff:
                raise ValueError("请查看已打开的发车终端")
            if op in ("arrival-start","arrival-new"):
                self.last=None
                return self.arrival.control(op)
            if op in ("check","launch") and self.arrival.status()["running"]:
                raise ValueError("请先暂停到点监听，自主巡检包含到点动作。")
            if op=="check":
                return self.check()
            if op=="launch":
                return self.launch(old,value)
            if op=="relocate":
                from race_reloc import request
                if not telemetry(self.cfg)["reloc"]:
                    raise ValueError("当前状态不适合原地重定位")
                self.last=None
                out=request()
                self.message=out["message"]
                return out
            raise ValueError("不支持此操作")
        except ValueError as exc:
            self.message=str(exc)
            return dict(ok=False,message=self.message)
        except Exception:
            self.message="操作未获确认，请核对连接和现场终端。不会自动重试。"
            return dict(ok=False,message=self.message)
        finally:
            with self.mutex:
                self.operation=""
            self.guard.release()


def handler(desk):
    key=secrets.token_urlsafe(32)
    data=track.get_data(historical=False)
    cfg=dict(ip=IP,map=desk.cfg["map"],start=desk.start,length=data["length_m"],
             steps=[[p["id"],p["x"],p["y"]] for p in desk.cfg["steps"]])

    class Page(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(5)

        def log_message(self,*args):
            pass

        def reply(self,code,body,kind=None):
            page=isinstance(body,bytes)
            raw=body if page else json.dumps(body,ensure_ascii=False,allow_nan=False).encode()
            self.send_response(code)
            self.send_header("Content-Type",kind or ("text/html" if page else "application/json")+"; charset=utf-8")
            self.send_header("X-Content-Type-Options","nosniff")
            self.send_header("Cross-Origin-Resource-Policy","same-origin")
            self.send_header("Cache-Control","no-store")
            self.send_header("Content-Length",str(len(raw)))
            self.send_header("Content-Security-Policy","default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
            self.send_header("Referrer-Policy","no-referrer")
            self.end_headers()
            try:
                self.wfile.write(raw)
            except (ConnectionResetError,BrokenPipeError):
                pass

        def do_GET(self):
            if self.headers.get("Host")!=f"{HOST}:{PORT}":
                return self.reply(403,{})
            if self.path.startswith("/evidence/"):
                try:
                    jpg=desk.arrival.evidence(self.path)
                except OSError:
                    jpg=None
                return self.reply(200,jpg,"image/jpeg") if jpg else self.reply(404,{})
            if self.path=="/state":
                return self.reply(200,desk.state())
            if self.path=="/":
                page=(ROOT/"race_console.html").read_text().replace("__CFG__",json.dumps(cfg)).replace("__KEY__",key)
                return self.reply(200,page.encode())
            self.reply(404,{})

        def do_POST(self):
            if (self.headers.get("Host")!=f"{HOST}:{PORT}" or self.headers.get("Origin")!=URL
                    or self.headers.get("X-Race-Token")!=key or self.headers.get_content_type()!="application/json"
                    or "Transfer-Encoding" in self.headers or self.path not in ("/check","/launch","/relocate","/arrival-start","/arrival-stop","/arrival-new")):
                return self.reply(403,dict(ok=False,message="请刷新控制台"))
            try:
                n=int(self.headers.get("Content-Length","0"))
                if not 2<=n<=160:
                    raise ValueError
                req=json.loads(self.rfile.read(n))
                if self.path=="/launch":
                    if (not isinstance(req,dict) or set(req)!={"ticket"} or type(req["ticket"])!=str
                            or len(req["ticket"])!=43 or not req["ticket"].isascii()):
                        raise ValueError
                elif req!={}:
                    raise ValueError
            except (ValueError,TypeError):
                return self.reply(400,dict(ok=False,message="操作参数无效"))
            self.reply(200,desk.run(self.path[1:],req.get("ticket","")))
    return Page


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--open",action="store_true")
    ap.add_argument("--foreground",action="store_true")
    args=ap.parse_args()
    if args.foreground:
        sys.exit(foreground())
    with ThreadingHTTPServer((HOST,PORT),handler(Desk())) as server:
        print(URL, "V2 五点首程 · 现场发车终端",flush=True)
        if args.open:
            webbrowser.open(URL+"/")
        server.serve_forever()
