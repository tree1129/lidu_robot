"""Fixed, archived V2 track selection. Physical departure is an interactive terminal operation."""

import argparse
import hashlib
import json
import math
import os
import secrets
import shlex
import subprocess
import sys
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from trial_five import ORDER5
from trial_route import load_trial
from trial_start import START_RADIUS_M, SEGMENT_LIMIT_M
from vbot_link import IP, ROOT

NAME = "Lidu_V2_20261225_0911_4b7412"
ARCHIVE = "V2_20261225_1014"
PATH = ROOT / "saved_tracks" / ARCHIVE
PROGRAM = "trial_1225_1350_arrival_v2"
PIN = "8ac0bb4e90c44aafeff479c6094892fd0e04ab3107ddc6e3b1733e9729dbe036"
APP_PIN = "36a3c921ee11f1b745758c129c70c60f8d6f6da00b79c274f6fa7e2669df173c"
HOST = "127.0.0.1"
PORT = 8795
URL = f"http://{HOST}:{PORT}"


# Only local fixture addresses were anonymized. Device PIN and APP_PIN remain unchanged.
LOCAL_REPLAY_PIN = "c0209af1857ff39cdbe8d8cbf3ddd511e04e2808f5fee8f8dacde229cc02300f"


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def load_forward(folder=PATH, *, historical=False):
    root = folder / "forward"
    index = root / "SHA256SUMS"
    if root.is_symlink() or digest(index) != LOCAL_REPLAY_PIN:
        raise ValueError("首程清单不符")
    for line in index.read_text().splitlines():
        h, file = line.split("  ")
        p = root / file
        if p.is_symlink() or digest(p) != h:
            raise ValueError("首程原始记录变更 " + file)
    c = load_trial(root, historical=historical)
    if (
        c["map"] != NAME
        or c.get("trial") != "lidu-5"
        or c.get("missing")
        or c["odom_seq"] != 4
        or len(c["steps"]) != 47
        or [x["id"] for x in c["steps"] if not x["id"].startswith("V-")] != ORDER5
        or c["start"]["id"] != "S"
        or c["start"]["radius"] != (0.28 if historical else START_RADIUS_M)
        or c["steps"][0] != c["start"]
        or c["finish"]["id"] != "END"
        or c["command_speed"] != 0.18
    ):
        raise ValueError("拒绝非原始五点试跑数据")
    return c


def text_data(p):
    return json.loads(p.read_text())


def get_data(folder=PATH, *, historical=True):
    # Preserve the original, checksummed offline replay. Live checks use the new S radius.
    cfg = load_forward(folder, historical=historical)
    if (
        digest(folder / "screenshot.json")
        != "74644a20c291c97364d033a0f0cdf2ca601fbe10fbbb5f7498d8d28f7c526a6e"
        or digest(folder / "return.jsonl")
        != "cdf48dd96404df0a7039af09ad2186105ce88b5923fca3cfbbdf4f7cd446181b"
    ):
        raise ValueError("返程存档不一致")
    shot = text_data(folder / "screenshot.json")
    monitor = text_data(folder / "monitor.json")
    back = shot["trail"]
    rows = (folder / "return.jsonl").read_text().splitlines()
    if (
        len(back) != 290
        or back != monitor["trail"][:290]
        or shot["map"] != NAME
        or shot["segment"] != 6
        or len(rows) != 3474
    ):
        raise ValueError("返程快照不匹配")
    original = [
        json.loads(line)
        for line in (folder / "forward" / "mapping_poses.jsonl")
        .read_text()
        .splitlines()
    ]
    steps = cfg["steps"]
    route = [[s["x"], s["y"]] for s in steps]
    raw = []
    for r in original:
        if r["tracking"] and not r["interrupted"]:
            pt = [r["s"]["x"], r["s"]["y"]]
            if not raw or math.dist(raw[-1], pt) > 0.08:
                raw.append(pt)

    def length(a):
        return round(sum(math.dist(x, y) for x, y in zip(a, a[1:])), 3)

    return dict(
        map=NAME,
        forward=route,
        original=raw,
        back=back,
        steps=steps,
        length_m=length(route),
        return_m=length(back),
        raw_count=len(original),
        return_count=len(rows),
        local_time=shot["time_anchor"][:19].replace("T", " "),
        heading=shot["display_pose"]["yaw"],
    )


def page(data, token=""):
    html = (ROOT / "lidu_sim" / "saved_tracks.html").read_text()
    if token:
        card = (ROOT / "lidu_sim" / "start_seek.html").read_text()
        where = '<section class="card pad" id="preflight">'
        html = html.replace(where, card + where, 1)
        html = html.replace(
            "<h2>现场准备</h2>",
            "<h2>现场准备</h2>"
            f"<p>V2 默认起点半径 {START_RADIUS_M*100:.0f} 厘米，"
            f"距首段路线须在 {SEGMENT_LIMIT_M*100:.0f} 厘米内。须通过机载定位检查。</p>",
        ).replace(
            "起点相差 1.11 米 · 待现场复核", "第二次建图 V2 · 默认起点待机载核对"
        ).replace(
            "首程起点 S 与机身中心的起跑线配准标记相距 1.11 米。请保留实测 S，不能用手动标记替换。",
            "首程使用现场确认的点云起点，距原 S 约 19.7 厘米。后续 46 个点保持原坐标。须先通过机载定位。"
        )
    assert html.count("__TRACK_PAYLOAD__") == 1 and html.count("__TRACK_TOKEN__") == 1
    return (
        html.replace(
            "__TRACK_PAYLOAD__",
            json.dumps(
                data, ensure_ascii=False, allow_nan=False, separators=(",", ":")
            ).replace("<", r"\u003c"),
        )
        .replace("__TRACK_TOKEN__", token)
        .encode()
    )


def selected(choice):
    if choice != "forward":
        raise ValueError("返程只供回放")
    return load_forward()


def remote_command(action):
    # Neither paths nor arguments can be supplied over HTTP.
    if action not in ("verify", "check", "launch", "arrival-new", "arrival-resume", "arrival-probe"):
        raise ValueError("无此操作")
    setup = f"""
set -e
umask 077
cd "$HOME/lidu_vbot"
export PATH="/opt/vita/aorta/bin:$PATH"
export ZENOH_SESSION_CONFIG_URI=/opt/vita/aorta/edu/edu_session.json5
source /opt/vita/ros/humble/setup.bash
source /opt/vita/aorta/ros/local_setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$PWD/lib:$PYTHONPATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
route="$PWD/saved_tracks/{ARCHIVE}/forward"
test -d "$route" && test ! -L "$route" || exit 3
(cd "$route" && echo '{PIN}  SHA256SUMS' | sha256sum --quiet -c - && sha256sum --quiet -c SHA256SUMS)
cd {PROGRAM}
test .session -ef ../.session
echo '{APP_PIN}  SHA256SUMS' | sha256sum --quiet -c -
sha256sum --quiet -c SHA256SUMS
"""
    if action == "launch":
        setup += '''test -t 0 && test -t 1 || exit 3
exec 9>../.arrival-lock
flock -n -E 74 9
exec python3 -Bu app.py trial-run "$route"'''
    elif action.startswith("arrival-"):
        mode=action.split("-")[1]
        setup += f"""exec 9>../.arrival-lock
flock -n -E 74 9
flock -n -E 73 .session true
exec timeout 7260 python3 -Bu arrival_watch.py "$route" {mode}"""
    elif action == "check":
        setup += '''exec flock -n -E 73 .session timeout 48 python3 -Bu trial_check.py "$route"'''
    else:
        setup += f'''exec python3 -Bu -c 'from pathlib import Path;import sys;from trial_route import load_trial;c=load_trial(Path(sys.argv[1]));assert c["trial"]=="lidu-5" and len(c["steps"])==47 and c["start"]["radius"]=={START_RADIUS_M};print(c["map"],c["trial"],len(c["steps"]),c["start"]["id"],c["finish"]["id"],c["start"]["radius"])' "$route"'''
    return "bash -c " + shlex.quote(setup)


def command(action, unattended):
    if action == "launch" and unattended:
        raise ValueError("禁止非交互发车")
    a = [
        "/usr/bin/ssh",
        "-o",
        "HostKeyAlias=lidu-datou",
        "-o",
        "StrictHostKeyChecking=yes",
        "-o",
        "UpdateHostKeys=no",
        "-o",
        "UserKnownHostsFile=./lidu_vbot.hosts",
        "-o",
        "ConnectTimeout=6",
        "-o",
        "ServerAliveInterval=4",
        "-o",
        "ServerAliveCountMax=2",
    ]
    if action == "launch":
        a += [
            "-S",
            "none",
            "-t",
            "-o",
            "ExitOnForwardFailure=yes",
            "-L",
            "127.0.0.1:8789:127.0.0.1:8788",
        ]
    else:
        a += ["-T", "-o", "ClearAllForwardings=yes"]
        sock = os.getenv("LIDU_SSH_SOCKET")
        if sock and Path(sock).is_socket():
            a += ["-S", sock]
    if unattended:
        a += ["-o", "BatchMode=yes"]
    return a + ["vbot@" + IP, remote_command(action)]


def inspect():
    start = selected("forward")["start"]
    expected = [start[k] for k in ("x", "y", "yaw")]
    try:
        r = subprocess.run(
            command("check", True),
            cwd=ROOT,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=62,
        )
    except subprocess.TimeoutExpired:
        return dict(ok=False, message="机载预检超时，未发车。")
    if r.returncode == 73:
        return dict(ok=False, message="已有机载项目占用控制会话。")
    if r.returncode == 255:
        return dict(
            ok=False,
            message="未连接到大头，请在“机载轨迹启动.command”中选 1 进行交互预检。",
        )
    try:
        info = json.loads(r.stdout.strip().splitlines()[-1])
        assert (
            info.get("read_only") is True
            and info["steps"] == 47
            and info["expected_map"] == NAME
        )
    except (KeyError, AssertionError, TypeError, ValueError, IndexError):
        return dict(ok=False, message="机载文件校验或检查失败，未发车。")
    state = info.get("state", [])
    loc = state[1] if len(state) == 4 else None
    ok = (
        r.returncode == 0
        and info.get("ok") is True
        and state == [3, 3, 2, 4]
        and info.get("map") == NAME
        and info.get("seq") == 4
        and info.get("start_radius_m") == START_RADIUS_M
        and info.get("start_reference") == expected
        and info.get("blocked") is False
        and info.get("stationary_samples", 0) >= 6
        and len(info.get("frames", [])) == 3
    )
    msg = (
        "本次静态预检通过，未发车。启动时仍需现场复核。"
        if ok
        else info.get("error", "预检不完整，未发车。")
    )
    if loc is not None and loc != 3:
        msg = "机载地图定位未恢复，不能启动。手动标记不会替代机载定位。"
    if info.get("start_radius_m") != START_RADIUS_M:
        msg = "机载启动半径与本机不一致，检查未通过。"
    elif info.get("start_reference") != expected:
        msg = "机载默认起点与本机不一致，检查未通过。"
    return dict(
        ok=ok,
        message=msg,
        loc=loc,
        start_radius_m=info.get("start_radius_m"),
        start_reference=info.get("start_reference"),
        map=info.get("map"),
        battery=info.get("battery"),
        stamp=info.get("stamp"),
    )


def interactive(choice):
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        raise ValueError("需要现场交互终端，禁止后台或管道启动")
    if choice not in ("check", "launch"):
        raise ValueError("不支持此操作")
    c = selected("forward")
    print(
        "大头",
        IP,
        "地图",
        c["map"],
        "首程 S → P1 → P2 → P3 → P4 → P5 → END，47 个路径点。",
    )
    print(f"第二张图 V2 默认起点半径 {START_RADIUS_M*100:.0f} 厘米，首段偏差上限 {SEGMENT_LIMIT_M*100:.0f} 厘米。仍需机载定位。")
    if choice == "launch":
        print("已选 V2 现场确认的点云起点，距原 S 约 19.7 厘米。须复核机载定位和实际起跑线。")
        print(
            "前台 p 或 q 回车请求终止。遥控和实体急停须由现场人员掌握，网页不控制停车。"
        )
        print("任务开始后可在 http://127.0.0.1:8789/ 只读监看，本终端必须保留。")
        if (
            input("确认选择已保存首程，输入“首程”进入机载检查，其余退出：").strip()
            != "首程"
        ):
            return 0
    return subprocess.call(command(choice, False), cwd=ROOT)


def find_start():
    """Separate, read-only lidar helper. Keep the normal trajectory UI on system Python."""
    cache = Path.home() / "Library" / "Caches"
    python = cache / "lido-as2-py39" / "bin" / "python"
    failure = dict(ok=False, navigation=False, matched=False,
                   message="起点采样未完成。请核对 8791 监看和本机点云环境。")
    try:
        r = subprocess.run(
            [str(python), "-Bu", str(ROOT / "start_seek.py")],
            cwd=ROOT, stdin=subprocess.DEVNULL, capture_output=True, text=True,
            env=dict(os.environ, PYTHONPATH=str(cache / "lido-lidar-v2"),
                     OPENBLAS_NUM_THREADS="1", VECLIB_MAXIMUM_THREADS="1",
                     SSH_ASKPASS_REQUIRE="never"),
            timeout=88, start_new_session=True,
        )
        out = json.loads(r.stdout)
        if (r.returncode == 0 and isinstance(out, dict)
                and out.get("navigation") is False and out.get("ok") is False):
            return out
    except (OSError, subprocess.TimeoutExpired, ValueError):
        pass
    return failure


def serve():
    data = get_data(historical=False)
    key = secrets.token_urlsafe(32)
    rendered = page(data, key)
    guard = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(5)

        def log_message(self, *args):
            pass

        def reply(self, code, value):
            buf = (
                value
                if isinstance(value, bytes)
                else json.dumps(value, ensure_ascii=False, allow_nan=False).encode()
            )
            self.send_response(code)
            self.send_header(
                "Content-Type",
                ("text/html" if isinstance(value, bytes) else "application/json")
                + "; charset=utf-8",
            )
            self.send_header("Cache-Control", "no-store")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; img-src data:; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
            )
            self.send_header("Content-Length", str(len(buf)))
            self.end_headers()
            self.wfile.write(buf)

        def do_GET(self):
            if self.headers.get("Host") != f"{HOST}:{PORT}" or self.path != "/":
                return self.reply(404, {})
            self.reply(200, rendered)

        def do_POST(self):
            if (
                self.path not in ("/check", "/find-start")
                or self.headers.get("Host") != f"{HOST}:{PORT}"
                or self.headers.get("Origin") != URL
                or self.headers.get("X-Track-Token") != key
                or self.headers.get_content_type() != "application/json"
                or self.headers.get("Content-Length") != "2"
                or "Transfer-Encoding" in self.headers
                or self.rfile.read(2) != b"{}"
            ):
                return self.reply(
                    403, {"ok": False, "message": "仅支持首程只读预检，请刷新页面"}
                )
            if not guard.acquire(False):
                return self.reply(409, dict(ok=False, message="已有预检在进行"))
            try:
                try:
                    out = find_start() if self.path == "/find-start" else inspect()
                except Exception:
                    out = dict(ok=False, message="无法核实首程预检，未发车。")
                self.reply(200, out)
            finally:
                guard.release()

    with ThreadingHTTPServer((HOST, PORT), Handler) as server:
        print(URL, "机载轨迹，仅回放和预检")
        server.serve_forever()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["serve", "check", "verify", "menu", "export"])
    a = ap.parse_args().action
    if a == "export":
        b = page(get_data())
        (PATH / "index.html").write_bytes(b)
    elif a == "serve":
        serve()
    elif a == "check":
        print(json.dumps(inspect(), ensure_ascii=False))
    elif a == "verify":
        selected("forward")
        return subprocess.call(command("verify", True), cwd=ROOT)
    elif a == "menu":
        print("丽都 · 大头    已保存机载轨迹    " + ARCHIVE)
        print(
            "1　首程五点巡检 · 只检查，不运动（默认）\n2　首程五点巡检 · 现场交互启动\n3　返程 · 仅回放\n4　首程 · 离线回放\n5　打开本机轨迹页和只读预检"
        )
        n = input("选择操作，其他输入退出：").strip() or "1"
        if n in ("1", "2"):
            return interactive("check" if n == "1" else "launch")
        if n == "5":
            import http.client

            c = http.client.HTTPConnection(HOST, PORT, timeout=2)
            try:
                c.request("GET", "/")
                if "机载轨迹 · 丽都巡检" not in c.getresponse().read(500000).decode():
                    raise ValueError("本机轨迹页端口被其他服务占用")
            except ConnectionRefusedError:
                threading.Timer(1.2, webbrowser.open, args=(URL,)).start()
                serve()
            else:
                webbrowser.open(URL)
            finally:
                c.close()
        if n in ("3", "4"):
            get_data()
            url = (PATH / "index.html").as_uri() + ("#return" if n == "3" else "")
            webbrowser.open(url)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, EOFError, ValueError, RuntimeError, KeyboardInterrupt) as e:
        sys.exit("已退出 " + str(e))
