"""Local marker editor for one measured V2 start. No connection to the robot."""

import argparse
import datetime as dt
import hashlib
import json
import math
import re
import secrets
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
from scipy.spatial import cKDTree

from line_fit import DATA, MAP, NAME, ROOT, cloud, grid_cloud, move, solve
from trial_start import START_RADIUS_M

HOST = "127.0.0.1"
PORT = 8794
ORIGIN = f"http://{HOST}:{PORT}"
RECORD = DATA / "start_marker.json"
SEED = ROOT / "surveys" / (NAME + "_return") / "start_line_reference.json"
ROUTE = ROOT / "surveys" / (NAME + "_five") / "trial_review.json"


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def read(p):
    return json.loads(p.read_text())


def enc(value):
    return json.dumps(
        value, ensure_ascii=False, allow_nan=False, separators=(",", ":")
    ).encode()


def pts(p):
    return np.round(p, 4).tolist()


def coords(p):
    return [p[x] for x in ("x", "y", "yaw")]


class Fit:
    def __init__(self, snapshot=None):
        self.snapshot = snapshot
        if snapshot is not None and not re.fullmatch(r"[a-z][a-z0-9_]{1,40}", snapshot):
            raise ValueError("无效的采样名称")
        self.ref = read(SEED)
        self.route = read(ROUTE)
        if self.ref["map"] != NAME or self.route["map"] != NAME or self.ref["seq"] != 4:
            raise ValueError("会话变化")
        if (
            sha(MAP / "grid.png")
            != "f9297aca6f6e921b3dcdf6af74722c403e68d47317489c8ef15257d35e0c26c6"
        ):
            raise ValueError("非本轮栅格")
        self.initial = coords(self.ref["reference"])
        self.grid = grid_cloud()
        self.tree = cKDTree(self.grid)
        tags = [(snapshot or "") + k for k in "AB"]
        self.captures = [cloud(k) for k in tags]
        if snapshot:
            info = read(DATA / (snapshot + ".json"))
            if (info["map"] != NAME or info["marker"] != sha(RECORD)
                or info["navigation"] is not False
                or [s["tag"] for s in info["samples"]] != tags):
                raise ValueError("采样与地图记录不符")
            samples = []
            for (_, meta), entry in zip(self.captures, info["samples"]):
                if (len(meta) != 18 or meta[0]["lidar_stamp"] != entry["first"]
                    or meta[-1]["lidar_stamp"] != entry["last"]):
                    raise ValueError("采样帧数或时间不符")
                samples.extend(r["state"] for r in meta)
            self.initial = pts(np.median(
                [[s["x"], s["y"], math.degrees(s["yaw"])] for s in samples], axis=0))
        self.files = {
            f.name: sha(f)
            for f in [
                MAP / "grid.png",
                MAP / "grid.json",
                MAP / "start.png",
                MAP / "start.json",
                SEED,
                ROUTE,
                *(DATA / f"line_{tag}.npz" for tag in tags),
            ]
        }
        if snapshot:
            self.files[RECORD.name] = sha(RECORD)
            self.files[snapshot + ".json"] = sha(DATA / (snapshot + ".json"))
        self.records = []
        for p, meta in self.captures:
            for row in meta:
                s = row["state"]
                if (
                    math.dist(coords(s)[:2], self.initial[:2]) > 0.09
                    or abs(
                        math.remainder(math.degrees(s["yaw"]) - self.initial[2], 360)
                    )
                    > 3.5
                    or s["loc"] != 0
                    or row["points"] < 500
                ):
                    raise ValueError("机位不一致或定位状态改变")
            self.records.append(
                dict(
                    frames=len(meta),
                    returns=sum(r["points"] for r in meta),
                    used=len(p),
                    first=meta[0]["lidar_stamp"],
                    last=meta[-1]["lidar_stamp"],
                )
            )
        if self.records[0]["last"] >= self.records[1]["first"]:
            raise ValueError("两批时间重叠")

    def run(self, seed, first=False):
        if not (
            isinstance(seed, list)
            and len(seed) == 3
            and all(type(v) in (int, float) and math.isfinite(v) for v in seed)
            and math.dist(seed[:2], self.initial[:2]) <= 4
            and abs(seed[2]) <= 180
        ):
            raise ValueError(
                "请在现场确认的起跑线周围 4 米内标记，朝向取 −180 至 180 度"
            )
        candidates = []
        for p, _ in self.captures:
            peaks = solve(
                p,
                self.grid,
                seed,
                radius=2 if first else 0.85,
                turn=15 if first else 12,
                step=1.5,
            )
            best, v = peaks[0]
            candidates.append(
                dict(
                    pose=pts(v),
                    score=round(float(best), 5),
                    other=round(float(peaks[1][0]), 5) if len(peaks) > 1 else None,
                )
            )
        a, b = [np.array(x["pose"]) for x in candidates]
        mid = (a + b) / 2
        mid[2] = math.remainder(float(mid[2]), 360)
        spread = round(float(np.linalg.norm(a[:2] - b[:2])), 4)
        yawspread = round(float(abs(math.remainder(a[2] - b[2], 360))), 3)
        patch = grid_cloud("start")
        nearby = patch[np.linalg.norm(patch - mid[:2], axis=1) < 11]
        for row, (p, _) in zip(candidates, self.captures):
            xy = move(p, mid)
            ds = self.tree.query(xy)[0]
            dpatch = cKDTree(xy).query(nearby)[0]
            row.update(
                n=len(p),
                median_m=round(float(np.median(ds)), 4),
                within_20cm=int((ds <= 0.2).sum()),
                before_20cm=int((self.tree.query(move(p, seed))[0] <= 0.2).sum()),
                original_start_20cm=int(
                    (
                        self.tree.query(move(p, coords(self.ref["original_start"])))[0]
                        <= 0.2
                    ).sum()
                ),
                patch_n=len(nearby),
                patch_20cm=int((dpatch <= 0.2).sum()),
            )
        # Screening for display consistency ONLY. Never used as a localization or navigation threshold.
        ok = bool(
            spread < 0.12
            and yawspread < 2
            and all(
                v["within_20cm"] >= v["n"] * 0.55
                and v["patch_20cm"] >= v["patch_n"] * 0.45
                for v in candidates
            )
            and abs(math.remainder(mid[2] - seed[2], 360)) < (14 if first else 11)
            and np.max(abs(mid[:2] - seed[:2])) < (1.96 if first else 0.81)
        )
        if not first and (
            math.dist(mid[:2], self.default["fit"][:2]) > 0.28
            or abs(math.remainder(mid[2] - self.default["fit"][2], 360)) > 6
        ):
            ok = False
        return dict(
            seed=seed,
            fit=pts(mid),
            batches=candidates,
            spread_m=spread,
            spread_deg=yawspread,
            consistent=ok,
            ts=dt.datetime.now().astimezone().isoformat(timespec="seconds"),
            source="v2-local-grid-review" if not self.snapshot else "v2-position-snapshot",
            map=NAME,
            original=coords(self.ref["original_start"]),
            clouds=self.records,
            hashes=self.files,
            frame="V2 trial axes, inverted raster axes; yaw in degrees",
            navigation=False,
            localization_confirmed=False,
            note="实测雷达点云的水平投影与第二张图的二维栅格配准，仅保存为参考标记。未向设备写入位姿，不能作为导航指令。",
        )

    def init(self):
        self.default = self.run(self.initial, True)
        if not self.default["consistent"]:
            raise ValueError("两批匹配结果不一致")
        if self.snapshot:
            self.default["snapshot"] = self.snapshot
        elif RECORD.exists():
            previous = read(RECORD)
            if (
                previous["hashes"] != self.files
                or previous["fit"] != self.default["fit"]
            ):
                raise ValueError("现场记录有变，请复核")
            self.default = previous
        else:
            with RECORD.open("xb") as f:
                f.write(enc(self.default))
        steps = [
            [p["id"], round(p["x"], 3), round(p["y"], 3)] for p in self.route["steps"]
        ]
        self.payload = dict(
            record=self.default,
            snapshot=self.snapshot,
            start_radius_m=START_RADIUS_M,
            grid=pts(self.grid),
            clouds=[pts(p) for p, _ in self.captures],
            steps=steps,
            time=dt.datetime.fromtimestamp(self.records[0]["first"]).strftime(
                "%Y-%m-%d %H:%M:%S"
            ),
        )
        return self


def front_reference(pose):
    """Read a display-only landmark. Never add it to the trial or issue a command."""
    from trial_start import MANUAL_SHA256
    try:
        point = read(DATA / "front_reference_1059.json")
        proof = DATA / "front_1059_compared.json"
        if (point["map"] == NAME and point["seq"] == 4 and point["marker"] == pose
                and point["marker_sha256"] == MANUAL_SHA256
                and point["reference_only"] is True and point["navigation"] is False
                and point["checkin"] is False and point["localization_confirmed"] is False
                and point["evidence_sha256"] == sha(proof)
                and point["fit"] == read(proof)["fit"]):
            return {k: point[k] for k in ("label", "fit", "site_time",
                    "distance_to_manual_m", "distance_from_origin_fit_m")}
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return None


def html(payload, token):
    # Always draw the same validated first leg as the five-point preflight.
    # The original S remains a separate survey landmark on the canvas.
    from saved_track import selected
    from trial_start import MANUAL, SITE

    plan = selected("forward")
    a = plan["start"]
    marker = read(MANUAL)
    pose = coords(a)
    if (plan["map"] != payload["record"]["map"] or pose != read(SITE)["marker"]
            or coords(plan["recorded_start"]) != payload["record"]["original"]):
        raise ValueError("核对页与首程起点不一致")
    steps = [[step["id"], step["x"], step["y"]] for step in plan["steps"]]
    preferred = dict(fit=pose, snapshot=marker["snapshot"], manual=True)
    payload = dict(payload, steps=steps, preferred_start=preferred,
                   front_reference=front_reference(pose) if payload.get("snapshot") == marker["snapshot"] else None)
    template = (ROOT / "line_view.html").read_text()
    if token and payload.get("snapshot") == marker["snapshot"]:
        template = template.replace(
            '<header>',
            '<header><a href="http://127.0.0.1:8797/" style="font-weight:700;color:#006e62;'
            'background:#dcebe3;padding:10px 14px;border-radius:10px">实时点云与起点选择 ↗</a>',
            1,
        )
    return (
        template
        .replace("__PAYLOAD__", enc(payload).decode().replace("</", "<\\/"))
        .replace("__APIKEY__", token)
        .encode()
    )


def serve(snapshot=None):
    fit = Fit(snapshot).init()
    port = 8796 if snapshot else PORT
    origin = f"http://{HOST}:{port}"
    token = secrets.token_urlsafe(32)
    with (DATA / (f"review_{snapshot}.html" if snapshot else "review.html")).open("wb") as f:
        f.write(html(fit.payload, ""))
    gate = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, code, obj):
            data = obj if isinstance(obj, bytes) else enc(obj)
            self.send_response(code)
            self.send_header(
                "Content-Type",
                ("text/html" if isinstance(obj, bytes) else "application/json")
                + "; charset=utf-8",
            )
            self.send_header("Cache-Control", "no-store")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; img-src data:; frame-ancestors 'none'; base-uri 'none'",
            )
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.headers.get("Host") != f"{HOST}:{port}":
                return self.reply(403, {})
            if self.path == "/":
                return self.reply(200, html(fit.payload, token))
            self.reply(404, {})

        def do_POST(self):
            if (
                self.path not in ("/fit", "/mark")
                or self.headers.get("Host") != f"{HOST}:{port}"
                or self.headers.get("Origin") != origin
                or self.headers.get("X-Line-Token") != token
                or self.headers.get_content_type() != "application/json"
            ):
                return self.reply(403, {})
            if not gate.acquire(False):
                return self.reply(409, dict(error="正在计算，请稍候"))
            try:
                self.connection.settimeout(3)
                n = int(self.headers.get("Content-Length", "0"))
                if not 0 < n < 300 or "Transfer-Encoding" in self.headers:
                    raise ValueError("输入超出范围")
                d = json.loads(self.rfile.read(n))
                if not isinstance(d, dict) or set(d) != {"seed"}:
                    raise ValueError("只支持点位和朝向")
                result = fit.run(d["seed"])
                if snapshot:
                    result["snapshot"] = snapshot
                out = {"result": result}
                if self.path == "/mark":
                    if not result["consistent"]:
                        raise ValueError("与实测起点不一致，不能保存该匹配结果")
                    name = (
                        (f"position_{snapshot}_" if snapshot else "manual_")
                        + dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                        + ".json"
                    )
                    with (DATA / name).open("xb") as f:
                        f.write(enc(result))
                    out["file"] = name
                self.reply(200, out)
            except (TypeError, ValueError, OverflowError, OSError) as exc:
                self.reply(400, {"error": str(exc)})
            finally:
                gate.release()

    with ThreadingHTTPServer((HOST, port), Handler) as server:
        print("位置核对", origin, "机载定位未写入", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--snapshot")
    serve(parser.parse_args().snapshot)
