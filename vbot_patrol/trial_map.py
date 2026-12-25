#!/usr/bin/env python3
"""Generate a self-contained, read-only route inspection sheet from trial_review.json."""

import argparse
import json
import math
import re
from html import escape
from pathlib import Path

CHECKS = ["P1", "P2", "P3", "P4", "P5"]
OBS = {
    "BIN1": "垃圾桶 ①",
    "BIKE": "自行车",
    "FIRE": "模拟火源",
    "ROAD": "路障",
    "BIN2": "垃圾桶 ②",
    "GREEN": "绿化带异物",
}
LABEL = dict(OBS, S="起点", R1="坡底", R2="R2 候选", PASS="绕行", END="终点")
# Pixel offsets from measured geometry, only for the text callouts.
OFF = {
    "S": (-63, -25),
    "R1": (-38, 57),
    "P1": (0, -48),
    "P2": (0, 46),
    "BIN1": (0, -54),
    "BIKE": (5, 49),
    "P3": (0, -56),
    "FIRE": (-4, 47),
    "ROAD": (25, 54),
    "PASS": (8, -55),
    "P4": (-6, 48),
    "R2": (-65, 38),
    "BIN2": (95, -2),
    "GREEN": (100, 4),
    "P5": (62, 4),
    "END": (68, 4),
}
COLORS = dict(
    check="#1455aa", new="#8236a6", via="#116a5c", photo="#ad470b", candidate="#946000"
)
GAP = "#c42d4b"
ROOT = Path(__file__).resolve().parent


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def xy(p):
    a, b = float(p["x"]), float(p["y"])
    if not all(math.isfinite(t) and abs(t) < 100000 for t in (a, b)):
        raise ValueError("坐标无效")
    return a, b


def raw_track(folder, data):
    name = data["map"]
    if not re.fullmatch("[a-zA-Z0-9_-]{1,64}", name):
        raise ValueError("地图名无效")
    file = folder / "mapping_poses.jsonl"
    if not file.exists():
        file = ROOT / "maps" / name / "mapping_poses.jsonl"
    bind = data.get("binding", {})
    if not file.exists() or not bind:
        return []
    rows = []
    with file.open(encoding="utf-8") as stream:
        for line in stream:
            r = json.loads(line)
            s = r["s"]
            if (r["segment"], s["seq"], s["mode"], s["odom"], s["map_status"]) != (
                bind["segment"],
                bind["seq"],
                2,
                2,
                1,
            ):
                raise ValueError("轨迹混入不同地图会话")
            if (
                r["tracking"]
                and r["posture"] == "站立"
                and r["system_ok"]
                and r["imu"]
                and not r["interrupted"]
                and not s["fault"]
                and s["lidar"] >= 100
                and not s["charging"]
            ):
                rows.append(s)
    return rows


def kind(p):
    if p["id"] == "P3" and p.get("origin") == "return-localized":
        return "new"
    if p["id"] in CHECKS:
        return "check"
    if p["id"] in OBS:
        return "photo"
    if p["id"] == "R2":
        return "candidate"
    return "via"


def draw(data, raw):
    steps = data["steps"]
    r2 = data.get("r2_candidate")
    marks = [p for p in steps if p["id"] in LABEL or p["id"] in CHECKS]
    if r2 and not any(p["id"] == "R2" for p in marks):
        marks.append(dict(r2, id="R2"))
    samples = raw or [p for p in steps if p.get("origin") != "return-localized"]
    X, Y = zip(*(xy(p) for p in steps + samples))
    lo, hi = math.floor(min(X) / 5) * 5, math.ceil(max(X) / 5) * 5
    bot, top = math.floor(min(Y) / 5) * 5, math.ceil(max(Y) / 5) * 5
    scale = 14
    if hi - lo > 500 or top - bot > 500:
        raise ValueError("轨迹范围超出本场地")
    w, h = (hi - lo) * scale + 198, (top - bot) * scale + 125

    def project(p):
        a, b = xy(p)
        return 106 + (a - lo) * scale, 52 + (top - b) * scale

    out = [
        f'<svg role="img" aria-label="建图路径、五处签到点、观察点及采样缺口" viewBox="0 0 {w} {h}"><g fill="#637870" font-size="14" text-anchor="middle">'
    ]
    for i in range(lo, hi + 1, 5):
        x = 106 + (i - lo) * scale
        out.append(
            f'<path d="M{x} 52V{h - 73}" stroke="#d9e6e2"/><text x="{x}" y="{h - 36}">{i}</text>'
        )
    for j in range(bot, top + 1, 5):
        y = 52 + (top - j) * scale
        out.append(
            f'<path d="M106 {y}H{w - 92}" stroke="#d9e6e2"/><text x="45" y="{y + 5}">{j}</text>'
        )
    out.append(
        f'<text x="45" y="25">Y / m</text><text x="{w - 40}" y="{h - 36}">X / m</text></g>'
    )
    gaps = []
    if raw:
        for a, b in zip(raw, raw[1:]):
            dt = b["stamp"] - a["stamp"]
            d = math.dist(xy(a), xy(b))
            if dt > 1.45 or d > 0.6:
                gaps.append((a, b, dt, d))
    else:
        for seg in data.get("segments", []):
            for hole in seg.get("gaps", []):
                a = min(samples, key=lambda p: abs(p["stamp"] - hole["start_stamp"]))
                b = min(samples, key=lambda p: abs(p["stamp"] - hole["end_stamp"]))
                gaps.append((a, b, hole["duration_s"], hole["displacement_m"]))
    breaks = {b["stamp"] for a, b, _, _ in gaps}
    path = []
    prev = None
    for p in samples:
        x, y = project(p)
        reset = prev is None or p["stamp"] in breaks
        if not reset and math.dist((x, y), prev) < 0.85:
            continue
        path.append(f"{'M' if reset else 'L'}{x:.1f},{y:.1f}")
        prev = x, y
    out.append(
        f'<path d="{" ".join(path)}" stroke="#087968" stroke-width="5.5" stroke-linecap="round" stroke-linejoin="round" fill="none"/>'
    )
    out.append('<g class="candidates" fill="#fff" stroke="#638b84" stroke-width="1.6">')
    for p in steps:
        if p.get("origin") != "trajectory":
            continue
        x, y = project(p)
        out.append(
            f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3.5"><title>{escape(p["id"])}</title></circle>'
        )
    out.append('</g><g class="gaps">')
    for a, b, dt, d in gaps:
        x, y = project(a)
        u, v = project(b)
        out.append(
            f'<g fill="none" stroke="{GAP}" stroke-width="2.8"><title>缺测 {dt:.2f} 秒，端点相距 {d:.2f} 米</title><path d="M{x:.1f},{y:.1f}L{u:.1f},{v:.1f}" stroke-dasharray="3 3"/><circle cx="{(x + u) / 2:.1f}" cy="{(y + v) / 2:.1f}" r="15"/></g>'
        )
    out.append("</g>")
    for p in marks:
        k = p["id"]
        x, y = project(p)
        dx, dy = OFF[k]
        color = COLORS[kind(p)]
        txt = "P3 · 补采" if kind(p) == "new" else LABEL.get(k, k)
        yaw = float(p["yaw"])
        symbol = (
            '<rect x="-7" y="-7" width="14" height="14" transform="rotate(45)"'
            if k in OBS or k == "R2"
            else '<circle r="9"'
        )
        out.append(f'''<g fill="{color}" transform="translate({x:.2f},{y:.2f})">
        <title>{escape(txt)}　X {p["x"]:.2f}　Y {p["y"]:.2f}　{yaw:.1f}°</title>
        <path stroke="{color}" stroke-width="1.8" d="M0 0L{dx} {dy}"/>
        <text fill="{color}" x="{dx}" y="{dy + 6}" font-size="19" text-anchor="middle" font-weight="700" stroke="#fbfdfa" stroke-width="7" paint-order="stroke">{escape(txt)}</text>
        <path d="M8 -7L24 0L8 7Z" transform="rotate({-yaw:.1f})" stroke="white" stroke-width="1.8"/>
        {symbol} stroke="white" stroke-width="2.3"/></g>''')
    return "".join(out) + "</svg>", gaps


STYLE = """
*{box-sizing:border-box}body{margin:0;font:16px/1.55 -apple-system,BlinkMacSystemFont,"PingFang SC","Microsoft YaHei",sans-serif;color:#123738;background:#eef4f1;font-variant-numeric:tabular-nums}
main{max-width:1380px;padding:clamp(12px,3vw,40px);margin:auto}header,.row,.key{display:flex;flex-wrap:wrap;gap:10px;align-items:center}header,.row{justify-content:space-between}header{font-size:14px;color:#43635e}header b{background:#fff2da;color:#904806;padding:6px 12px;border-radius:6px}
h1{font-size:clamp(25px,3vw,38px);margin:.55em 0 .1em}h2{font-size:19px;margin:0}p{margin:.1em 0 .9em;color:#456560}.key{gap:8px 19px;font-size:14px;margin-top:12px}.key span{font-weight:650}
article,section{background:white;border:1px solid #d3e1db;border-radius:16px;overflow:hidden;margin-top:17px}.pad,summary{padding:16px 20px}.pan{overflow-x:auto}.pan svg{min-width:880px;width:100%;display:block;background:#fbfdfa;border-block:1px solid #dce6e1}
small{font-size:14px;color:#4c6860;display:block;margin:0}summary{cursor:pointer;font-weight:700}.notes{display:grid;grid-template-columns:1fr 1fr;gap:14px}.notes article{padding:15px 18px}.notes p{margin:.3em 0 0}.highlight{color:#8236a6}.warning{color:#a34900}
table{width:100%;border-collapse:collapse;text-align:right;white-space:nowrap}td,th{padding:9px 18px;border-bottom:1px solid #e4ede9;font-size:15px}td:first-child,th:first-child{text-align:left}th{background:#e6f0eb}label{cursor:pointer;font-size:14px;color:#375d55;margin-right:10px}input{accent-color:#116a5c}
footer{padding-top:15px;font-size:14px;overflow-wrap:anywhere;color:#48665f}.switch{display:flex}.hide-holes .gaps,.hide-via .candidates{display:none}
@media(max-width:700px){.notes{display:block}.pad{padding:12px}td,th{padding:7px 12px}}
@media print{body{background:white}main{padding:0}.pan svg{min-width:0}article,section{break-inside:avoid}.switch{display:none}}
"""


def build(folder):
    doc = load(folder / "trial_review.json")
    data = doc.get("trace", doc)
    steps = data["steps"]
    byid = {p["id"]: p for p in steps}
    if len(byid) != len(steps) or not all(k in byid for k in ("S", "END")):
        raise ValueError("起终点或点位编号错误")
    raw = raw_track(folder, data)
    svg, gaps = draw(data, raw)
    labels = [p for p in steps if p["id"] in CHECKS]
    name = escape(data["map"])
    summary = " → ".join(escape(p["id"]) for p in labels)
    r2 = data.get("r2_candidate")
    candidate = (
        f"R2 取自建图转弯轨迹，候选位置为 X {r2['x']:.2f} m、Y {r2['y']:.2f} m，尚未单独停稳采集。"
        if r2
        else "请现场复核右转位置。"
    )
    changes = (
        "P3 为返程定位后补采的第三处签到点。原 P3 改为 P4，原 P4 改为 P5。"
        if byid.get("P3", {}).get("origin") == "return-localized"
        else "签到顺序仍需现场核对。"
    )
    rows = []
    for p in steps:
        k = p["id"]
        if r2 and r2.get("id") == k:
            k = "R2"
        if k not in LABEL and k not in CHECKS:
            continue
        txt = LABEL.get(k, k)
        origin = {
            "survey": "建图停稳采集",
            "trajectory": "轨迹候选",
            "return-localized": "返程定位补采",
        }.get(p.get("origin"), "待复核")
        rows.append(
            f'<tr><td style="color:{COLORS["candidate" if k == "R2" else kind(p)]}"><b>{escape(txt)}</b></td><td>{origin}</td><td>{p["x"]:.3f}</td><td>{p["y"]:.3f}</td><td>{p["yaw"]:.1f}°</td></tr>'
        )
    line = "建图有效轨迹" if raw else "建图抽稀折线"
    legend = [
        ("#087968", "━ " + line),
        ("#1455aa", "● 签到"),
        ("#8236a6", "● 返程补采"),
        ("#ad470b", "◆ 观察"),
        ("#946000", "◆ 转弯候选"),
        (GAP, "◯ 缺测"),
    ]
    keys = "".join(f'<span style="color:{c}">{t}</span>' for c, t in legend)
    holes = []
    for a, b, dt, d in gaps:
        near = min(steps, key=lambda p: math.dist(xy(p), xy(b)))
        meters = near.get("distance")
        near_text = f"{meters:.1f} m" if meters is not None else escape(near["id"])
        holes.append(
            f"<tr><td>{near_text} 附近</td><td>{dt:.2f}</td><td>{d:.3f}</td><td>{b['x']:.2f}</td><td>{b['y']:.2f}</td></tr>"
        )
    issue = (
        f"有效样本间有 {len(gaps)} 处间断。最大缺口的两端相距 {max(g[3] for g in gaps):.2f} 米。"
        if gaps
        else "没有提取到缺测记录。"
    )
    html = f"""<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>丽都巡检 · 现场路线核对</title><style>{STYLE}</style></head><body><main>
<header><strong>丽都巡检　/　大头 Vbot</strong><b>离线核对　·　待实地验证</b></header>
<h1>巡检路线与签到点</h1><p>已标记 {len(labels)} / 5 处签到位置，{sum(k in byid for k in OBS)} / 6 处观察位置。此页不连接大头，没有发车按钮。</p>
<article><div class="pad"><div class="row"><h2>{summary}</h2><div class="switch"><label><input type="checkbox" checked onchange="document.body.classList.toggle('hide-holes',!this.checked)"> 缺测标记</label><label><input type="checkbox" checked onchange="document.body.classList.toggle('hide-via',!this.checked)"> 途经候选</label></div></div><div class="key">{keys}</div></div>
<div class="pan">{svg}</div><small class="pad">每格 5 米。起点在右上方，路线经坡底向左延伸，终点在左上方。箭头表示当时记录的机头方向。小屏可横向滑动查看。</small></article>
<div class="notes"><article><h2 class="highlight">签到编号调整</h2><p>{changes} 补采位置与去程轨迹分开显示，须现场确认通过方向和停靠位置。</p></article>
<article><h2 class="warning">右转与缺测</h2><p>{candidate} {issue} 红圈表示记录间断，不能由此判断通行净空。</p></article></div>
<section><details open><summary>沿途点位与朝向</summary><div class="pan"><table><thead><tr><th>点位</th><th>来源</th><th>X / 米</th><th>Y / 米</th><th>记录朝向</th></tr></thead><tbody>{"".join(rows)}</tbody></table></div></details></section>
<section><details><summary>缺测明细 · {len(gaps)} 处</summary><div class="pan"><table><thead><tr><th>邻近采点里程</th><th>间隔 / 秒</th><th>端点间距 / 米</th><th>末端 X / 米</th><th>末端 Y / 米</th></tr></thead><tbody>{"".join(holes)}</tbody></table></div></details></section>
<footer>机载地图　{name}　·　仅用于核对点位和轨迹，不能替代实地路线、坡道和绕障验证。</footer></main></body></html>"""
    target = folder / "review.html"
    target.write_text(html, encoding="utf-8")
    print(target, "签到", len(labels), "缺测", len(gaps), line)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    build(parser.parse_args().folder)
