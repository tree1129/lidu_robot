"""Build a portable review of measured mapping drafts, with no robot connection."""

import argparse
from base64 import b64encode
from datetime import datetime, timedelta, timezone
from hashlib import sha256
from html import escape as esc
import json
from math import ceil, dist, floor
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent
OBS = dict(
    BIN1="第一处垃圾桶",
    BIKE="自行车",
    FIRE="模拟火源",
    ROAD="道路锥桶",
    BIN2="第二处垃圾桶",
    GREEN="绿化带异物",
)
CHECKS = ["P%d" % i for i in range(1, 6)]
NAMES = dict(OBS, S="起点", R1="坡底", R2="转弯", PASS="绕行点", END="终点")
TZ = timezone(timedelta(hours=8))


def read(p):
    return json.loads(p.read_text(encoding="utf-8"))


def xy(p):
    return p["x"], p["y"]


def display_points(points):
    ids = {p["id"]: p for p in points}
    shared = "P5" in ids and "END" in ids and dist(xy(ids["P5"]), xy(ids["END"])) < 0.01
    for p in points:
        key = p["id"]
        if key == "P5" and shared:
            continue
        yield p, ("P5 · 终点" if shared and key == "END" else NAMES.get(key, key))


def route_svg(poses, points, recovery=None):
    path = []
    for d in poses:
        pt = xy(d["s"])
        if not path or dist(pt, path[-1]) >= 0.08:
            path.append(pt)
    if not path:
        raise ValueError("无建图轨迹")
    if path[-1] != pt:
        path.append(pt)
    xs, ys = zip(*path, *map(xy, points))
    left, right = floor(min(xs) / 5) * 5, ceil(max(xs) / 5) * 5
    bottom, top = floor(min(ys) / 5) * 5, ceil(max(ys) / 5) * 5
    scale = 12

    def x(v):
        return 90 + (v - left) * scale

    def y(v):
        return 45 + (top - v) * scale

    w, h = x(right) + 90, y(bottom) + 55
    parts = [
        f'<svg viewBox="0 0 {w} {h}" role="img" aria-label="建图轨迹与现场机身朝向，正 X 朝右，正 Y 朝上"><g stroke="#deeae4">'
    ]
    ticks = []
    for i in range(left, right + 1, 5):
        parts.append(f'<path d="M{x(i)} 45 V{y(bottom)}"/>')
        ticks.append(f'<text x="{x(i)}" y="{h - 18}">{i}</text>')
    for j in range(bottom, top + 1, 5):
        parts.append(f'<path d="M90 {y(j)} H{x(right)}"/>')
        ticks.append(f'<text x="40" y="{y(j) + 5}">{j}</text>')
    parts.append(
        '</g><g fill="#536f6a" text-anchor="middle" font-size="14"><text x="40" y="20">Y / m</text>'
    )
    parts.extend(ticks)
    parts.append(f'<text x="{w - 36}" y="{h - 18}">X / m</text></g>')
    line = " ".join(f"{x(a):.1f},{y(b):.1f}" for a, b in path)
    parts.append(
        f'<polyline fill="none" points="{line}" stroke="#087566" stroke-linejoin="round" stroke-width="5"/>'
    )
    offsets = dict(
        S=(-50, -16),
        R1=(-26, 38),
        P1=(-14, -36),
        P2=(15, 36),
        BIN1=(-12, -42),
        BIKE=(0, -40),
        FIRE=(0, -45),
        ROAD=(16, 35),
        PASS=(12, -48),
        P3=(0, 37),
        BIN2=(87, 5),
        GREEN=(101, 6),
        P4=(53, 5),
        END=(70, 5),
    )
    for p, name in display_points(points):
        k = p["id"]
        a, b = x(p["x"]), y(p["y"])
        dx, dy = offsets.get(k, (-55, 0))
        color = "#a64715" if k in OBS else "#20529c" if k in CHECKS else "#004f47"
        parts.append(f'''<g transform="translate({a:.2f} {b:.2f})" fill="{color}">
        <title>{esc(name)} · {p["distance"]:.2f} m · {p["yaw"]:.1f}°</title>
        <path stroke="{color}" stroke-width="1.4" d="M0 0 L{dx} {dy}"/>
        <text x="{dx}" y="{dy + 5}" stroke="#f9fcfa" stroke-width="7" paint-order="stroke" text-anchor="middle" font-weight="700" font-size="16">{esc(name)}</text>
        <path transform="rotate({-p["yaw"]})" d="M7 -6 L22 0 7 6Z" stroke="white" stroke-width="1.5"/>
        <circle r="7.5" stroke="white" stroke-width="2"/></g>''')
    if recovery:
        a, b = x(recovery["x"]), y(recovery["y"])
        parts.append(f"""<g transform="translate({a:.2f} {b:.2f})" fill="#73449d">
        <title>终点附近重定位成功位置，仅供现场复核</title>
        <path stroke="#73449d" stroke-dasharray="4 2" stroke-width="1.5" d="M0 0 L95 9"/>
        <circle r="5.5" stroke="white" stroke-width="2"/>
        <text x="98" y="14" stroke="#f9fcfa" stroke-width="6" paint-order="stroke" font-size="16" font-weight="700">重定位参考</text></g>""")
    return "".join(parts) + "</svg>"


def gallery(folder, name):
    cards = []
    voice_count = 0
    for key, label in OBS.items():
        choices = []
        for img in folder.glob(key + "_*.jpg"):
            meta = read(img.with_suffix(".json"))
            if meta.get("map") != name or meta.get("point", {}).get("id") != key:
                continue
            voice = img.with_suffix(".voice.json")
            receipt = read(voice) if voice.exists() else {}
            played = (
                receipt.get("voice") == "播放完成"
                and receipt.get("photo") == img.name
                and receipt.get("map") == name
                and receipt.get("point", {}).get("id") == key
            )
            choices.append((played, meta["stamp"], img, meta, receipt))
        if not choices:
            continue
        played, ts, img, meta, receipt = max(choices)
        raw = img.read_bytes()
        if meta.get("sha256") and meta["sha256"] != sha256(raw).hexdigest():
            raise ValueError("照片校验不符 " + img.name)
        img64 = b64encode(raw).decode()
        voice_count += int(played)
        note = esc(receipt["speech"]) if played else "本次仅有实拍记录。"
        status = "<em>机载播放完成</em>" if played else '<em class="quiet">仅实拍</em>'
        cards.append(f'''<article><button aria-label="放大{label}实拍" type="button"><img alt="{label}" src="data:image/jpeg;base64,{img64}"></button>
        <div class="detail"><strong>{label}</strong>{status}<small>{key}　{datetime.fromtimestamp(ts, TZ):%H:%M:%S}　{meta["point"]["distance"]:.2f} m</small>
        <p>{note}</p></div></article>''')
    return "".join(cards), len(cards), voice_count


CSS = """
*{box-sizing:border-box}body{margin:0;background:#eff4f0;font:16px/1.6 -apple-system,"PingFang SC",sans-serif;color:#143737;font-variant-numeric:tabular-nums}
main{max-width:1210px;margin:auto;padding:3vw}h1{font-size:clamp(25px,4vw,42px);letter-spacing:.02em;margin:.3em 0}h2{font-size:21px;margin:1.4em 0 .2em}
small,p{display:block;color:#536966;margin:.25em 0 .8em}small{overflow-wrap:anywhere}span,em{display:inline-block;background:#deeee7;color:#005443;padding:4px 11px;border-radius:8px;font-style:normal;font-weight:600}
.warn{background:#ffecd4;color:#8b4300}.quiet{background:#edf0f2;color:#506173}header,.summary{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap}
section,article,.summary{border:1px solid #dbe5dd;border-radius:16px;background:white;overflow:hidden}.summary{padding:16px 22px;display:grid;grid-template-columns:repeat(4,1fr)}
b{font-size:26px;display:block;color:#05675b}section{overflow-x:auto}svg,table{min-width:780px;width:100%;display:block;background:#f9fcfa}.cards{display:grid;grid-template-columns:repeat(3,1fr);gap:16px}button{padding:0;border:none;background:white;color:inherit;font:inherit;cursor:zoom-in;width:100%}
img{display:block;width:100%;height:auto}.detail{padding:10px 15px}.detail small{margin-top:.45em}em{font-size:13px;float:right}table{display:table;border-collapse:collapse;white-space:nowrap;font-size:15px}
td,th{padding:10px 14px;text-align:right;border-bottom:1px solid #e4ece6}td:first-child,th:first-child{text-align:left}th{background:#e2ece7}dialog{width:min(96vw,1320px);padding:10px;border:none;border-radius:12px}dialog::backdrop{background:#062427d9}dialog button{cursor:zoom-out;padding:6px}dialog img{max-height:80vh;object-fit:contain}
@media(max-width:890px){.summary,.cards{grid-template-columns:repeat(2,1fr)}}@media(max-width:580px){.cards{grid-template-columns:1fr}.summary{font-size:14px}b{font-size:22px}}@media print{main{padding:0}section,article,.cards{break-inside:avoid}body{background:white}svg,table{min-width:0}table{font-size:12px}td,th{padding:6px}.cards{grid-template-columns:repeat(3,1fr)}}
"""


def build(name):
    if not re.fullmatch("[a-zA-Z0-9_-]{1,64}", name):
        raise ValueError("地图名无效")
    folder = ROOT / "maps" / name
    survey = ROOT / "surveys" / (name + "_mapping")
    d = read(survey / "points.partial")
    if d["map"] != name:
        raise ValueError("地图与点位不符")
    pts = d["points"]
    ids = {p["id"] for p in pts}
    poses = [
        json.loads(l)
        for l in (folder / "mapping_poses.jsonl").read_text().splitlines()
        if l.strip()
    ]
    recovery = None
    pics, count, speech = gallery(survey / "photos", name)
    date = datetime.fromtimestamp(pts[0]["stamp"], TZ)
    check = (
        read(folder / "verification.json")
        if (folder / "verification.json").exists()
        else {}
    )
    summary = "建图草稿 · 待校验"
    diagnosis = "机载地图定位与坐标仍需复核，不能据此直接导航。"
    if (
        check.get("map_name") == name
        and check.get("saved")
        and check.get("localization_verified") is False
    ):
        summary = "机载地图已保存 · 定位待验证"
        diagnosis = (
            "终点自动定位和原地复核均超时。坐标为建图时的观测值，不能直接用于自主导航。"
        )
    ref = folder / "relocalization_end.json"
    if ref.is_file():
        test = read(ref)
        if test.get("map") == name and test.get("tracking_confirmed"):
            recovery = test["reference"]
            summary = "机载地图已保存 · 终点附近重定位成功"
            diagnosis = (
                f"终点原地两次超时。沿原路向 P4 方向回移约 {test['offset_m']:.1f} 米，机头仍朝终点，"
                f"停稳后约 {test['response_s']:.1f} 秒恢复定位。连续跟踪已核对 {test['duration_s']:.0f} 秒。"
                "紫点是本次参考位置，未计入签到点。起点与全程坐标尚待核验。"
            )
    plot = route_svg(poses, pts, recovery)
    grid = ""
    if (folder / "grid.png").is_file() and (folder / "grid.json").is_file():
        meta = read(folder / "grid.json")
        if meta["s"]["map"] == name:
            image = b64encode((folder / "grid.png").read_bytes()).decode()
            grid = f'<details style="margin-top:1em"><summary style="cursor:pointer;color:#005443;font-weight:600">查看机载栅格预览 · {meta["s"]["keyframes"]} 个关键帧</summary><p>原始栅格和上方轨迹分开显示，方向和原点尚待配准。</p><section><img src="data:image/png;base64,{image}" alt="机载栅格预览"></section></details>'
    chips = " ".join(
        f"<span>{k} 已采</span>" if k in ids else f'<span class="warn">{k} 未采</span>'
        for k in CHECKS
    )
    rows = []
    for p, label in display_points(pts):
        k = p["id"]
        desc = k + "　" + label if label != k else k + "　签到点"
        rows.append(
            f"<tr><td>{esc(desc)}</td><td>{datetime.fromtimestamp(p['stamp'], TZ):%H:%M:%S}</td><td>{p['distance']:.2f}</td><td>{p['x']:.3f}</td><td>{p['y']:.3f}</td><td>{p['yaw']:.2f}°</td></tr>"
        )
    title = "丽都巡检 · 大头实测记录"
    html = f"""<!doctype html><html lang="zh-CN"><meta charset="UTF-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>{title}</title>
    <style>{CSS}</style><main><header><small>{date:%Y 年 %m 月 %d 日}　/　Vbot　/　{name}</small><span class="warn">{summary}</span></header>
    <h1>{title}</h1><p>{diagnosis}本页记录现场采点和机载播报，未向赛事系统上报。</p>
    <div class="summary"><div>采点累计里程<b>{max(p["distance"] for p in pts):.2f} m</b></div><div>签到点已采<b>{len(ids.intersection(CHECKS))} / 5</b></div><div>观察位实拍<b>{count} / 6</b></div><div>播报完成回执<b>{speech} 处</b></div></div>
    <h2>现场行走轨迹</h2><p>每格 5 米，X 向右，Y 向上。箭头表示采点时的机头朝向。蓝点为签到位置，橙点为观察位置，绿线为遥控行走轨迹。</p>
    <section>{plot}</section>{grid}<h2>现场照片与播报</h2><p>点击照片可放大。回执来自机载扬声器的播放事件。</p><div class="cards">{pics}</div>
    <h2>采点清单</h2><p>{chips}</p><p>坐标为大头停稳时的机身位置，里程为沿途累计值，时间为北京时间。</p><section><table><thead><tr><th>点位</th><th>时间</th><th>里程 / m</th><th>X / m</th><th>Y / m</th><th>朝向</th></tr></thead><tbody>{"".join(rows)}</tbody></table></section></main>
    <dialog><img alt=""><button type="button">关闭大图</button></dialog>
    <script>const dialog=document.querySelector("dialog"),large=dialog.querySelector("img");document.querySelectorAll("article button").forEach(b=>b.onclick=()=>{{large.src=b.firstChild.src;large.alt=b.firstChild.alt;dialog.showModal()}});dialog.onclick=()=>dialog.close()</script></html>"""
    path = folder / "review.html"
    path.write_text(html, encoding="utf-8")
    print(path, len(poses), len(pts), count, speech)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", required=True)
    build(parser.parse_args().map)
