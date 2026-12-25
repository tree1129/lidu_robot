"""Cross-check a later stationary position. This does not change the start marker."""

import datetime as dt
import json
import math

import numpy as np
from scipy.spatial import cKDTree

from line_fit import DATA, cloud, grid_cloud, move, solve
from line_review import RECORD, pts, read, sha


def verify():
    before = sha(RECORD)
    record = read(RECORD)
    grid = grid_cloud()
    kd = cKDTree(grid)
    poses = []
    dots = []
    for t, old in zip("CD", "AB"):
        p, m = cloud(t)
        q, _ = cloud(old)
        if not all(
            r["state"]["loc"] == 0
            and math.hypot(r["state"]["x"] + 0.06, r["state"]["y"] + 0.11) < 0.09
            for r in m
        ):
            raise ValueError("定位或位置变化")
        start = m[0]["lidar_stamp"]
        last = m[-1]["lidar_stamp"]
        score, v = solve(p, grid, [-0.06, -0.11, -2.6])[0]
        _, rel = solve(p, q, [-1.07, 0.05, -4.8], 1.5, 15, 1.5)[0]
        fit = move(p, v)
        dots.extend(fit.tolist())
        d = kd.query(fit)[0]
        poses.append(
            dict(
                cloud=t,
                reference=old,
                first=start,
                last=last,
                pose=pts(v),
                point_count=len(p),
                near20=int((d <= 0.2).sum()),
                relative_to_line=pts(rel),
                relative_distance=round(float(np.linalg.norm(rel[:2])), 4),
                sha256=sha(DATA / f"line_{t}.npz"),
            )
        )
    now = np.mean([r["pose"] for r in poses], axis=0)
    saved = record["fit"]
    old = record["original"]
    sdist = math.dist(now[:2], old[:2])
    ldist = math.dist(now[:2], saved[:2])
    diff = math.remainder(now[2] - saved[2], 360)
    x = dt.datetime.fromtimestamp(poses[0]["first"]).strftime("%Y-%m-%d %H:%M:%S")
    y = dt.datetime.fromtimestamp(poses[-1]["last"]).strftime("%H:%M:%S")
    percent = (
        sum(r["near20"] for r in poses) / sum(r["point_count"] for r in poses) * 100
    )
    report = dict(
        source="reference-only",
        changed_start=False,
        navigation=False,
        loc_status=0,
        map=record["map"],
        saved_start=saved,
        original_s=old,
        marker_sha256=before,
        captures=poses,
        position=pts(now),
        distance_s_m=round(sdist, 4),
        distance_line_m=round(ldist, 4),
        yaw_difference_deg=round(diff, 3),
        near20_percent=round(percent, 2),
        time_local=[x, y],
    )
    print(report)
    if before != sha(RECORD):
        raise ValueError("原始标记变化")
    assert all(abs(r["relative_distance"] - ldist) < 0.1 for r in poses)
    assert max(abs(now[:2] - poses[0]["pose"][:2])) < 0.08
    with (DATA / "position_1011.json").open("x") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)

    def project(v):
        return (390 + v[0] * 146, 256 - v[1] * 146)

    def scatter(ps, color, r):
        return (
            '<g fill="'
            + color
            + '">'
            + "".join(
                f'<circle cx="{u:.1f}" cy="{v:.1f}" r="{r}"/>'
                for u, v in map(project, ps)
                if 0 <= u <= 900 and 0 <= v <= 510
            )
            + "</g>"
        )

    def marker(p, color, title, off):
        u, v = project(p)
        i, j = off
        return f'<g stroke="{color}" stroke-width="2"><path d="M{u:.1f},{v:.1f} l{i},{j}"/><circle cx="{u}" cy="{v}" r="6" fill="#0e2630"/><text x="{u + i}" y="{v + j + (-9 if j < 0 else 22)}" font-size="18" font-weight="600" text-anchor="middle" fill="{color}" stroke="none">{title}</text></g>'

    g = scatter(grid, "#92a9b8", 3.6) + scatter(dots, "#39e0cc", 2.4)
    a, b = project(now)
    c, e = project(saved)
    g += f'<line x1="{a}" y1="{b}" x2="{c}" y2="{e}" stroke="white" stroke-width="2" stroke-dasharray="5 5"/>'
    g += (
        marker(old, "#a8beff", "原 S 点", (-72, -48))
        + marker(saved, "#ffcd72", "已保存的实际起跑线", (68, -60))
        + marker(now, "#5cf2d6", "本次核对位置", (-36, 51))
    )
    html = f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>大头 · 起跑线位置核对</title><style>body{{background:#f3f6f5;color:#18363a;margin:24px auto;padding:0 16px;max-width:900px;font:16px/1.6 -apple-system,sans-serif}}h1{{font-size:25px;margin:4px 0}}p{{margin:8px 0}}small{{color:#607373}}svg{{width:100%;display:block;border-radius:14px;background-color:#102731}}section{{padding:14px 16px;background:white;border-radius:12px;margin-top:14px}}strong{{color:#007966}}</style><small>大头　·　第二张图　／　{x} – {y}</small><h1>起跑线位置核对</h1><p>本次机位到实际起跑线约 <strong>{ldist:.2f} 米</strong>，到原 S 点约 <strong>{sdist:.2f} 米</strong>。原标记未改动。</p><svg viewBox="0 0 900 510" xmlns="http://www.w3.org/2000/svg"><defs><pattern id="m" width="73" height="73" patternUnits="userSpaceOnUse"><path d="M0 73V0H73" stroke="#314950" fill="none"/></pattern></defs><rect width="900" height="510" fill="url(#m)"/>{g}<text x="32" y="42" fill="#c2ced9" font-size="16">灰色为原图障碍栅格</text><text x="220" y="42" fill="#39e0cc" font-size="16">青色为本次雷达投影</text><path d="M32 470h146" stroke="white" stroke-width="3"/><text x="32" y="458" fill="white" font-size="16">1 m</text></svg><section><b>两种核对方法</b><p>与旧图配准后，本次位置约为 X {now[0]:.3f} 米，Y {now[1]:.3f} 米，朝向 {now[2]:.2f}°。与保存起跑线的航向相差约 {abs(diff):.1f}°。</p><p>直接与起跑线两批点云比对，分别相距 {poses[0]["relative_distance"]:.2f} 米和 {poses[1]["relative_distance"]:.2f} 米。本次雷达投影中，约 {percent:.1f}% 的点距旧图最近障碍像素不超过 20 厘米。</p><small>静止采样时机载地图定位尚未恢复。仅核对相对位置，不作为厘米级精度承诺或移动指令。</small></section></html>"""
    with (DATA / "position_1011.html").open("x") as f:
        f.write(html)


if __name__ == "__main__":
    verify()
