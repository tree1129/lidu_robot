"""Metric occupancy grids, 2-D lidar replay, route validation and Nav2 export."""

from io import BytesIO
from heapq import heappush, heappop
import math
import json
import base64
import re
import numpy as np
import yaml
from PIL import Image, ImageDraw
from field import save, validate, session_name, ROOT
from patrol import xy

MAPS = ROOT / "maps"


def encode(a, fmt="PNG"):
    buff = BytesIO()
    Image.fromarray(a).save(buff, format=fmt)
    return buff.getvalue()


def grid_png(a):
    return "data:image/png;base64," + base64.b64encode(encode(a)).decode()


def mapdir(key):
    if not re.fullmatch(r"\d{8}-\d{6}-\d{6}", key):
        raise ValueError("无效地图编号")
    return MAPS / key


def store(a, res, origin, name, kind, **extra):
    if a.ndim != 2 or max(a.shape) > 16000 or a.size > 32000000:
        raise ValueError("地图尺寸过大")
    if not 0.005 <= res <= 2 or len(origin) != 3 or not all(map(math.isfinite, origin)):
        raise ValueError("分辨率或原点无效")
    key = session_name()
    folder = mapdir(key)
    folder.mkdir(parents=True)
    meta = dict(
        id=key,
        name=str(name).strip()[:60] or key,
        kind=kind,
        resolution=res,
        origin=list(origin),
        w=a.shape[1],
        h=a.shape[0],
        **extra,
    )
    write_grid(folder, a, meta, "map")
    save(folder / "meta.json", meta)
    return meta


def write_grid(folder, a, meta, stem):
    save(folder / (stem + ".pgm"), encode(a, "PPM"))
    spec = dict(
        image=stem + ".pgm",
        mode="trinary",
        resolution=meta["resolution"],
        origin=meta["origin"],
        negate=0,
        occupied_thresh=0.65,
        free_thresh=0.196,
    )
    save(folder / (stem + ".yaml"), yaml.safe_dump(spec).encode())


def read(key):
    folder = mapdir(key)
    meta = json.loads((folder / "meta.json").read_text())
    with Image.open(folder / "map.pgm") as img:
        return meta, np.array(img)


def one(key):
    meta, grid = read(key)
    path = mapdir(key) / "plan.json"
    return dict(
        meta=meta,
        png=grid_png(grid),
        plan=json.loads(path.read_text()) if path.exists() else None,
    )


def catalogue():
    return [
        json.loads(p.read_text())
        for p in sorted(MAPS.glob("*/meta.json"), reverse=True)
    ]


def import_map(body):
    spec = yaml.safe_load(body["yaml"])
    if not isinstance(spec, dict) or spec.get("mode", "trinary") != "trinary":
        raise ValueError("支持 trinary 模式的 ROS 占据地图")
    buf = base64.b64decode(body["image"], validate=True)
    with Image.open(BytesIO(buf)) as img:
        if img.width * img.height > 32000000:
            raise ValueError("地图过大")
        g = np.asarray(img.convert("L"), np.float32) / 255
        occ = g if int(spec.get("negate", 0)) else 1 - g
        a = np.where(
            occ > float(spec["occupied_thresh"]),
            0,
            np.where(occ < float(spec["free_thresh"]), 254, 205),
        ).astype("uint8")
        if "A" in img.getbands():
            a[np.asarray(img.getchannel("A")) < 255] = 205
    return store(
        a,
        float(spec["resolution"]),
        list(map(float, spec["origin"])),
        body["name"],
        "导入地图",
    )


def pixel(meta, p):
    x0, y0, angle = meta["origin"]
    c, s = math.cos(angle), math.sin(angle)
    x, y = p[0] - x0, p[1] - y0
    return (
        math.floor((x * c + y * s) / meta["resolution"] + 1e-8),
        meta["h"] - 1 - math.floor((y * c - x * s) / meta["resolution"] + 1e-8),
    )


def world(meta, u, v):
    x0, y0, a = meta["origin"]
    c, s = math.cos(a), math.sin(a)
    x, y = (u + 0.5) * meta["resolution"], (meta["h"] - 0.5 - v) * meta["resolution"]
    return x0 + c * x - s * y, y0 + s * x + c * y


def masked(meta, grid, zones):
    im = Image.fromarray(grid)
    d = ImageDraw.Draw(im)
    for a, b in zones:
        if (
            a[0] >= b[0]
            or a[1] >= b[1]
            or min(a) < 0
            or b[0] >= im.width
            or b[1] >= im.height
        ):
            raise ValueError("禁行矩形超出地图或为空")
        d.rectangle([tuple(a), tuple(b)], fill=0)
    return np.asarray(im)


def astar(free, start, end):
    h, w = free.shape
    for x, y in (start, end):
        if not (0 <= x < w and 0 <= y < h and free[y, x]):
            raise ValueError("点位在未知区、禁区或距障碍太近")
    todo = [(0, 0, start)]
    prev = {start: None}
    cost = {start: 0}
    while todo:
        _, d, p = heappop(todo)
        if d > cost[p]:
            continue
        if p == end:
            path = []
            while p is not None:
                path.append(p)
                p = prev[p]
            return path[::-1], d
        if len(cost) > 1200000:
            raise ValueError("预览搜索范围过大，请缩小地图")
        x, y = p
        for i, j in (
            (0, 1),
            (0, -1),
            (1, 0),
            (-1, 0),
            (1, 1),
            (1, -1),
            (-1, -1),
            (-1, 1),
        ):
            u, v = x + i, y + j
            if not (
                0 <= u < w and 0 <= v < h and free[v, u] and free[y, u] and free[v, x]
            ):
                continue
            alt = d + (1.41421356 if i * j else 1)
            if alt < cost.get((u, v), math.inf):
                dx, dy = abs(u - end[0]), abs(v - end[1])
                cost[u, v] = alt
                prev[u, v] = p
                heappush(
                    todo, (alt + max(dx, dy) + 0.41421356 * min(dx, dy), alt, (u, v))
                )
    raise ValueError("已知可通行空间没有连通路径")


def preview(meta, grid, pts, zones, clearance):
    if not 0.1 <= clearance <= 2:
        raise ValueError("请输入实际机身外接半径与所需余量")
    a = masked(meta, grid, zones)
    # Dilate occupied and unknown cells with a circular footprint, including borders.
    radius = math.ceil(clearance / meta["resolution"])
    free = np.pad(a == 254, radius)
    # Vectorized horizontal interval tests for each row of the disk.
    h, w = a.shape
    result = np.ones_like(a, dtype=bool)
    sums = np.pad(np.cumsum(~free, axis=1, dtype=np.int32), ((0, 0), (1, 0)))
    for dy in range(-radius, radius + 1):
        dx = int(math.sqrt(radius * radius - dy * dy))
        band = sums[radius + dy : radius + dy + h]
        result &= (
            band[:, radius + dx + 1 : radius + dx + w + 1]
            == band[:, radius - dx : radius - dx + w]
        )
    total = 0
    path = []
    lengths = []
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        try:
            seg, d = astar(result, pixel(meta, xy(a)), pixel(meta, xy(b)))
        except ValueError as e:
            raise ValueError(f"第 {i + 1} 段：{e}") from e
        length = d * meta["resolution"]
        total += length
        lengths.append(round(length, 2))
        path.extend(seg)
    return dict(path=path, meters=round(total, 2), lengths=lengths)


def plan(req):
    meta, a = read(req["id"])
    cfg = req["site"]
    zones = req.get("zones", [])
    clearance = float(req["clearance"])
    if req.get("single"):
        pts = [cfg["start"], req["single"]]
    else:
        validate(cfg)
        pts = [cfg["start"], *cfg["points"], cfg["finish"]]
    return preview(meta, a, pts, zones, clearance)


def freeze(req):
    if req.get("single"):
        raise ValueError("请校验整条路线")
    result = plan(req)
    meta, a = read(req["id"])
    folder = mapdir(req["id"])
    revision = session_name()
    site = dict(req["site"], map_id=req["id"], revision=revision, kind=meta["kind"])
    out = folder / revision
    out.mkdir()
    write_grid(out, masked(meta, a, req["zones"]), meta, "navigation")
    save(out / "site.json", site)
    data = dict(
        site=site,
        geometry=[meta["w"], meta["h"], meta["resolution"], meta["origin"]],
        clearance=req["clearance"],
        zones=req["zones"],
        **result,
    )
    save(out / "plan.json", data)
    save(folder / "plan.json", data)
    return data


# Each row is a time-ordered 2D lidar sweep in the robot frame plus odometry.
# Offline local scan matching, without global loop closure. Online uses SLAM Toolbox.
def replay(rows, res=0.1):
    if not 2 <= len(rows) <= 6000 or not 0.04 <= res <= 0.25:
        raise ValueError("需要 2 到 6000 帧，分辨率 0.04 到 0.25 米")
    odom = np.array([r["odom"] for r in rows], dtype=float)
    if odom.shape != (len(rows), 3) or not np.isfinite(odom).all():
        raise ValueError("odom 必须为 x、y、yaw 弧度")
    reach = min(25.0, max(float(r.get("range_max", 15)) for r in rows))
    if reach <= 0:
        raise ValueError("无效量程")
    origin = odom[:, :2].min(0) - reach - 2
    width, height = np.ceil((odom[:, :2].max(0) - origin + reach + 2) / res).astype(int)
    if min(width, height) <= 0 or width * height > 16000000:
        raise ValueError("离线地图范围过大")
    grid = np.zeros((height, width), np.int16)
    pose = odom[0].copy()
    trajectory = []
    offsets = np.array([(x, y) for x in range(-2, 3) for y in range(-2, 3)], int)
    for n, r in enumerate(rows):
        dist = np.asarray(
            [float("inf") if v is None else float(v) for v in r["ranges"]]
        )
        if dist.ndim != 1 or not 4 <= len(dist) <= 20000:
            raise ValueError("雷达距离数组长度无效")
        ix = np.arange(0, len(dist), max(1, len(dist) // 540))
        dist = dist[ix]
        theta = r["angle_min"] + ix * r["angle_increment"]
        valid = (dist > 0.1) & ~np.isnan(dist)
        bound = min(reach, r.get("range_max", 15))
        hit = valid & (dist < bound)
        dist = np.minimum(dist, bound)
        if n:
            dx, dy, da = odom[n] - odom[n - 1]
            delta = pose[2] - odom[n - 1, 2]
            c, s = math.cos(delta), math.sin(delta)
            pose += np.array([c * dx - s * dy, s * dx + c * dy, da])
            if hit.sum() >= 8:
                best = 0
                change = np.zeros(3)
                for angle in (0, -0.018, 0.018, -0.036, 0.036):
                    yaw = pose[2] + theta[hit]
                    xs = (
                        (pose[0] - origin[0] + dist[hit] * np.cos(yaw + angle)) / res
                    ).astype(int)
                    ys = (
                        (pose[1] - origin[1] + dist[hit] * np.sin(yaw + angle)) / res
                    ).astype(int)
                    xx = xs + offsets[:, 0, None]
                    yy = ys + offsets[:, 1, None]
                    score = (
                        grid[yy.clip(0, height - 1), xx.clip(0, width - 1)] > 0
                    ).mean(axis=1)
                    score -= 0.025 * (offsets**2).sum(1) + abs(angle)
                    k = score.argmax()
                    if score[k] > best:
                        best = score[k]
                        change = np.array(
                            [offsets[k, 0] * res, offsets[k, 1] * res, angle]
                        )
                pose += change
        uv = (pose[:2] - origin) / res
        if not (0 <= uv[0] < width and 0 <= uv[1] < height):
            raise ValueError("定位发散，检查里程计和角度单位")
        dx, dy = np.cos(theta + pose[2]), np.sin(theta + pose[2])
        if np.any(valid):
            steps = np.arange(0, dist[valid].max(), res * 0.85)
            i, j = np.where(steps[None, :] < dist[valid, None] - res)
            xx = (uv[0] + dx[valid][i] * steps[j] / res).astype(int)
            yy = (uv[1] + dy[valid][i] * steps[j] / res).astype(int)
            mask = (xx >= 0) & (xx < width) & (yy >= 0) & (yy < height)
            grid[yy[mask], xx[mask]] -= 1
            xx = (uv[0] + dx[hit] * dist[hit] / res).astype(int)
            yy = (uv[1] + dy[hit] * dist[hit] / res).astype(int)
            mask = (xx >= 0) & (xx < width) & (yy >= 0) & (yy < height)
            grid[yy[mask], xx[mask]] += 4
        trajectory.append([round(float(x), 4) for x in pose])
    a = np.where(grid > 0, 0, np.where(grid < 0, 254, 205)).astype("uint8")[::-1]
    if not (grid > 0).any() or not (grid < 0).any():
        raise ValueError("没有有效障碍物或可通行区域")
    # Crop unknown margins without changing metric point references.
    rr, cc = np.where(a != 205)
    top, left = max(0, int(rr.min()) - 10), max(0, int(cc.min()) - 10)
    bottom, right = min(len(a), int(rr.max()) + 11), min(a.shape[1], int(cc.max()) + 11)
    origin += np.array([left, len(a) - bottom]) * res
    return a[top:bottom, left:right], [*origin.tolist(), 0.0], trajectory


def sample():
    walls = [(0, 0, 32, 0), (32, 0, 32, 18), (32, 18, 0, 18), (0, 18, 0, 0)]
    for x, y, w, h in [(6, 4, 6, 7), (18, 6, 8, 8), (14, 13, 2, 5), (28, 0, 2, 5)]:
        walls.extend(
            [
                (x, y, x + w, y),
                (x + w, y, x + w, y + h),
                (x + w, y + h, x, y + h),
                (x, y + h, x, y),
            ]
        )
    path = [
        (3, 3),
        (3, 15),
        (13, 15),
        (13, 12),
        (16, 12),
        (16, 3),
        (27, 3),
        (27, 16),
        (30, 16),
        (30, 6),
        (27, 6),
        (27, 2),
        (3, 3),
    ]
    poses = np.vstack(
        [
            np.linspace(a, b, math.ceil(math.dist(a, b) / 0.65), endpoint=False)
            for a, b in zip(path, path[1:])
        ]
    )
    poses[-1] = path[-1]
    theta = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    c, s = np.cos(theta), np.sin(theta)
    rows = []
    for n, (x, y) in enumerate(poses):
        distance = np.full(360, 14.0)
        for u, v, r, t in walls:
            with np.errstate(divide="ignore", invalid="ignore"):
                if u == r:
                    d = (u - x) / c
                    ok = (y + d * s >= min(t, v)) & (y + d * s <= max(t, v))
                else:
                    d = (v - y) / s
                    ok = (x + d * c >= min(u, r)) & (x + d * c <= max(u, r))
            distance = np.minimum(distance, np.where(ok & (d > 0), d, 14.0))
        rows.append(
            dict(
                odom=[x + 0.001 * n, y, 0.0],
                angle_min=-math.pi,
                angle_increment=math.pi / 180,
                range_max=14,
                ranges=distance.round(4).tolist(),
            )
        )
    return rows
