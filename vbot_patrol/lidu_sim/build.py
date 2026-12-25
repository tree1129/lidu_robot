"""Offline Lido course. Only imported local project modules are pure planning/evaluation code."""

import csv, json, math, sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from grids import preview, pixel, write_grid
from route import plan, load, LOOK, PIDS
from patrol import Patrol
from navigation import Navigator


def save(name, data):
    (HERE / name).write_text(
        json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2) + "\n",
        encoding="utf8",
    )


# Centreline traced in the 332 x 558 user-supplied detail. Straight segments and quadratic rounds.
raw = [(125, 451)]


def line(x, y):
    raw.append((x, y))


def q(x, y, x1, y1, n=12):
    a, b = raw[-1]
    for t in np.linspace(0, 1, n + 1)[1:]:
        line(
            (1 - t) ** 2 * a + 2 * t * (1 - t) * x + t * t * x1,
            (1 - t) ** 2 * b + 2 * t * (1 - t) * y + t * t * y1,
        )


line(58, 453)
q(49, 453, 49, 444)
b1 = len(raw) - 7
line(47.5, 369)
line(50, 306)
b2 = len(raw) - 1
line(42.5, 142)
q(41.5, 123, 50, 108)
line(59, 93)
b3 = len(raw) - 1
q(65, 79, 81, 80)
line(195, 81.5)
parts = [20399, 31534, 45252, 30862]
lengths = np.array(parts) * 120 / sum(parts)
bounds = [0, b1, b2, b3, len(raw) - 1]
chunks = []
for i, ln in enumerate(lengths):
    seg = np.array(raw[bounds[i] : bounds[i + 1] + 1])
    ss = np.linalg.norm(np.diff(seg, axis=0), axis=1)
    chunks.extend((ss / ss.sum() * ln).tolist())
stations = np.r_[0, np.cumsum(chunks)]
deltas = np.diff(raw, axis=0) * [1, -1]
scaled = (
    deltas / np.linalg.norm(deltas, axis=1, keepdims=True) * np.array(chunks)[:, None]
)
metric = np.vstack(([0, 0], scaled.cumsum(axis=0)))


def interp(s, arr=metric):
    return np.array([np.interp(s, stations, arr[:, i]) for i in [0, 1]])


def base(s):
    return interp(s)


def direction(s):
    d = base(min(120, s + 0.22)) - base(max(0, s - 0.22))
    return d / np.linalg.norm(d)


def normal(s):
    dx, dy = direction(s)
    return np.array([-dy, dx])


def road_offset(s):
    # A hypothetical pass on the left, clear of the centrally positioned road signs.
    t = max(0, min(1, (s - 77.9) / 2.65, (85.15 - s) / 2.65))
    return 1.49 * (3 * t * t - 2 * t * t * t)


def course(s):
    return base(s) + normal(s) * road_offset(s)


def yaw(s):
    d = direction(s)
    return math.degrees(math.atan2(d[1], d[0]))


# ID, chainage, title, source frame time (approx.), view direction, field interpretation.
stage = [
    (
        "S",
        0,
        "起点",
        0,
        "朝图左下坡",
        "起点带横跨坡道。按截图朝左出发，经过坡道后向右转入长廊。",
    ),
    (
        "R1",
        lengths[0],
        "坡底右转",
        22,
        "转入长廊",
        "录像约 00:20 开始转弯。留意坡底柱脚、灌木边缘和横穿行人。",
    ),
    (
        "P1",
        30.5,
        "第一签到点",
        35,
        "地贴中心",
        "画面中可见第一处圆形巡检地贴。模拟停稳 2 秒后按序签到。",
    ),
    (
        "P2",
        44.5,
        "第二签到点",
        55,
        "前方偏左",
        "灯带旁出现第二处地贴。核对地贴中心，随后准备看向右侧。",
    ),
    (
        "BIN1",
        lengths[:2].sum(),
        "垃圾桶 ①",
        74,
        "向右观察",
        "截图唯一明确标出的垃圾桶。录像为分类桶，讲解称正式比赛会布置溢出垃圾。",
    ),
    (
        "BIKE",
        58.6,
        "自行车",
        100,
        "向左观察",
        "单辆黄色自行车靠近缠灯立柱。应同时拍到自行车和被占用的公共通道。",
    ),
    (
        "P3",
        65,
        "第三签到点",
        None,
        "暂定位置",
        "缺少可信的第三处地贴或口述定位。暂放在自行车与灯杆之间，仅为演练五点顺序。",
    ),
    (
        "FIRE",
        71.1,
        "模拟火情",
        131,
        "向右看灯杆下方",
        "讲解指向灯杆下方，录像中未出现正式火焰道具。蓝色小标识不算签到点。",
    ),
    (
        "ROAD",
        77.8,
        "道路障碍",
        154,
        "正前方观察",
        "录像中只有一块黄色警示牌。按讲解模拟三件黄黑路障，先停稳观察，再尝试绕行。",
    ),
    (
        "PASS",
        81.5,
        "绕障示意",
        165,
        "假设从左侧绕行",
        "按假定通道宽度绕过障碍。绕行方向与余量都需要现场核对，不能据此指挥真机。",
    ),
    (
        "P4",
        86.1,
        "第四签到点",
        176,
        "转弯前停稳",
        "录像口述确认 P4。地贴位于长廊尽头转弯前，不能直接切角跳过。",
    ),
    (
        "R2",
        lengths[:3].sum(),
        "右转入巷",
        182,
        "沿弧线右转",
        "从有顶长廊进入较暗的巷道。右转后，行进方向右侧位于图的下方。",
    ),
    (
        "BIN2",
        96.5,
        "垃圾桶 ②",
        196,
        "向右观察",
        "右转后的第二组分类桶，需单独取证。不能按位置自动判定有垃圾溢出。",
    ),
    (
        "GREEN",
        108.6,
        "绿化异物",
        215,
        "向右观察",
        "讲解指向草坪和裸土交界处，预计放置黑色垃圾袋。该画面仅用于定位观察方向。",
    ),
    (
        "P5",
        115,
        "第五签到点",
        235,
        "地贴中心",
        "路边白色底座旁可见第五处圆形巡检地贴。按序停稳后再前往终点。",
    ),
    (
        "END",
        120,
        "终点",
        244,
        "越线后停车",
        "录像末尾出现终点带。图中终点按截图标线绘制，模拟以线为终止位置，实际停车余量未测量。",
    ),
]


def number(v):
    return float(round(float(v), 4))


def pair(a):
    return [number(v) for v in a]


def category(k):
    return (
        "check"
        if k in PIDS
        else "look"
        if k in LOOK
        else "terminal"
        if k in ["S", "END"]
        else "via"
    )


nodes = []
for key, s, title, stamp, face, desc in stage:
    x, y = course(s)
    angle = yaw(s)
    if key in ["BIN1", "FIRE", "BIN2", "GREEN"]:
        angle -= 90
    if key == "BIKE":
        angle += 90
    if key == "R1":
        angle = 90
    dwell = 0 if key == "S" else 2 if key in PIDS else 6 if key in LOOK else 0.7
    nodes.append(
        dict(
            id=key,
            s=number(s),
            x=number(x),
            y=number(y),
            yaw=number(math.remainder(angle, 360)),
            radius=0.3,
            name=title,
            type=category(key),
            dwell=dwell,
            sec=stamp,
            face=face,
            note=desc,
        )
    )
samples = sorted(
    set([number(v) for v in np.arange(0, 120.01, 0.1)] + [p["s"] for p in nodes])
)
tr = np.array([course(s) for s in samples])
chain = np.r_[0, np.cumsum(np.linalg.norm(np.diff(tr, axis=0), axis=1))]


def path_at(s):
    return np.array([np.interp(s, samples, tr[:, i]) for i in [0, 1]])


for p in nodes:
    p["distance"] = number(np.interp(p["s"], samples, chain))
cfg = plan("LIDO_SIM_ONLY", nodes)
cfg.update(
    name="丽都黄色巡检段 · 离线假设",
    source="simulation-only",
    simulation=True,
    field=False,
    note="本地起点原点，图右为 +X，图上为 +Y。禁止用于真机。P3 暂定。",
    dimensions=parts,
    segments=list(map(number, lengths)),
    centerline_m=120,
    travel_m=number(chain[-1]),
)
save("simulation_route.json", cfg)
try:
    load(HERE / "simulation_route.json")
except ValueError:
    pass
else:
    raise AssertionError("Field loader did not reject simulation")
with (HERE / "模拟点位.csv").open("w", encoding="utf-8-sig", newline="") as f:
    w = csv.writer(f)
    w.writerow(
        [
            "仅仿真",
            "点位",
            "中心线里程 m",
            "模拟X m",
            "模拟Y m",
            "模拟朝向 °",
            "停留 s",
            "录像约秒",
            "动作",
            "依据与限制",
        ]
    )
    for p in nodes:
        w.writerow(
            [
                p[k]
                for k in [
                    "id",
                    "name",
                    "s",
                    "x",
                    "y",
                    "yaw",
                    "dwell",
                    "sec",
                    "face",
                    "note",
                ]
            ]
        )
# Static occupancy model for offline checks only. Unknown surrounds the synthetic corridor.
origin = [-26.0, -6.0, 0.0]
res = 0.05
w, h = 900, 1740
meta = dict(origin=origin, resolution=res, w=w, h=h)


def px(p):
    return pixel(meta, p)


grid = Image.new("L", (w, h), 205)
draw = ImageDraw.Draw(grid)


def disk(pt, r, value):
    x, y = px(pt)
    k = round(r / res)
    draw.ellipse((x - k, y - k, x + k, y + k), fill=value)


for pad, ink in [(0.15, 0), (0, 254)]:
    for s in np.arange(0, 120.01, 0.05):
        half = float(
            np.interp(
                s,
                [0, 15, 19, 71, 77, 86, 93, 120],
                [1.65, 1.65, 2.2, 2.2, 2.45, 2.45, 1.95, 1.95],
            )
        )
        disk(base(s), half + pad, ink)
obstacles = []


def obst(s, b, r, kind):
    v = base(s) + normal(s) * b
    disk(v, r, 0)
    obstacles.append(dict(x=number(v[0]), y=number(v[1]), radius=r, kind=kind))


for b in [-0.6, 0, 0.6]:
    obst(81.5, b, 0.17, "模拟路障")
for s in [24, 33, 42, 51, 60, 69, 76]:
    for side in (-1, 1):
        obst(s, side * 1.96, 0.12, "假设柱脚")
for s, b, kind in [
    (lengths[:2].sum(), -1.92, "桶站①"),
    (58.6, 1.85, "单车"),
    (71.1, -1.94, "灯杆"),
    (96.5, -1.7, "桶站②"),
    (108.6, -1.75, "绿化边缘"),
]:
    obst(s, b, 0.25, kind)
a = np.array(grid)
write_grid(HERE, a, meta, "simulation")
grid.save(HERE / "grid.png")
checks = preview(meta, a, nodes, [], 0.45)
# Check swept circle against obstacles and unknown space along the actual animation trace.
u, v = np.meshgrid(np.arange(-9, 10), np.arange(-9, 10))
mask = u * u + v * v <= 81
for s in np.arange(0, 120.001, 0.025):
    x, y = px(course(s))
    assert (a[y + v[mask], x + u[mask]] == 254).all(), s
save(
    "geometry.json",
    dict(
        source="simulation-only",
        resolution=res,
        origin=origin,
        obstacles=obstacles,
        columns=[
            "station_m",
            "x_m",
            "y_m",
            "screen_image_x",
            "screen_image_y",
            "path_m",
        ],
        samples=[
            [s, *pair(pt), *pair(interp(s, np.array(raw))), number(dist)]
            for s, pt, dist in zip(samples, tr, chain)
        ],
    ),
)

# No device modules. Drive the real offline transition logic with invented telemetry, never send goals.
nav = Navigator(cfg)
runner = Patrol(cfg)


def state(t, x, y, angle, v=0):
    return dict(
        stamp=t,
        x=x,
        y=y,
        yaw=math.radians(angle),
        charging=False,
        fault=False,
        seq=1,
        map=cfg["map"],
        mode=3,
        loc=3,
        odom=2,
        map_status=4,
        battery=80,
        lidar=8000,
        speed=v,
        turn=0,
    )


t = 0
prev = nodes[0]
actions = []
nodes[0].update(at=0, leave=0)
with (HERE / "simulation_poses.jsonl").open("w") as fp:

    def step(pt, angle, vel):
        global t
        s = state(round(t, 3), *pair(pt), angle, vel)
        p = nav.target
        op = nav.advance(s, t)
        if nav.since is not None:
            nav.photos.add(t)
        if op == "arrived":
            actions.append(p["id"])
        row = dict(
            type="pose",
            t=round(t, 3),
            x=s["x"],
            y=s["y"],
            stationary=op == "arrived" and p["id"] in PIDS + ["END"],
        )
        runner.feed(row)
        fp.write(json.dumps(row) + "\n")
        t = round(t + 0.2, 4)
        return op

    for target in nodes[1:]:
        assert step([prev["x"], prev["y"]], prev["yaw"], 0) == "go"
        for d in np.arange(
            prev["distance"] + 0.048, target["distance"] - 0.0001, 0.048
        ):
            s = np.interp(d, chain, samples)
            assert step(path_at(s), yaw(s), 0.24) == "wait"
        target["at"] = t
        for _ in range(50):
            if step([target["x"], target["y"]], target["yaw"], 0) == "arrived":
                break
        else:
            raise AssertionError(target["id"])
        target["leave"] = t
        prev = target
nodes[-1]["leave"] = runner.finish
save("simulation_route.json", cfg)
assert nav.phase == "done" and len(runner.hits) == 5 and runner.finish is not None
save(
    "checks.json",
    dict(
        source="simulation-only",
        nodes=actions,
        simulated_hits_s=runner.hits,
        simulated_end_s=runner.finish,
        offline_Astar_m=checks["meters"],
        segment_m=checks["lengths"],
        clearance_m=0.45,
        swept_check_spacing_m=0.025,
        field_loader_rejected=True,
        synthetic_observations=True,
    ),
)
print("centre line", lengths, chain[-1], checks["meters"], runner.finish)
for p in nodes:
    print(
        p["id"],
        p["s"],
        p["x"],
        p["y"],
        round(235 + p["x"] * 8.5, 1),
        round(714 - p["y"] * 8.5, 1),
    )
