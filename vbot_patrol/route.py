import json, math, re, statistics, time
from field import validate, save, ROOT, session_name, xy, number

# These are survey prompts, never coordinates or preassigned detections.
STOPS = [
    ("S", "起点，朝下坡方向"),
    ("R1", "坡底安全位置，向右转入长廊"),
    ("P1", "第一处贴纸中心"),
    ("P2", "左前方第二处贴纸中心"),
    ("BIN1", "停在通道内，面向右侧第一处垃圾桶"),
    ("BIKE", "正面观察左侧自行车区域"),
    ("FIRE", "正面观察右侧灯杆底部"),
    ("ROAD", "在障碍前安全距离停车，正对路障"),
    ("PASS", "确认可通行的绕障侧通道"),
    ("P4", "第四处贴纸中心"),
    ("R2", "转入右侧小路"),
    ("BIN2", "正对右侧第二处垃圾桶"),
    ("GREEN", "正对右侧草坪与泥土地交界"),
    ("P5", "第五处贴纸中心"),
    ("END", "越过终点线后保留机身长度和停车余量"),
]
LOOK = {"BIN1", "BIKE", "FIRE", "ROAD", "BIN2", "GREEN"}
PIDS = ["P1", "P2", "P3", "P4", "P5"]


def estimate(samples):
    if len(samples) < 6:
        raise ValueError("有效定位样本太少")
    x, y = [statistics.median(v[i] for v in samples) for i in (0, 1)]
    if max(math.hypot(a - x, b - y) for a, b, _ in samples) > 0.15:
        raise ValueError("平移抖动超过 15 厘米")
    yaw = math.atan2(
        sum(math.sin(c) for _, _, c in samples), sum(math.cos(c) for _, _, c in samples)
    )
    if any(math.cos(c - yaw) < math.cos(math.radians(8)) for _, _, c in samples):
        raise ValueError("朝向变化过大")
    return dict(x=round(x, 3), y=round(y, 3), yaw=round(math.degrees(yaw), 2))


def check_motion(cfg, age, speed, permit, ready, start=None):
    if not ready or not permit:
        raise RuntimeError("导航或独立安全监控未就绪")
    if not all(0 <= v <= cut for v, cut in age):
        raise RuntimeError("传感器或安全心跳已过期")
    if not 0 <= speed <= min(cfg["speed"], 1.5):
        raise RuntimeError("实测速度超出方案限制")
    if (
        start is not None
        and math.dist(start, xy(cfg["start"])) > cfg["start"]["radius"]
    ):
        raise RuntimeError("不在起点范围")


def located(s, name):
    return (
        bool(name)
        and s["map"] == name
        and (s["mode"], s["loc"], s["odom"], s["map_status"]) == (3, 3, 2, 4)
    )


def guard(s, cfg, start=False):
    if s["charging"] or s["fault"] or not 20 <= s["battery"] <= 100:
        raise RuntimeError("充电中、电池异常或电量不足")
    if s["lidar"] < 100 or not located(s, cfg["map"]):
        raise RuntimeError("激光或地图定位不可用")
    if start and (
        abs(s["turn"]) > 0.1 or s["speed"] > 0.08 or angle(s, cfg["start"]) > 15
    ):
        raise RuntimeError("起点朝向或静止检查失败")
    check_motion(cfg, [], s["speed"], True, True, xy(s) if start else None)


def angle(s, p):
    return abs(math.remainder(math.degrees(s["yaw"]) - p["yaw"], 360))


def plan(name, steps):
    if not re.fullmatch("[A-Za-z0-9_-]{1,64}", name):
        raise ValueError("地图名无效")
    ids = [p["id"] for p in steps]
    if (
        ids[0] != "S"
        or ids[-1] != "END"
        or not all(re.fullmatch("[A-Z0-9-]{1,32}", key) for key in ids)
        or len(ids) != len(set(ids))
        or [i for i in ids if not i.startswith("V-") and i != "P3"]
        != [i for i, _ in STOPS]
        or [i for i in ids if i in PIDS] != PIDS
    ):
        raise ValueError("请核对顺序，必须含 P1–P5 及全部观察位")
    for i, p in enumerate(steps):
        if not 0.1 <= number(p["radius"]) <= 0.5 or abs(number(p["yaw"])) > 180:
            raise ValueError("半径或朝向错误")
        if i and not 0.25 <= math.dist(xy(p), xy(steps[i - 1])) <= 25:
            raise ValueError("相邻点过近或超过 25 米，请检查或增加 V- 途经点")
    return validate(
        dict(
            name="丽都 · " + name,
            map=name,
            speed=0.38,
            command_speed=0.24,
            threshold=0.75,
            road_threshold=0.70,
            stationary_check=True,
            start=steps[0],
            finish=steps[-1],
            steps=steps,
            points=[p for p in steps if p["id"] in PIDS],
        )
    )


def load(path):
    data = json.loads(path.read_text())
    if (
        not isinstance(data, dict)
        or data.get("source") != "vbot-survey"
        or data.get("simulation")
        or data.get("map") == "LIDO_SIM_ONLY"
    ):
        raise ValueError("仅接受 Vbot 实地采点文件")
    return plan(data["map"], data["steps"])


def sample(io, name):
    samples = {}
    end = time.monotonic() + 4
    while time.monotonic() < end:
        s = io.status()
        if not located(s, name) or s["speed"] > 0.08 or abs(s["turn"]) > 0.12:
            raise ValueError("请检查定位和静止状态")
        samples[s["stamp"]] = (s["x"], s["y"], s["yaw"])
        if len(samples) >= 12:
            break
        time.sleep(0.05)
    return estimate(list(samples.values()))


def survey(io, name, after, radius):
    if not 0.1 <= radius <= 0.5:
        raise ValueError("请确认半径范围 0.10–0.50 米")
    steps = []
    tasks = STOPS.copy()
    idx = [i for i, _ in tasks].index(after)
    if not 3 <= idx < 9:
        raise ValueError("请指定 P2 至 P4 之间紧邻 P3 之前的点")
    tasks.insert(idx + 1, ("P3", "第三处贴纸中心，按现场确认"))
    out = ROOT / "surveys" / (session_name() + ".json")
    while len(steps) < len(tasks):
        key, hint = tasks[len(steps)]
        entry = input(f"{key} {hint}，停稳回车，+ 插入途经点，- 撤回：").strip()
        if entry == "-":
            if steps:
                last = steps.pop()
                if last["id"].startswith("V-"):
                    tasks.pop(len(steps))
            continue
        if entry == "+":
            tasks.insert(len(steps), (f"V-{len(steps)}", "加密途经点"))
            continue
        if entry:
            continue
        try:
            p = dict(id=key, radius=radius if key in PIDS else 0.30, **sample(io, name))
            if steps and not 0.25 <= math.dist(xy(p), xy(steps[-1])) <= 25:
                raise ValueError("相邻点距离须在 0.25–25 米内")
            steps.append(p)
            save(out.with_suffix(".partial"), steps)
            print(p)
        except ValueError as e:
            print(e)
    plan(name, steps)
    save(out, dict(source="vbot-survey", map=name, steps=steps))
    print("已采集", out)
