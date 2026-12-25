"""只读转换机载巡检台的实时快照。此文件也会直接拼入远端观察脚本。"""


def _live_number(value):
    # 拒绝布尔值、非有限值及不合理的时刻和坐标。时刻可为 Unix 秒。
    return type(value) in (int, float) and -1e12 < value < 1e12


def _live_points(poses):
    if not isinstance(poses, list) or len(poses) > 20000:
        raise ValueError("机载轨迹格式错误")
    previous = -1
    for p in poses:
        if (
            not isinstance(p, list)
            or len(p) != 3
            or not all(map(_live_number, p))
            or p[0] < max(0, previous)
        ):
            raise ValueError("机载轨迹无效")
        previous = p[0]
    # 均匀抽样，保留起终点。不能只留下最后几分钟的轨迹。
    if len(poses) > 500:
        return [poses[i * (len(poses) - 1) // 499][:] for i in range(500)]
    return [p[:] for p in poses]


def _live_voice(data):
    latest = None
    last_time = -1
    for key in ("announcements", "notices"):
        entries = data.get(key, [])
        if not isinstance(entries, list):
            raise ValueError("机载语音记录异常")
        for item in entries:
            if not isinstance(item, dict):
                raise ValueError("机载语音记录异常")
            fields = ("id", "speech", "voice")
            if not all(isinstance(item.get(k), str) for k in fields):
                continue
            times = {
                k: item[k]
                for k in ("queued", "accepted", "ended")
                if _live_number(item.get(k))
            }
            # 旧版告警仅有 first，不得据此编造受理或完成时间。
            stamp = max(times.values(), default=item.get("first"))
            if _live_number(stamp) and stamp >= 0 and stamp >= last_time:
                latest = {k: item[k] for k in fields}
                latest.update(times)
                last_time = stamp
    return latest


def parse_status(data: dict, now: float) -> dict:
    """now 是机载 time.time() 秒。只返回观察界面所需的实时字段。"""
    if not isinstance(data, dict) or not _live_number(now):
        raise ValueError("机载状态无效")
    cfg, s = data.get("config", {}), data.get("telemetry")
    if not isinstance(cfg, dict) or not isinstance(s, dict) or not s:
        raise ValueError("未收到机载遥测")
    for item in (data, cfg, s):
        if (
            item.get("demo")
            or item.get("simulation")
            or item.get("source") in ("simulation-only", "reference-only")
            or item.get("map") == "LIDO_SIM_ONLY"
        ):
            raise ValueError("不能旁观模拟或参考数据")
        if item.get("connected") is False or item.get("offline"):
            raise ValueError("机载状态已断开")
    if data.get("state") not in ("记录中", "静态预览"):
        raise ValueError("机载任务未运行或已结束")
    for stamp in (data.get("updated"), s.get("stamp")):
        if not _live_number(stamp) or not -0.2 <= now - stamp <= 3.0:
            raise ValueError("机载状态或定位数据已过期")
    if not all(_live_number(s.get(key)) for key in ("x", "y", "yaw")):
        raise ValueError("机载位姿无效")
    if data["state"] == "静态预览":
        return dict(s=s.copy(), mission=None, voice=None)
    # field.Mission 用 dict(cfg, field=True) 构造运行中报告的 config。
    if cfg.get("field") is not True:
        raise ValueError("缺少实机巡检标记")
    if not isinstance(s.get("map"), str) or not s["map"] or cfg.get("map") != s["map"]:
        raise ValueError("机载地图与巡检路线不匹配")
    steps = cfg.get("steps")
    if not isinstance(steps, list) or not steps:
        raise ValueError("未收到机载巡检路线")
    route = []
    for p in steps:
        if (
            not isinstance(p, dict)
            or not isinstance(p.get("id"), str)
            or not p["id"]
            or not _live_number(p.get("x"))
            or not _live_number(p.get("y"))
        ):
            raise ValueError("机载巡检点位无效")
        route.append(dict(id=p["id"], x=p["x"], y=p["y"]))
    hits, events = data.get("hits"), data.get("events")
    if not isinstance(hits, list) or len(hits) > 5 or not isinstance(events, list):
        raise ValueError("签到或告警记录异常")
    target, phase = s.get("target"), s.get("phase")
    if not isinstance(target, str) or not isinstance(phase, str):
        raise ValueError("未收到目标或巡检阶段")
    mission = dict(
        target=target,
        phase=phase,
        hits=len(hits),
        alerts=len(events),
        steps=route,
        poses=_live_points(data.get("poses")),
    )
    return dict(s=s.copy(), mission=mission, voice=_live_voice(data))
