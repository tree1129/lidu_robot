"""Vbot project entry point. No mode or control writes on check, survey or preview."""

import argparse, sys, signal, threading, time, queue, re, select, fcntl
from collections import deque
from pathlib import Path
import math
from field import ROOT, session_name, save, Mission
from route import survey, load, located, guard, LOOK, PIDS, angle, xy
from announcements import SpeechQueue, DeviceVoice, LINES
from navigation import Navigator
from sensors import Inputs, clock, blocked, rclpy, call
from dashboard import serve


def mapping(io, args):
    from slam_msgs.srv import SetSlamMode

    name = args.map
    if args.action != "begin" and not re.fullmatch("[A-Za-z0-9_-]{1,64}", name):
        raise ValueError("需指定地图名")
    s = io.status()
    if s["speed"] > 0.08 or abs(s["turn"]) > 0.12 or s["odom"] != 2:
        raise RuntimeError("静止或里程计检查未通过")
    if args.action == "save":
        if s["mode"] != 2 or s["map_status"] != 1 or not s["keyframes"]:
            raise RuntimeError("无有效建图会话")
    elif s["mode"] == 2:
        raise RuntimeError("已处于建图会话，拒绝覆盖")
    if args.action == "begin":
        name = ""
    mode = 3 if args.action == "load" else 2
    c = io.node.create_client(SetSlamMode, "/slam/set_slam_mode")
    if not c.wait_for_service(timeout_sec=3):
        raise RuntimeError("SLAM 服务未就绪")
    code = args.action + " " + (name or "NEW")
    if input(f"确认静止、无其他会话、保存使用全新名称，输入 {code}：") != code:
        return
    r = call(
        c,
        SetSlamMode.Request(
            mode=mode, map_name=name, client_id="lidu", client_req_id=time.time_ns()
        ),
        6,
    )
    print(r.accepted, r.message, r.server_task_id)
    if not r.accepted:
        raise RuntimeError("请求被拒绝")
    end = clock() + 60
    frames = set()
    while clock() < end:
        time.sleep(0.3)
        s = io.status()
        if s["map_status"] == 5:
            raise RuntimeError("地图保存失败")
        ok = (
            located(s, name)
            if name
            else s["mode"] == 2 and s["map_status"] == 1 and s["odom"] == 2
        )
        if ok:
            frames.add(s["stamp"])
        else:
            frames.clear()
        if len(frames) >= 4:
            print("状态确认", s)
            return
    raise RuntimeError("60 秒内未确认模式就绪，检查状态，勿重复提交")


def camera(io, d, results, cancel, frames=None):
    try:
        while not cancel.is_set():
            s = io.status()
            start = clock()
            scene = io.jpeg()
            # The same validated image is available before inference finishes.
            if frames is not None:
                frames.append((start, scene.ts, scene.jpeg, s))
            hits = d.detect(scene.jpeg)
            results.put((start, scene, hits, s))
            cancel.wait(0.035)
    except Exception as ex:
        results.put(ex)


def save_arrival_view(m, p, since, first_stamp, confirmed, t, frames):
    """Commit one JPEG after the trial stop check, only from this dwell."""
    key = p["id"]
    if key not in LINES or any(v["id"] == key for v in m.views):
        return
    for start, ts, jpeg, pose in reversed(frames.copy()):
        ft = start - m.begin
        if not (
            since is not None and since <= ft <= t and t - ft <= 2.5
            and first_stamp <= ts <= confirmed["stamp"] + 0.1
            and abs(pose["stamp"] - ts) <= 0.55
            and located(pose, m.cfg["map"])
            and pose["seq"] == confirmed["seq"] == m.cfg["odom_seq"]
            and math.dist(xy(pose), xy(p)) <= p["radius"]
            and angle(pose, p) <= 12
            and 0 <= pose["speed"] < 0.08 and abs(pose["turn"]) < 0.12
            and jpeg
        ):
            continue
        name = "view-" + key + ".jpg"
        try:
            save(m.folder / name, jpeg)
        except OSError:
            m.runner.record(t, "warn", key + " · 到点照片写入失败")
            raise
        m.views.append(dict(id=key, t=ft, photo=name, x=pose["x"], y=pose["y"],
                            stamp=ts))
        m.runner.record(t, "ok", key + " · 到点照片已保存")
        return
    m.runner.record(t, "warn", key + " · 本次停稳期间无有效相机帧，未保存照片")


def observe(m, nav, t, result, pending):
    start, scene, hits, s = result
    ft = max(0, start - m.begin)
    m.snapshot(ft, scene.jpeg)
    key = nav.target["id"]
    if nav.since is not None and ft >= nav.since and any(a["usable"] for a in hits):
        nav.photos.add(scene.ts)
        if (m.cfg.get("trial") != "lidu-5" and key in LOOK | set(PIDS)
                and not any(v["id"] == key for v in m.views)):
            name = "view-" + key + ".jpg"
            save(m.folder / name, scene.jpeg)
            m.views.append(dict(id=key, t=ft, photo=name, x=s["x"], y=s["y"]))
    considered = set()
    for a in sorted(hits, key=lambda h: -h["score"]):
        if (
            not a["usable"]
            or a["score"] < min(m.cfg["threshold"], m.cfg["road_threshold"])
            or a["category"] == "正常环境"
        ):
            continue
        if a["category"] in considered:
            continue
        considered.add(a["category"])
        pos = scene.locate(a)
        source = "雷达区域估位" if pos else "拍摄机位，未测得目标距离"
        x, y = pos or (s["x"], s["y"])
        alarm = m.observe(t, a["category"], a["score"], x, y, scene.jpeg, ft, source)
        if alarm:
            alarm.update(region=a["region"], size=a["size"], sync_s=scene.sync)
            pending.put(alarm)


def patrol(io, path, *, trial=False):
    from actuator import Output

    monitor = None
    if trial:
        from trial_monitor import TrialMonitor
        from trial_route import load_trial
        from trial_vision import Detector
        from trial_guard import verify_stop

        cfg = load_trial(path)
        monitor = TrialMonitor(io, cfg, blocked)
        detector = Detector()
        print("试跑起点预检", monitor.preflight(detector))
        print("试跑中遇近障、按 p 或断开控制台即结束，不自动续走。")
        if (
            input(
                "已在平地验证导航方向和制动，并现场核对坡道、绕行、P3 进出、转弯和缺测段，输入 VERIFIED："
            )
            != "VERIFIED"
        ):
            return
    else:
        from vision import Detector

        cfg = load(path)
        guard(io.status(), cfg, True)
        if blocked(io):
            raise RuntimeError("起点前方净空不足")
        detector = Detector()
        detector.detect(io.jpeg().jpeg)
    nav = Navigator(cfg)
    output = Output()
    voice = DeviceVoice(io.node)
    if (
        input(
            "确认已获许可、实地验证路线/避障/音量，已拔充电线，专人持急停、通道安全。输入 SAFE："
        )
        != "SAFE"
    ):
        return
    if (
        input(
            "试跑待发。输入 GO 回车启动，p 或 q 回车结束："
            if trial
            else "等待裁判发令。输入 GO 后回车启动。p 暂停，r 继续，q 结束，均需回车："
        )
        != "GO"
    ):
        return
    if monitor:
        monitor.preflight(detector)
    begun = clock()
    guard(io.status(), cfg, True)
    folder = ROOT / "runs" / session_name()
    m = Mission(cfg, folder)
    m.begin = begun
    server = serve(folder)
    cancel = threading.Event()
    pending = SpeechQueue(voice, begun)
    results = queue.Queue()
    frames = deque(maxlen=8) if monitor else None
    workers = [
        threading.Thread(
            target=camera, args=(io, detector, results, cancel, frames), daemon=True
        ),
    ]
    reason = "已终止"
    paused = False
    try:
        for w in workers:
            w.start()
        pending.thread.start()
        output.start()
        last_frame = last_pose = -1
        while not m.stop:
            output.beat()
            pending.poll(m)
            t = clock() - begun
            if t >= 1800:
                reason = "已到时限"
                break
            if select.select([sys.stdin], [], [], 0)[0]:
                cmd = sys.stdin.readline()
                if not cmd or cmd.strip() == "q":
                    reason = "人工结束或控制台断开"
                    break
                if cmd.strip() in ("p", "r"):
                    paused = cmd.strip() == "p"
            if trial and paused:
                reason = "试跑人工停止"
                break
            leg = nav.index
            segment = None if nav.phase == "ready" else leg
            s = monitor.read(segment) if monitor else io.status()
            guard(s, cfg)
            while not results.empty():
                result = results.get()
                if isinstance(result, Exception):
                    raise result
                last_frame = result[0] - begun
                if t - last_frame > 2:
                    raise RuntimeError("视觉处理滞后")
                observe(m, nav, t, result, pending)
            if last_frame < 0:
                if t > 4:
                    raise RuntimeError("视觉未就绪")
                time.sleep(0.06)
                continue
            if t - last_frame > 2.5 or t < m.write_after:
                raise RuntimeError("图像过期或存储故障")
            # Keep the drive stopped until the current announcement finishes.
            # Heartbeat, camera, localization, operator input and timeout checks continue.
            if nav.phase == "next" and pending.active:
                if not pending.thread.is_alive():
                    raise RuntimeError("播报线程意外结束")
                m.telemetry = dict(
                    s, target=m.telemetry.get("target"), phase="speaking"
                )
                if t - last_pose >= 0.25:
                    last_pose = t
                    m.pose(t, s["x"], s["y"])
                time.sleep(0.08)
                continue
            if monitor:
                s = monitor.read(segment)
            p = nav.target
            settled_since = nav.since
            op = nav.advance(s, t, False if monitor else blocked(io), paused)
            m.telemetry = dict(s, target=p["id"], phase=nav.phase)
            if op == "go":
                if clock() - begun >= 1800:
                    raise RuntimeError("已到时限")
                if monitor:
                    monitor.before_goal(leg)
                output.go(p, cfg["command_speed"])
                m.runner.record(t, "info", "导航已受理 " + p["id"])
            if op in ("stop", "arrived"):
                output.stop()
                if monitor:
                    s = monitor.confirm(leg, output.beat)
                    t = clock() - begun
                    m.telemetry = dict(s, target=p["id"], phase=nav.phase)
                    if op == "arrived":
                        save_arrival_view(m, p, settled_since, min(nav.samples), s, t, frames)
                m.runner.record(
                    t, "info", ("已停稳 " if op == "arrived" else "暂停 ") + p["id"]
                )
            if t - last_pose >= 0.25 or op == "arrived":
                last_pose = t
                arrival = p["id"] if op == "arrived" else None
                pending.put(
                    m.pose(
                        t, s["x"], s["y"], arrival in PIDS + ["END"], arrival=arrival
                    )
                )
            if nav.phase == "done":
                if m.runner.finish is None:
                    raise RuntimeError("签到序列不完整")
                reason = "已到终点"
                break
            time.sleep(0.08)
    except BaseException as ex:
        reason = "任务停止 " + (str(ex) or type(ex).__name__)
        raise
    finally:
        cancel.set()
        normal = reason == "已到终点"
        if not normal:
            pending.cancel.set()
        stopped = False
        try:
            output.end()
            if monitor and not normal:
                verify_stop(io, lambda: None)
            stopped = True
        finally:
            try:
                pending.finish(m, normal and stopped)
            finally:
                if not stopped:
                    reason = "停止监控异常，请核查现场"
                if not m.stop:
                    m.close(reason, clock() - begun)
            for w in workers:
                if w.is_alive():
                    w.join(timeout=2)
            print("报告", folder)
            time.sleep(5)
            server.shutdown()


def preview(io, seconds):
    from vision import Detector

    detector = Detector()
    folder = ROOT / "preview" / session_name()
    server = serve(folder)
    start = clock()
    try:
        while clock() - start < seconds:
            scene = io.jpeg()
            hits = detector.detect(scene.jpeg)
            t = clock() - start
            s = io.status()
            s.update(
                blocked=blocked(io), sync=scene.sync, projection=scene.error or "正常"
            )
            save(folder / "latest.jpg", scene.jpeg)
            save(
                folder / "status.json",
                dict(
                    state="静态预览",
                    telemetry=s,
                    time=t,
                    hits=[],
                    events=[],
                    poses=[],
                    log=[],
                    windows=hits,
                    updated=time.time(),
                    session=folder.name,
                    frame_time=t,
                ),
            )
            print(round(t, 1), s["projection"], s["sync"], s["blocked"])
    finally:
        server.shutdown()
        for f in ["latest.jpg", "status.json"]:
            (folder / f).unlink(missing_ok=True)
        if folder.exists():
            folder.rmdir()


def survey_status(io, seconds):
    from foxglove_msgs.msg import CompressedImage
    from sensors import sensor

    folder = ROOT / "survey-log" / session_name()
    folder.mkdir(parents=True)
    print("状态记录", folder)

    def grid(msg):
        if msg.format.lower().startswith("png") and bytes(
            msg.data[:8]
        ) == bytes.fromhex("89504e470d0a1a0a"):
            save(folder / "grid.png", bytes(msg.data))
            save(
                folder / "metadata.json",
                dict(format=msg.format, frame=msg.frame_id, seconds=msg.timestamp.sec),
            )

    io.node.create_subscription(CompressedImage, "/grid_map/compressed", grid, sensor)
    end = clock() + seconds
    poses = []
    while clock() < end:
        s = io.status()
        print(
            "模式",
            s["mode"],
            "地图",
            s["map"],
            "跟踪",
            s["odom"],
            s["loc"],
            "关键帧",
            s["keyframes"],
            "x y yaw°",
            round(s["x"], 3),
            round(s["y"], 3),
            round(s["yaw"] * 180 / 3.14159265, 1),
        )
        poses.append(s)
        save(folder / "poses.json", poses)
        time.sleep(0.5)


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("check")
    for cmd in ("preview", "watch"):
        sub.add_parser(cmd).add_argument(
            "--seconds", type=int, default=60, choices=range(1, 601), metavar="1..600"
        )
    sub.add_parser("begin").set_defaults(map="")
    for k in ["load", "save"]:
        sub.add_parser(k).add_argument("map")
    p = sub.add_parser("survey")
    p.add_argument("map")
    p.add_argument("--after", required=True, help="P3 前一个观察点或签到点")
    p.add_argument("--radius", type=float, required=True)
    sub.add_parser("run").add_argument("path", type=Path)
    sub.add_parser("trial-run").add_argument("path", type=Path)
    args = parser.parse_args()
    lock = (ROOT / ".session").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)

    def interrupt(*_):
        raise KeyboardInterrupt()

    for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupt)
    io = Inputs()
    try:
        io.wait_ready()
        if args.action == "check":
            from probe import check

            check(io)
        elif args.action == "preview":
            preview(io, args.seconds)
        elif args.action == "watch":
            survey_status(io, args.seconds)
        elif args.action == "survey":
            survey(io, args.map, args.after, args.radius)
        elif args.action in ("run", "trial-run"):
            patrol(io, args.path, trial=args.action == "trial-run")
        else:
            mapping(io, args)
    finally:
        io.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
