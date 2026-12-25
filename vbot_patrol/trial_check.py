#!/usr/bin/env python3
"""Read-only field trial preflight. JPEG samples stay in memory."""

import argparse
import json
import math
import time
from pathlib import Path

from route import angle, located, xy
from trial_guard import TrialGuard
from trial_route import load_trial, validate_position

SERVICES = {
    "/function/following": "function_msgs/srv/ControlFollowing",
    "/get_jpeg_images": "camera_msgs/srv/GetJpegImages",
    "/set_speak": "function_msgs/srv/SetSpeak",
}


def graph(node):
    visible = dict(node.get_service_names_and_types())
    for name, kind in SERVICES.items():
        if visible.get(name) != [kind]:
            raise RuntimeError("缺少服务或类型不匹配 " + name)
    if not node.count_publishers("/voice/event"):
        raise RuntimeError("未发现播报回执发布者")
    for topic in ("/vel_cmd", "/joy"):
        if node.count_publishers(topic):
            raise RuntimeError("检测到其他控制发布者 " + topic)


def inspect_start(io, cfg, watch, blocked, result):
    s = io.status()
    tracked = located(s, cfg["map"]) and s["seq"] == cfg["odom_seq"]
    result.update(
        map=s["map"],
        seq=s["seq"],
        battery=s["battery"],
        state=[s[k] for k in ("mode", "loc", "odom", "map_status")],
        start_error_m=round(math.dist(xy(s), xy(cfg["start"])), 3) if tracked else None,
        yaw_error_deg=round(angle(s, cfg["start"]), 2) if tracked else None,
        position=[s["x"], s["y"], math.degrees(s["yaw"])] if tracked else None,
        speed=s["speed"],
        turn=s["turn"],
        stamp=s["stamp"],
    )
    watch.check(s)
    result["blocked"] = bool(blocked(io))
    validate_position(cfg, s, None)
    if result["blocked"]:
        raise RuntimeError("起点正前方存在近障")
    return s


def check(io, cfg, watch, blocked, model, result):
    io.wait_ready()
    watch.wait_ready()
    graph(io.node)
    result["service_discovery"] = True
    samples = []
    deadline = time.monotonic() + 5
    last = "有效停稳样本不足"
    while time.monotonic() < deadline:
        try:
            s = inspect_start(io, cfg, watch, blocked, result)
            if samples and not 0 <= s["stamp"] - samples[-1]["stamp"] <= 0.55:
                samples.clear()
            if samples and (
                math.dist(xy(s), xy(samples[0])) > 0.055
                or abs(math.remainder(s["yaw"] - samples[0]["yaw"], math.tau)) > 0.035
            ):
                samples.clear()
            if not samples or s["stamp"] > samples[-1]["stamp"]:
                samples.append(s)
            if len(samples) >= 6 and samples[-1]["stamp"] - samples[0]["stamp"] >= 0.5:
                break
        except RuntimeError as exc:
            samples.clear()
            last = str(exc)
        time.sleep(0.05)
    else:
        raise RuntimeError("起点检查未通过，" + last)
    result["stationary_samples"] = len(samples)
    frames = result["frames"] = []
    prev_ts = -math.inf
    for _ in range(3):
        inspect_start(io, cfg, watch, blocked, result)
        start = time.monotonic()
        scene = io.jpeg()
        if not math.isfinite(scene.ts) or scene.ts <= prev_ts:
            raise RuntimeError("相机帧时间戳无效")
        prev_ts = scene.ts
        begin = time.monotonic()
        hits = model.detect(scene.jpeg)
        end = time.monotonic()
        usable = sum(bool(h["usable"]) for h in hits)
        frames.append(
            {
                "jpeg_s": round(begin - start, 3),
                "inference_s": round(end - begin, 3),
                "total_s": round(end - start, 3),
                "usable_windows": usable,
                "size": scene.size,
            }
        )
        if not usable or end - start > 2:
            raise RuntimeError("无可用画面或视觉处理超过 2 秒")
        inspect_start(io, cfg, watch, blocked, result)
    graph(io.node)


def run(folder, result):
    cfg = load_trial(folder)
    result.update(
        expected_map=cfg["map"],
        expected_seq=cfg["odom_seq"],
        steps=len(cfg["steps"]),
        start_radius_m=cfg["start"]["radius"],
        start_reference=[cfg["start"][key] for key in ("x", "y", "yaw")],
    )
    from sensors import Inputs, blocked, rclpy
    from trial_vision import Detector

    model = Detector()
    result["model_loaded"] = True
    rclpy.init(args=[])
    try:
        io = Inputs()
        try:
            check(io, cfg, TrialGuard(io), blocked, model, result)
        finally:
            io.close()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    result = {
        "ok": False,
        "read_only": True,
        "scope": "静止起点采样，不验证实际制动、路线通行或导航坐标",
    }
    try:
        run(parser.parse_args(argv).folder, result)
        result["ok"] = True
    except Exception as exc:  # noqa: BLE001 - CLI includes errors from ROS and model libraries
        result["error"] = f"{type(exc).__name__} {exc}"
    try:
        print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    except ValueError:
        print('{"ok":false,"error":"存在非有限采样数值"}')
        return 1
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
