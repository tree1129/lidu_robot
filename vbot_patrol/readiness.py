"""只读核验丽都采点文件和已保存的 Vbot 状态，不连接设备。"""

import argparse
import json
from pathlib import Path

from field import number
from route import guard, load, located


def survey(path):
    # 额外读取用途标记以解释拒绝原因。路线校验仍由实机加载器完成。
    doc = json.loads(path.read_text())
    if not isinstance(doc, dict):
        raise ValueError("需要完整采点文件，不能使用未完成的点位列表")
    if doc.get("map") == "LIDO_SIM_ONLY":
        raise ValueError(
            "黄色路段模拟图没有与本机 SLAM 地图配准。P3 暂定，路宽、绕障侧与终点停车余量未实测。"
            "请使用 Vbot 在同一张实测地图上采集的完整路线。"
        )
    if doc.get("simulation") or doc.get("source") == "simulation-only":
        raise ValueError("模拟坐标仅供演练，需在 Vbot 实测地图中采点")
    if doc.get("source") == "reference-only":
        raise ValueError("旧地图的对齐结果只能辅助采点，仍需 Vbot 实地复核和采点")
    return load(path)


def snapshot(path):
    """Accept status.json, watch's poses.json, check's JSON lines or one raw state."""
    text = path.read_text()
    try:
        data = json.loads(text)
    except json.JSONDecodeError:
        data = [json.loads(line) for line in text.splitlines() if line.strip()]
    if isinstance(data, list):
        if not data:
            raise ValueError("状态记录为空")
        data = data[-1]
    if not isinstance(data, dict):
        raise ValueError("需要设备状态对象")
    if "telemetry" in data:
        data = data["telemetry"]
    elif isinstance(data.get("state"), dict):
        data = data["state"]
    if not isinstance(data, dict) or not isinstance(data.get("map"), str):
        raise ValueError("未记录设备地图名 map")
    for key in (
        "stamp",
        "speed",
        "turn",
        "x",
        "y",
        "yaw",
        "battery",
        "lidar",
        "mode",
        "loc",
        "odom",
        "map_status",
    ):
        number(data[key])
    for key in ("charging", "fault", "blocked"):
        if key == "blocked" and key not in data:
            continue
        if not isinstance(data[key], bool):
            raise ValueError(f"{key} 应为布尔值")
    return data


def inspect_state(s, cfg):
    if s["version"] != "V1.6.0-17":
        raise ValueError("状态中的固件版本与项目要求 V1.6.0-17 不一致")
    if not located(s, s["map"]):
        raise ValueError(
            "定位未就绪，需加载实测地图并确认 mode/loc/odom/map_status 为 3/3/2/4"
        )
    if s.get("blocked"):
        raise ValueError("记录时起点前方净空不足")
    if cfg:
        if s["map"] != cfg["map"]:
            raise ValueError("设备地图与采点地图名称不同")
        guard(s, cfg, start=True)


def reason(exc):
    if isinstance(exc, KeyError):
        return f"缺少字段 {exc}"
    if isinstance(exc, json.JSONDecodeError):
        return f"JSON 格式错误，行 {exc.lineno}，列 {exc.colno}"
    if isinstance(exc, (TypeError, IndexError, AttributeError, OverflowError)):
        return "数据结构或数值范围错误"
    return str(exc)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("route", type=Path, help="巡检路线 JSON")
    parser.add_argument("--status", type=Path, help="已保存的设备状态，取末条记录")
    args = parser.parse_args(argv)
    invalid = (
        OSError,
        ValueError,
        RuntimeError,
        KeyError,
        IndexError,
        TypeError,
        OverflowError,
        AttributeError,
    )
    cfg = None
    errors = []
    try:
        cfg = survey(args.route)
        print(f"路线格式通过，地图 {cfg['map']}，共 {len(cfg['steps'])} 个点位")
    except invalid as exc:
        errors.append(f"路线不可用，{reason(exc)}")
    if args.status:
        try:
            s = snapshot(args.status)
            print(
                f"末条状态，地图 {s['map'] or '未加载'}，时间戳 {s['stamp']}，"
                f"模式/定位/里程计/地图状态 {s['mode']}/{s['loc']}/{s['odom']}/{s['map_status']}"
            )
            if s["charging"]:
                errors.append("设备正在充电或充电线已连接")
            inspect_state(s, cfg)
            if "blocked" not in s:
                print("该记录没有起点前方净空检查结果")
        except invalid as exc:
            errors.append(f"状态未通过，{reason(exc)}")
    else:
        print("未提供设备状态，无法核对定位、地图名和起点姿态")
    for message in errors:
        print("阻塞项 ·", message)
    if errors:
        print("不可据此执行真机巡检")
        return 1
    if args.status:
        print("仅文件与采样时刻的起点检查通过")
    print(
        "离线检查无法验证当前传感器、定位稳定性、通行安全和机载扬声器。仍须现场验收。"
    )
    return 0 if args.status else 2


if __name__ == "__main__":
    raise SystemExit(main())
