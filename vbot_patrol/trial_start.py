"""Launch geometry for the recorded Lidu V2 five-checkpoint outbound route."""

import hashlib
import json
import math
from pathlib import Path

START_RADIUS_M = 0.50
SEGMENT_LIMIT_M = 0.40
MAP_NAME = "Lidu_V2_20261225_0911_4b7412"
REVIEW_SHA256 = "ce79355f2840b06455fd288e3e725b36cc8ee7b71a4617341c1e7cc6c73d5fc2"
PREFERENCE_SHA256 = "bf685a07d95eeccc3715b6131ffe0772e1be58cbf7581a839e550f92473df906"
PREFERENCE = Path(__file__).resolve().parent / "surveys" / (MAP_NAME + "_alignment") / "preferred_start.json"
MANUAL = PREFERENCE.with_name("manual_start_1052.json")
MANUAL_SHA256 = "90d0aa3b780a4bc3c1fcb9e3c21efe42d15b13fbc4f5fe8605e9c250e78d28af"


# Keep the immutable field selection separate from later web preview choices.
SITE = PREFERENCE.with_name("cloud_choice_20261225_112700_689023.json")
SITE_SHA256 = "f37090fb8df35ffd6e19fdfef905539ae22d646753196c4067ac3bd065b1b69f"


def preferred_position(original):
    """A reference for comparing a live tracked pose, never an input to SLAM."""
    raw = PREFERENCE.read_bytes()
    if hashlib.sha256(raw).hexdigest() != PREFERENCE_SHA256:
        raise ValueError("默认起点参考记录已改变，请重新核实")
    record = json.loads(raw)
    if (record["map"] != MAP_NAME or record["seq"] != 4 or record["keyframes"] != 125
        or record["source"] != "stationary-lidar" or record["navigation"] is not False
        or record["consistent"] is not True or record["hashes"]["trial_review.json"] != REVIEW_SHA256
        or record["original"] != [original[k] for k in ("x", "y", "yaw")]):
        raise ValueError("默认起点与本轮地图或轨迹不符")
    # Keep the measured fit and the user-selected marker as distinct observations.
    raw = MANUAL.read_bytes()
    if hashlib.sha256(raw).hexdigest() != MANUAL_SHA256:
        raise ValueError("手动起点标记已改变，请重新核实")
    selected = json.loads(raw)
    if (selected["map"] != MAP_NAME or selected["seq"] != record["seq"]
        or selected["snapshot"] != record["snapshot"]
        or selected["lidar_sha256"] != PREFERENCE_SHA256
        or selected["route_sha256"] != REVIEW_SHA256
        or selected["saved_lidar_fit"] != record["fit"]
        or selected["reference_only"] is not True
        or selected["navigation"] is not False):
        raise ValueError("手动标记与第二张图或实测轨迹不符")
    point = selected["marker"]
    if (math.dist(point[:2], record["fit"][:2]) > 0.05
        or abs(math.remainder(point[2] - record["fit"][2], 360)) > 1):
        raise ValueError("手动标记偏离本次实测参考")
    raw = SITE.read_bytes()
    if hashlib.sha256(raw).hexdigest() != SITE_SHA256:
        raise ValueError("现场起点记录已改变")
    site = json.loads(raw)
    scan = SITE.with_suffix(".npz")
    if (site["map"] != MAP_NAME or site["seq"] != record["seq"]
            or site["manual_sha256"] != MANUAL_SHA256 or site["deployed_start"] != point
            or site["source"] != "lidar" or site["reference_only"] is not True
            or site["navigation"] is not False or site["scan_file"] != scan.name
            or hashlib.sha256(scan.read_bytes()).hexdigest() != site["scan_sha256"]):
        raise ValueError("现场起点与点云、地图或原始记录不一致")
    marker = site["marker"]
    if (math.dist(marker[:2], site["pose"][:2]) > 0.05
            or abs(math.remainder(marker[2] - site["pose"][2], 360)) > 1):
        raise ValueError("现场起点与所选雷达帧不符")
    return marker
