"""Offline metric SE(2) registration. Output is a survey aid, never a motion file."""

import math, sys, json
from pathlib import Path
import numpy as np
from field import save


def pixel_to_xy(u, v, height, resolution, origin):
    a = origin[2]
    x, y = (u + 0.5) * resolution, (height - v - 0.5) * resolution
    return [
        origin[0] + x * math.cos(a) - y * math.sin(a),
        origin[1] + x * math.sin(a) + y * math.cos(a),
    ]


def fit(pairs):
    data = np.array(pairs, dtype=float)
    if (
        data.ndim != 3
        or data.shape[1:] != (2, 2)
        or len(data) < 4
        or not np.isfinite(data).all()
    ):
        raise ValueError("至少三对公共点及一对独立检验点")
    a, b = data[:-1].transpose(1, 0, 2)
    ac, bc = a - a.mean(0), b - b.mean(0)
    if np.linalg.svd(ac, compute_uv=False)[-1] < 0.5:
        raise ValueError("公共点近似共线，需增加横向基线")
    u, _, vt = np.linalg.svd(ac.T @ bc)
    rot = u @ vt
    if np.linalg.det(rot) < 0:
        raise ValueError("检测到镜像，请检查坐标轴")
    delta = b.mean(0) - a.mean(0) @ rot
    errors = np.linalg.norm(data[:, 0] @ rot + delta - data[:, 1], axis=1)
    if max(errors) > 0.25:
        raise ValueError("对齐或检验误差超过 0.25 m：" + str(errors))
    return rot, delta, errors


def align(doc):
    rot, delta, errors = fit(doc["pairs"])
    yaw = math.degrees(math.atan2(rot[0, 1], rot[0, 0]))
    steps = []
    for p in doc["points"]:
        x, y = np.array([p["x"], p["y"]]) @ rot + delta
        steps.append(
            dict(id=p["id"], x=x, y=y, yaw=math.remainder(p.get("yaw", 0) + yaw, 360))
        )
    return dict(
        source="reference-only",
        reference=steps,
        rotation_deg=yaw,
        translation=delta.tolist(),
        errors_m=errors.tolist(),
        holdout_m=float(errors[-1]),
    )


if __name__ == "__main__":
    save(Path(sys.argv[2]), align(json.loads(Path(sys.argv[1]).read_text())))
