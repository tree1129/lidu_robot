"""2D diagnostic fit of stationary base_link LiDAR returns to a saved V2 PNG.
No ROS imports, motion, navigation pose injection or changes to saved maps.
"""

import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, maximum_filter
from scipy.optimize import minimize
from scipy.signal import fftconvolve
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
NAME = "Lidu_V2_20261225_0911_4b7412"
DATA = ROOT / "surveys" / (NAME + "_alignment")
MAP = ROOT / "maps" / NAME
RES = 0.05


def grid_cloud(kind="grid"):
    meta = json.loads((MAP / (kind + ".json")).read_text())
    if kind == "grid" and meta["s"]["map"] != NAME:
        raise ValueError("错误的地图名称")
    info = dict(s.split("=") for s in meta["grid_meta"].split(";")[1:])
    if float(info["resolution"]) != RES:
        raise ValueError("分辨率不一致")
    with Image.open(MAP / (kind + ".png")) as im:
        a = np.asarray(im)
    if a.ndim != 2 or set(np.unique(a)) != {0, 205}:
        raise ValueError("无法确认栅格编码")
    row, col = np.nonzero(a == 0)
    # Orientation for this particular dataset only. Plot x to the right, y up.
    return np.column_stack(
        (
            -float(info["x_min"]) - (col + 0.5) * RES,
            -float(info["y_min"]) - (len(a) - 0.5 - row) * RES,
        )
    )


def cloud(tag, low=0.06, high=1.23, rmax=11.5, *, folder=DATA):
    with np.load(folder / ("line_" + tag + ".npz"), allow_pickle=False) as f:
        meta = json.loads(str(f["meta"]))
        if str(f["frame"]) != "base_link" or len(meta) < 12:
            raise ValueError("帧数或变换错误")
        cells = []
        for i, r in enumerate(meta):
            s = r["state"]
            if (
                (s["map"], s["seq"], s["mode"], s["map_status"], s["odom"])
                != (NAME, 4, 3, 4, 2)
                or s["speed"] > 0.08
                or abs(s["turn"]) > 0.08
            ):
                raise ValueError("采样机位异常")
            if i and meta[i - 1]["lidar_stamp"] >= r["lidar_stamp"]:
                raise ValueError("采样时间异常")
            p = f["f%02d" % i]
            d = np.linalg.norm(p[:, :2], axis=1)
            q = p[(p[:, 2] >= low) & (p[:, 2] <= high) & (d > 0.8) & (d < rmax), :2]
            cells.append(np.unique(np.rint(q / 0.075).astype(int), axis=0))
        xy, count = np.unique(np.concatenate(cells), axis=0, return_counts=True)
        return xy[count >= max(3, len(meta) // 5)] * 0.075, meta


def move(xy, v):
    th = np.deg2rad(v[2])
    c, s = np.cos(th), np.sin(th)
    return xy @ np.array(((c, s), (-s, c))) + v[:2]


def metrics(tree, p, v):
    d = tree.query(move(p, v))[0]
    return np.round(
        [
            np.median(d),
            np.mean(d < 0.1),
            np.mean(d < 0.2),
            np.mean(d < 0.35),
            np.mean(np.exp(-0.5 * (d / 0.12) ** 2)),
        ],
        4,
    )


def solve(points, reference, seed, radius=2.0, turn=15.0, step=1.5):
    base = np.asarray(seed, float)
    t = cKDTree(reference)
    size = int(np.ceil(np.max(np.linalg.norm(points, axis=1)) / RES)) + 4
    rad = int(round(radius / RES))
    half = size + rad
    grid = np.zeros((2 * half + 1, 2 * half + 1), np.uint8)
    ip = np.rint((reference - base[:2]) / RES).astype(int)
    ip = ip[(abs(ip) <= half).all(1)] + half
    grid[ip[:, 1], ip[:, 0]] = 1
    dist = distance_transform_edt(1 - grid) * RES
    signal = np.exp(-0.5 * (dist / 0.13) ** 2).astype(np.float32)
    stack = []
    angles = base[2] + np.arange(-turn, turn + 0.001, step)
    for theta in angles:
        mask = np.zeros((2 * size + 1, 2 * size + 1), np.float32)
        px = np.rint(move(points, [0, 0, theta]) / RES).astype(int) + size
        np.add.at(mask, (px[:, 1], px[:, 0]), 1 / len(points))
        stack.append(fftconvolve(signal, mask[::-1, ::-1], mode="valid"))
    surface = np.array(stack)
    ii = np.argwhere(surface == maximum_filter(surface, size=(5, 9, 9)))
    order = ii[np.argsort(surface[tuple(ii.T)])[::-1]]

    def cost(v):
        d = t.query(move(points, v))[0]
        return -np.mean(np.exp(-0.5 * (d / 0.12) ** 2))

    peaks = []
    for a, j, i in order:
        v = np.array([base[0] + (i - rad) * RES, base[1] + (j - rad) * RES, angles[a]])
        if any(
            np.linalg.norm(old[:2] - v[:2]) < 0.45 and abs(old[2] - v[2]) < 6
            for _, old in peaks
        ):
            continue
        simplex = np.vstack((v, v + np.diag([0.047, 0.047, 0.45])))
        result = minimize(
            cost,
            v,
            method="Nelder-Mead",
            bounds=[
                (base[0] - radius, base[0] + radius),
                (base[1] - radius, base[1] + radius),
                (base[2] - turn, base[2] + turn),
            ],
            options=dict(
                maxiter=65, xatol=0.001, fatol=0.00001, initial_simplex=simplex
            ),
        )
        peaks.append((-result.fun, result.x))
        if len(peaks) == 4:
            break
    return sorted(peaks, key=lambda x: -x[0])


if __name__ == "__main__":
    import time

    grid = grid_cloud()
    for tag in ["A", "B"]:
        p, m = cloud(tag)
        seed = [1.02, -0.127, 2.21]
        t = time.time()
        print(tag, len(p), metrics(cKDTree(grid), p, seed))
        for s, v in solve(p, grid, seed):
            print(round(s, 4), np.round(v, 4), metrics(cKDTree(grid), p, v))
        print("s", time.time() - t)
