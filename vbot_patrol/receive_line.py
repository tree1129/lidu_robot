"""Receive only a single capture, into a new private file in a local project folder."""

import base64
import io
import json
import sys
from pathlib import Path

import numpy as np

from vbot_link import ROOT, open_link


def receive(target, anchor=None):
    src = (ROOT / "line_capture.py").read_bytes()
    if anchor is not None:
        if set(anchor) != {"x", "y", "yaw"} or not all(
            type(n) in (int, float) and np.isfinite(n) for n in anchor.values()
        ):
            raise ValueError("初值错误")
        src = (
            src.rsplit(b'if __name__ == "__main__":', 1)[0]
            + b"\nmain("
            + json.dumps(anchor, allow_nan=False).encode()
            + b")\n"
        )
    proc = open_link(base64.b64encode(src) + b"\n")
    proc.stdin.close()
    try:
        proc.stdin = None
        out, _ = proc.communicate(timeout=38)
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait(4)
    if proc.returncode:
        raise SystemExit("采样失败")
    items = [l for l in out.splitlines() if l.startswith(b"CLOUD ")]
    if len(items) != 1:
        raise SystemExit("缺少唯一的点云记录")
    raw = base64.b64decode(items[0][6:], validate=True)
    with np.load(io.BytesIO(raw), allow_pickle=False) as f:
        m = json.loads(str(f["meta"]))
        print(
            len(m),
            sum(q["points"] for q in m),
            m[0]["lidar_stamp"],
            m[-1]["lidar_stamp"],
        )
    with Path(target).open("xb") as f:
        f.write(raw)


if __name__ == "__main__":
    receive(sys.argv[1])
