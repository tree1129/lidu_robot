"""Read a ROS trinary grid and create a local, metric survey worksheet."""

from pathlib import Path
import argparse, base64, json
from field import save, ROOT
from grids import import_map, read, preview, grid_png


def generate(spec, image, out, plan=None, clearance=None):
    meta = import_map(
        dict(
            yaml=spec.read_bytes(),
            image=base64.b64encode(image.read_bytes()),
            name=spec.stem,
        )
    )
    m, a = read(meta["id"])
    doc = dict(meta=m, png=grid_png(a), points=[], path=[])
    if plan:
        q = json.loads(plan.read_text())
        if "site" in q:
            q = q["site"]
        pts = q["steps"] if "steps" in q else [q["start"], *q["points"], q["finish"]]
        if not clearance:
            raise ValueError("需提供机身外接半径与安全余量之和（米）")
        result = preview(m, a, pts, q.get("zones", []), clearance)
        doc.update(result, points=pts)
    save(
        out,
        (ROOT / "reference.html")
        .read_text()
        .replace("MAP_PAYLOAD", json.dumps(doc).replace("<", r"\u003c"))
        .encode(),
    )
    print(out, "离线参考", doc.get("meters", "—"), "米")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    for key in ["yaml", "image", "output"]:
        ap.add_argument(key, type=Path)
    ap.add_argument("--plan", type=Path)
    ap.add_argument("--clearance", type=float)
    a = ap.parse_args()
    generate(a.yaml, a.image, a.output, a.plan, a.clearance)
