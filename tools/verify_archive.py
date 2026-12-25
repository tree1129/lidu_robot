"""Check the published evidence and replay files without robot, network or ML dependencies."""
import csv
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIELD = ROOT / "field"


def require(ok, context):
    if not ok:
        raise ValueError(f"校验失败：{context}")


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify():
    phrases = {r["点位编号"]: r["固定播报文案"] for r in rows(FIELD / "manual-phrases.csv")}
    require(len(phrases) == 12, "手动播报按键")
    receipts = set()
    labeled = 0
    for period, total in (("morning", 9), ("afternoon", 25)):
        folder = FIELD / "photos" / period
        am = period == "morning"
        photos = rows(FIELD / f"{period}.csv")
        indexed = set()
        for r in photos:
            name = r["原图文件" if am else "照片文件"]
            require(Path(name).name == name and name.endswith(".jpg"), name)
            photo = folder / name
            indexed.add(name)
            require(digest(photo) == r["原图 SHA-256" if am else "SHA-256"], photo)
            if am:
                read(photo.with_suffix(".json"))
                voice = photo.with_suffix(".voice.json")
                require(voice.is_file() == bool(r["播放完成时间"]), voice)
                if voice.exists():
                    v = read(voice)
                    require(v["voice"] == "播放完成" and v["photo"] == name and
                            v["speech"] == r["操作员请求的机载语音"] and
                            v["point"]["id"] == r["实测点编号"], voice)
                    receipts.add(voice)
            elif r["操作标签"] != "手动拍照":
                require(phrases[r["点位编号"]] == r["对应固定文案（无逐张播放回执）"], name)
                labeled += 1
        require(len(photos) == len(indexed) == total and
                indexed == {p.name for p in folder.glob("*.jpg")}, period)
    require(len(receipts) == 4 and receipts == set((FIELD/"photos").rglob("*.voice.json")), "回执")
    require(labeled == 17, "带按键记录的照片")
    route = ROOT / "route"
    meta = read(route / "地图说明.json")
    require(digest(route / "grid.png") == meta["sha256"], "V2 栅格")
    steps = read(route / "47步参考路线.json")
    require(len(steps) == meta["route_steps"] == 47, "路线步数")
    stops = [s["id"] for s in steps if not s["id"].startswith("V-")]
    require(stops == "S R1 P1 P2 BIN1 BIKE P3 FIRE ROAD PASS P4 BIN2 GREEN P5 END".split(), "任务顺序")
    require(set(phrases) == set(stops) - {"S", "R1", "PASS"}, "播报点")
    require({p.stem for p in (ROOT/"rehearsal"/"voice").glob("*.mp3")} == set(stops), "演练音频")
    print("通过 · 34 张原图，4 份机载回执，12 条按键文案，V2 栅格，47 步路线，15 段演练音频")


if __name__ == "__main__":
    verify()
