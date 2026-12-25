"""File replay, no device access. Sampled frames are real, no synthetic poses."""

import html, subprocess, sys, tempfile
from pathlib import Path
from vision import Detector
from field import save
from patrol import KINDS


def replay(video, out):
    out.mkdir(parents=True, exist_ok=True)
    d = Detector()
    hist = {}
    events = []
    rows = []
    active = {}
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(
            [
                "ffmpeg",
                "-loglevel",
                "error",
                "-i",
                str(video),
                "-vf",
                "fps=2",
                "-q:v",
                "2",
                "-start_number",
                "0",
                tmp + "/%06d.jpg",
            ],
            check=True,
        )
        for i, f in enumerate(sorted(Path(tmp).glob("*.jpg"))):
            t = i / 2 + 0.25
            jpeg = f.read_bytes()
            hits = d.detect(jpeg)
            rows.append(dict(t=t, windows=hits))
            for k in KINDS:
                valid = [
                    a
                    for a in hits
                    if a["category"] == k
                    and a["usable"]
                    and a["score"] >= (0.70 if k == KINDS[3] else 0.75)
                ]
                if not valid:
                    continue
                rank = max(a["score"] * min(a["quality"], 50) ** 0.6 for a in valid)
                best = max(a["score"] for a in valid)
                tr = hist.setdefault(k, [])
                if tr and t - tr[-1][0] > 2:
                    tr.clear()
                tr.append((t, best, rank))
                if len(tr) == 3:
                    name = "clip%02d.jpg" % (len(events) + 1)
                    active[k] = dict(
                        category=k,
                        first=tr[0][0],
                        confirmed=t,
                        photo=name,
                        score=0,
                        rank=0,
                    )
                    events.append(active[k])
                if len(tr) >= 3:
                    e = active[k]
                    e["score"] = max(v[1] for v in tr)
                    if rank > e["rank"]:
                        save(out / e["photo"], jpeg)
                        e.update(rank=rank, photo_time=t)
    for e in events:
        e.pop("rank")
    save(out / "frames.json", rows)
    save(out / "events.json", events)
    cards = "".join(
        f"""<article><img src="{e["photo"]}"><h3>{html.escape(e["category"])}</h3>
    <p>首次 {e["first"]:.2f} s · 确认 {e["confirmed"]:.2f} s · 最高相对分 {e["score"]:.2f}</p></article>"""
        for e in events
    )
    (out / "index.html").write_text(
        f"""<!doctype html><html lang="zh"><meta charset="utf-8">
    <meta name="viewport" content="width=device-width,initial-scale=1"><title>丽都 · 视频复核</title>
    <style>body{{font:16px/1.7 system-ui;background:#eef3f2;color:#163739;max-width:950px;margin:3em auto;padding:15px}}
    section{{display:flex;gap:22px;flex-wrap:wrap}}article{{padding:18px;background:white;border-radius:16px}}img{{max-height:440px;max-width:100%;border-radius:9px}}a{{color:#06736c}}</style>
    <h1>丽都巡检 · 视频复核</h1><p>共 {len(rows)} 帧，每秒 2 帧。道路障碍相对分 ≥ 0.70，其他 ≥ 0.75，同类连续候选间隔不超过 2 秒，累计 3 帧确认。时间为采样窗口中心估计。照片按清晰度与相对分择优，最高分可来自其他帧。</p>
    <section>{cards}</section><p>仅为这段录像的视觉候选。没有定位或播报，不计算比赛得分。请对照原片核查道具和漏检。</p>
    <a href="frames.json">逐帧相对分</a>　<a href="events.json">事件记录</a></html>""",
        encoding="utf8",
    )
    print(len(rows), events)


if __name__ == "__main__":
    replay(Path(sys.argv[1]), Path(sys.argv[2]))
