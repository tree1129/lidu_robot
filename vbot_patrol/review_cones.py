"""Offline cone review for mapping photos. Does not send robot commands."""

import json
from pathlib import Path

import numpy as np
from tokenizers import Tokenizer

from field import save
from vision import MODELS, Detector, session, unit

PROMPTS = [
    "red and white striped traffic cones on a pedestrian walkway",
    "orange traffic cones blocking the path ahead",
]


def detector():
    net = Detector()
    tok = Tokenizer.from_file(str(MODELS / "tokenizer.json"))
    tok.enable_padding(pad_id=49407, pad_token="<|endoftext|>")
    tokens = tok.encode_batch(PROMPTS)
    inputs = {
        "input_ids": np.array([t.ids for t in tokens], dtype="int64"),
        "attention_mask": np.array([t.attention_mask for t in tokens], dtype="int64"),
    }
    txt = session("text")
    extra = txt.run(
        ["text_embeds"], {i.name: inputs[i.name] for i in txt.get_inputs()}
    )[0]
    idx = net.splits[3]
    net.text = np.concatenate([net.text[:idx], unit(extra), net.text[idx:]])
    net.splits[3:] += len(extra)
    return net


def review(folder):
    net = detector()
    results = []
    for photo in sorted(folder.glob("[A-Z]*.jpg")):
        obs = net.detect(photo.read_bytes())
        d = json.loads(photo.with_suffix(".json").read_text())
        hit = max(
            [h["score"] for h in obs if h["usable"] and h["category"] == "道路障碍"],
            default=0,
        )
        info = dict(photo=photo.name, stamp=d["stamp"], road_score=hit, hits=obs)
        if (
            photo.with_suffix(".xyzf32").is_file()
            and d.get("lidar_frame") == "base_link"
            and abs(d["stamp"] - d["scan_ts"]) <= 0.12
        ):
            pts = np.fromfile(photo.with_suffix(".xyzf32"), dtype="<f4").reshape(-1, 3)
            x, y, z = pts.T
            ahead = x[
                (abs(y) < 0.45) & (x > 0.35) & (x < 5.5) & (z > -0.14) & (z < 0.75)
            ]
            if len(ahead) >= 6:
                info.update(
                    forward_points=len(ahead),
                    nearest_forward_m=round(float(min(ahead)), 3),
                )
        results.append(info)
        print(photo.name, hit, info.get("nearest_forward_m"))
    return results


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    folder = parser.parse_args().folder
    samples = review(folder)
    save(
        folder / "cone_review.json",
        dict(source="offline-only", extra_prompts=PROMPTS, frames=samples),
    )
