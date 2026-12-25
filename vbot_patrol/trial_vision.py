#!/usr/bin/env python3
"""Separate CLIP prompt bank for an offline patrol trial. Original models stay intact."""

import argparse
from io import BytesIO
from pathlib import Path

import numpy as np
from PIL import Image, ImageOps

import vision

# Keep all existing prompts as competitors. Order matches patrol.KINDS, then normal.
EXTRA = (
    (
        "a row of recycling bins overflowing with piled up plastic bags and cardboard",
        "garbage bags and loose trash piled high on top of public trash cans",
        "a recycling station with overflowing rubbish piled above the rims of the bins",
    ),
    (
        "a yellow shared bicycle standing alone across a paved pedestrian walkway",
        "a yellow rental bike with a front basket parked on the sidewalk",
    ),
    (
        "a black bag with a blue label and white straps dumped outdoors",
        "a small black trash bag with paper and cardboard sticking out on brown grass",
        "a black garbage sack lying on the dirt with a sign attached",
        "a black plastic trash bag tied with white tape dumped on the grass",
        "a black sack of rubbish with cardboard and plastic on dead leaves",
        "a torn black garbage bag abandoned outdoors on dry weeds",
        "a black plastic garbage bag discarded on dry grass and leaves",
        "a tied black trash bag dumped on a patch of dirt next to a sidewalk",
        "a pile of black plastic garbage and packaging lying on grass in a flower bed",
    ),
    (
        "red and white striped traffic cones on a pedestrian walkway",
        "orange traffic cones blocking the path ahead",
    ),
    (
        "a small bright red simulated flame at the base of a pole",
        "a small artificial fire glowing red in a black container on the sidewalk",
        "red flames coming from a pile of rubbish on the pavement",
    ),
    (
        "colored recycling bins with black plastic bags tucked under closed lids",
        "black plastic bin liners inside an orderly row of large trash cans",
        "closed red, grey and blue municipal recycling bins under a roof",
        "a row of clean colorful recycling bins with black liners folded over the rims",
        "an empty covered walkway lined with white columns",
        "a clean lawn with dry brown grass and fallen leaves",
        "a red traffic light or a red lamp on a building",
        "a person riding a bicycle on the street",
    ),
)
LABELS = vision.MODELS / "trial_labels.npy"
LENGTHS = [len(g) + len(e) for g, e in zip(vision.GROUPS, EXTRA)]


def prepare():
    """Compute only the additional prompts. Tokenization is not needed on the robot."""
    from tokenizers import Tokenizer

    tok = Tokenizer.from_file(str(vision.MODELS / "tokenizer.json"))
    tok.enable_padding(pad_id=49407, pad_token="<|endoftext|>")
    model = vision.session("text")
    base = np.load(vision.MODELS / "labels.npy", allow_pickle=False)
    chunks = np.split(base, np.cumsum(list(map(len, vision.GROUPS)))[:-1])
    out = []
    for chunk, extra in zip(chunks, EXTRA):
        tokens = tok.encode_batch(list(extra))
        feeds = {
            "input_ids": np.array([a.ids for a in tokens], dtype="int64"),
            "attention_mask": np.array(
                [a.attention_mask for a in tokens], dtype="int64"
            ),
        }
        emb = model.run(
            ["text_embeds"], {k.name: feeds[k.name] for k in model.get_inputs()}
        )[0]
        out.extend((chunk, vision.unit(emb)))
    array = np.concatenate(out)
    validate(array)
    np.save(LABELS, array, allow_pickle=False)


def validate(arr):
    if (
        len(EXTRA) != len(vision.GROUPS)
        or arr.shape != (sum(LENGTHS), 512)
        or not np.allclose(np.linalg.norm(arr, axis=1), 1, atol=1e-4)
    ):
        raise ValueError("试跑分类向量的类别、长度或归一化不正确")


def sums(arr, r):
    z = np.pad(arr, ((r + 1, r), (r + 1, r))).cumsum(0).cumsum(1)
    n = 2 * r + 1
    return z[n:, n:] - z[:-n, n:] - z[n:, :-n] + z[:-n, :-n]


def rois(image):
    w, h = image.size
    if min(w, h) < 180 or max(w, h) > 4 * min(w, h):
        return
    scale = min(w, h) / 180
    a = np.array(
        image.resize((round(w / scale), round(h / scale)), Image.Resampling.BICUBIC),
        dtype=np.int16,
    )
    r, g, b = a.transpose(2, 0, 1)
    red = (r > 225) & (g < 108) & (b < 85)
    count = sums(red, 5)
    y, x = np.unravel_index(np.argmax(count), count.shape)
    if count[y, x] >= 8:
        yield "red", round(x * scale), round(y * scale)
    dark = (r < 35) & (g < 35) & (b < 45)
    near = sums(dark, 6) / 169.0
    outer = sums(dark, 12) / 625.0
    contrast = near - outer
    hh, ww = dark.shape
    yy, xx = np.indices(dark.shape)
    contrast *= np.exp(-((yy / hh - 0.5) ** 2 + (xx / ww - 0.5) ** 2) * 12)
    y, x = np.unravel_index(np.argmax(contrast), contrast.shape)
    if contrast[y, x] > 0.13:
        yield "dark", round(x * scale), round(y * scale)


def proposal(image):
    """At most one compact saturated or dark region. Geometry proposes, CLIP verifies."""
    candidate = next(rois(image), None)
    if not candidate:
        return
    kind, x, y = candidate
    w, h = image.size
    side = round(min(w, h) * (4 / 9 if kind == "red" else 1 / 3))
    x0 = min(max(0, x - side // 2), w - side)
    y0 = min(max(0, y - side // 2), h - side)
    return kind, (x0, y0, x0 + side, y0 + side)


class Detector(vision.Detector):
    def __init__(self):
        self.text = np.load(LABELS, allow_pickle=False)
        validate(self.text)
        self.splits = np.cumsum(LENGTHS)[:-1]
        self.net = vision.session("vision")

    def detect(self, jpeg):
        hits = super().detect(jpeg)
        with Image.open(BytesIO(jpeg)) as im:
            rgb = ImageOps.exif_transpose(im).convert("RGB")
        candidate = proposal(rgb)
        if not candidate:
            return hits
        kind, region = candidate
        buf = BytesIO()
        rgb.crop(region).save(buf, format="BMP")
        extra = super().detect(buf.getvalue())[0]
        expected = vision.KINDS[4 if kind == "red" else 2]
        if extra["category"] == expected and extra["usable"]:
            hits.append(dict(extra, size=rgb.size, region=region))
        return hits


def review(folder):
    net = Detector()
    for p in sorted(folder.iterdir()):
        if p.name.startswith(".") or p.suffix.lower() not in (".jpg", ".jpeg", ".png"):
            continue
        result = net.detect(p.read_bytes())
        print(
            p.name,
            [(a["category"], a["score"], a["usable"]) for a in result],
            flush=True,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prepare", action="store_true")
    parser.add_argument("--review", type=Path)
    args = parser.parse_args()
    if args.prepare:
        prepare()
    if args.review:
        review(args.review)
