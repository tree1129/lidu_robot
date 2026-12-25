"""Five-way CLIP with competing normal scenes. Scores are relative, not probabilities."""

from io import BytesIO
from pathlib import Path
from PIL import Image, ImageOps, ImageStat, ImageFilter
import numpy as np
import onnxruntime as rt
from patrol import KINDS

MODELS = Path(__file__).resolve().parent / "models"
GROUPS = [
    [
        "a public garbage bin overflowing with trash bags and litter",
        "rubbish sticking out of an open outdoor waste bin",
    ],
    [
        "one yellow sharing bicycle parked across a pedestrian passage at night",
        "a bicycle fallen over or blocking a walkway",
    ],
    [
        "a black trash bag dumped in a flower bed",
        "plastic bag and garbage hanging in bushes",
        "litter dumped on soil under a tree beside the sidewalk",
    ],
    [
        "three yellow and black road barricades across a sidewalk",
        "a yellow folding wet floor caution sign blocking a pedestrian walkway",
        "a barrier, cone or cardboard box obstructing the middle of the sidewalk",
    ],
    [
        "a red artificial flame symbol on a sign on the ground",
        "a simulated small fire with red and orange flames on the ground",
        "a burning pile of debris emitting smoke and flames",
    ],
    [
        "an empty covered hotel walkway at night",
        "blue round floor sticker",
        "clean sidewalk, bollards and lamp posts",
        "a row of colorful recycling bins with closed lids",
        "a clean garbage collection station with bins and a sign",
        "parked bikes in a bicycle rack",
        "normal grass, trees or bushes",
        "decorative fairy lights on a hedge",
        "a pole beside bare soil and a manhole",
        "a person walking or crouching at night",
        "a dark empty alley at night",
        "a red carpet and a tiled wall",
        "a red shop sign with warm lighting",
        "a normal indoor room with furniture",
    ],
]


def session(name, threads=2):
    opt = rt.SessionOptions()
    opt.intra_op_num_threads = threads
    opt.inter_op_num_threads = 1
    opt.add_session_config_entry("session.intra_op.allow_spinning", "0")
    return rt.InferenceSession(
        str(MODELS / (name + "_model_quantized.onnx")),
        opt,
        providers=["CPUExecutionProvider"],
    )


def unit(x):
    return x / np.maximum(1e-8, np.linalg.norm(x, axis=1, keepdims=True))


def prepare():
    from tokenizers import Tokenizer

    tok = Tokenizer.from_file(str(MODELS / "tokenizer.json"))
    tok.enable_padding(pad_id=49407, pad_token="<|endoftext|>")
    w = tok.encode_batch(sum(GROUPS, []))
    feeds = {
        "input_ids": np.array([a.ids for a in w], dtype="int64"),
        "attention_mask": np.array([a.attention_mask for a in w], dtype="int64"),
    }
    model = session("text")
    emb = model.run(
        ["text_embeds"], {k.name: feeds[k.name] for k in model.get_inputs()}
    )[0]
    np.save(MODELS / "labels.npy", unit(emb))


def windows(w, h):
    # Square strips cover horizontal cameras; a portrait clip also needs the ground.
    if w >= h:
        return list(dict.fromkeys((x, 0, x + h, h) for x in [0, (w - h) // 2, w - h]))
    return [(0, y, w, y + w) for y in [(h - w) // 2, h - w]]


class Detector:
    def __init__(self):
        self.net = session("vision")
        self.text = np.load(MODELS / "labels.npy")
        self.splits = np.cumsum(list(map(len, GROUPS)))[:-1]

    def detect(self, jpeg):
        with Image.open(BytesIO(jpeg)) as im:
            im = ImageOps.exif_transpose(im).convert("RGB")
        boxes = windows(*im.size)
        crops = [im.crop(b).resize((224, 224), Image.Resampling.BICUBIC) for b in boxes]
        x = np.stack(crops).astype("float32") / 255
        x -= np.array([0.48145466, 0.4578275, 0.40821073], dtype="float32")
        x /= np.array([0.26862954, 0.26130258, 0.27577711], dtype="float32")
        emb = unit(
            self.net.run(
                ["image_embeds"],
                {"pixel_values": np.ascontiguousarray(x.transpose(0, 3, 1, 2))},
            )[0]
        )
        logits = 100 * emb @ self.text.T
        grouped = np.stack(
            [a.max(axis=1) for a in np.split(logits, self.splits, axis=1)], axis=1
        )
        scores = np.exp(grouped - grouped.max(axis=1, keepdims=True))
        scores /= scores.sum(axis=1, keepdims=True)
        out = []
        for box, crop, row in zip(boxes, crops, scores):
            j = int(row.argmax())
            gray = crop.convert("L")
            detail = ImageStat.Stat(
                gray.filter(ImageFilter.FIND_EDGES).crop((3, 3, 221, 221))
            ).stddev[0]
            light = ImageStat.Stat(gray).mean[0]
            out.append(
                dict(
                    category=KINDS[j] if j < 5 else "正常环境",
                    score=round(float(row[j]), 4),
                    region=box,
                    size=im.size,
                    quality=round(detail, 2),
                    usable=detail > 7 and 10 < light < 245,
                )
            )
        return out


if __name__ == "__main__":
    prepare()
