"""Render an offline, true-to-crop diagram and an interactive field reference."""

import json, base64, random
from html import escape
from build import (
    HERE,
    samples,
    nodes,
    base,
    course,
    normal,
    yaw,
    checks,
    runner,
    obstacles,
    interp,
    raw,
    lengths,
    chain,
)
import numpy as np


def src(name):
    p = HERE / name
    return (
        "data:image/"
        + ("jpeg" if p.suffix == ".jpg" else "png")
        + ";base64,"
        + base64.b64encode(p.read_bytes()).decode()
    )


def pos(p):
    return (round(362 + p[0] * 8.5, 2), round(714 - p[1] * 8.5, 2))


def pt(s):
    return pos(course(s))


def ref(s):
    loc = interp(s, np.array(raw))
    return [round(70 + loc[0] * 1.42, 2), round(2 + loc[1] * 1.42, 2)]


def points(seq):
    return " ".join(f"{a:.1f},{b:.1f}" for a, b in seq)


def line(path, col, w, dash="", extra=""):
    return f'<polyline points="{points(path)}" fill="none" stroke="{col}" stroke-width="{w}" stroke-linejoin="round" stroke-linecap="round" stroke-dasharray="{dash or "none"}" {extra}/>'


def text(x, y, label, sz=16, weight=500, fill="#163d40", align="start", extra=""):
    return f'<text x="{x}" y="{y}" font-size="{sz}" font-weight="{weight}" fill="{fill}" text-anchor="{align}" {extra}>{escape(str(label))}</text>'


def circ(x, y, r, col, edge="none", w=1, extra=""):
    return f'<circle cx="{x}" cy="{y}" r="{r}" fill="{col}" stroke="{edge}" stroke-width="{w}" {extra}/>'


def rect(x, y, w, h, col, r=0, edge="none", extra=""):
    return f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{col}" rx="{r}" stroke="{edge}" {extra}/>'


def group(seq, attrs=""):
    return "<g " + attrs + ">" + "".join(seq) + "</g>"


def arrow(x, y, a, c="#fff", scale=1):
    return f'<path transform="translate({x} {y}) rotate({-a}) scale({scale})" fill="{c}" d="M-6-6 L6 0 -6 6 -3 0Z"/>'


navy = "#123b40"
green = "#006e62"
orange = "#c35319"
blue = "#2259a5"
muted = "#597574"
purp = "#845197"
street = [pos(base(s)) for s in np.arange(0, 120.05, 0.2)]
street_path = [pt(s) for s in np.arange(0, 120.05, 0.2)]
defs = """<defs><pattern id="hatch" patternUnits="userSpaceOnUse" width="9" height="9"><rect width="9" height="9" fill="#eaece6"/><path d="M0 9L9 0" stroke="#e0e4dc" stroke-width="1"/></pattern>
<pattern id="paper" width="42.5" height="42.5" patternUnits="userSpaceOnUse" x="22" y="34"><path d="M0 0H42.5V42.5" stroke="#e2ebe4" stroke-width="1" fill="none"/></pattern>
<pattern id="bar" patternUnits="userSpaceOnUse" width="6" height="6" patternTransform="rotate(28)"><rect width="6" height="6" fill="#ffca57"/><path d="M2 0V6" stroke="#573d26" stroke-width="2.5"/></pattern></defs>"""
earth = [rect(0, 0, 600, 800, "#f7f9f4"), rect(0, 0, 600, 800, "url(#paper)")]
earth += [
    """<g fill="url(#hatch)" stroke="#d6ded5" stroke-width="1.6">
<path d="M252 165H480V194H574V425H535V467H386V514H279V472H249V338H269V299H252Z"/>
<path d="M610 540L367 568L350 575L346 638L375 657L610 627Z"/>
<path d="M276 800L276 762H391V771H467V757H551V800Z"/>
<path d="M265 -2V14H311V0H350V14H440V-3"/>
</g>"""
]
# Diagrammatic vegetation, only along the course; no external paths.
rng = random.Random(19)
for sa, sb, side in [
    (1, 15, 1),
    (1, 17, -1),
    (20, 46, 1),
    (23, 40, -1),
    (47, 54, 1),
    (62, 69, 1),
    (66, 76, -1),
    (80, 92, 1),
    (93, 104, 1),
    (103, 115, -1),
    (107, 118, 1),
]:
    off = side * 4.0
    earth.append(
        line(
            [pos(base(t) + normal(t) * off) for t in np.linspace(sa, sb, 30)],
            "#d9eada",
            18,
        )
    )
    for s in np.arange(sa + 0.4, sb, 0.95):
        x, y = pos(base(s) + normal(s) * (off + rng.uniform(-0.55, 0.55)))
        r = rng.uniform(4, 8)
        earth.extend(
            [
                circ(
                    x,
                    y,
                    r,
                    rng.choice(["#bcdabd", "#d3e6c9", "#c6dfc3", "#c1dabb"]),
                    "#aecfb7",
                    0.7,
                ),
                circ(x - 1.5, y - 1.5, r * 0.53, "#deebd0"),
            ]
        )
earth.extend(
    [
        line(street, "#c6ccb8", 46),
        line(street, "#fffdf6", 43),
        line(street, "#f8e8b4", 35),
        line(street, "#ffefc9", 30),
    ]
)
for o in obstacles:
    x, y = pos((o["x"], o["y"]))
    if o["kind"] == "假设柱脚":
        earth.append(rect(x - 2, y - 2, 4, 4, "#b1a382", 1))
    if o["kind"] == "模拟路障":
        earth.append(rect(x - 2.2, y - 6, 4.4, 12, "url(#bar)", 0.6, "#845825"))
earth += [
    line([pos(base(s)) for s in np.arange(77.8, 85.15, 0.3)], "#baa47c", 1.7, "3 5")
]
# cartographic inset
earth += [
    rect(363, 245, 214, 238, "#ffffff", 15, "#d9e3dc"),
    text(381, 275, "四段参考里程", 17, 700),
    text(381, 296, "按图中标注比例分配", 13, 450, muted),
]
for j, (d, l) in enumerate(
    zip(["起点 → 坡底", "坡底 → 桶站 ①", "桶站 ① → 右弯", "右弯 → 终点"], lengths)
):
    y = 329 + j * 34
    earth += [
        text(381, y, d, 14, 530),
        text(557, y, f"{l:.1f} m", 15, 690, green, "end"),
        line([(381, y + 10), (557, y + 10)], "#e2ebe5", 1),
    ]
earth += [
    text(381, 466, "中心线", 14, 520, muted),
    text(557, 466, "120 m", 18, 700, navy, "end"),
]
earth += [
    text(384, 557, "图示方向", 14, 600, muted),
    text(384, 580, "两次右转", 21, 720, navy),
    text(384, 605, "先向左，再向上，最后向右", 14, 510, muted),
]
earth += [
    line([(22, 768), (107, 768)], navy, 2),
    line([(22, 764), (22, 772)], navy, 2),
    line([(64.5, 764), (64.5, 772)], navy, 1.8),
    line([(107, 764), (107, 772)], navy, 2),
    text(22, 790, "0", 13, 520, muted),
    text(64.5, 790, "5", 13, 520, muted, "middle"),
    text(107, 790, "10 m", 13, 520, muted, "end"),
]
earth += [text(573, 782, "模拟比例尺  ·  图上方不代表正北", 13, 480, muted, "end")]
# Markers are aligned to the simulated path. Labels deliberately stay on the side observed.
labels = {
    "S": (402, 720, "起点", "start"),
    "END": (487, 96, "终点", "start"),
    "R1": (206, 771, "坡底右转", "start"),
    "R2": (127, 71, "右转入巷", "end"),
    "P1": (142, 624, "P1", "end"),
    "P2": (142, 505, "P2", "end"),
    "P3": (140, 331, "P3 暂定", "end"),
    "P4": (139, 152, "P4", "end"),
    "P5": (409, 37, "P5", "middle"),
    "BIN1": (251, 470, "垃圾桶 ①", "start"),
    "BIN2": (247, 36, "垃圾桶 ②", "middle"),
    "BIKE": (140, 386, "自行车", "end"),
    "FIRE": (246, 279, "模拟火情", "start"),
    "ROAD": (244, 222, "道路障碍", "start"),
    "PASS": (122, 191, "绕行", "end"),
    "GREEN": (354, 149, "绿化异物", "middle"),
}


def marker(p, x, y, annotate=True):
    k = p["id"]
    kind = p["type"]
    cl = (
        purp
        if k == "P3"
        else dict(check=blue, look=orange, terminal=navy, via=green)[kind]
    )
    el = []
    if annotate:
        tx, ty, label, align = labels[k]
        ax = tx + 9 if align == "end" else tx - 9 if align == "start" else tx
        ay = ty - 6 if align != "middle" else ty + 9 if ty < y else ty - 19
        if k == "R1":
            ax = 197
            ay = 755
        el += [
            line(
                [(x, y), (ax, ay)], cl, 1.7, "4 3" if k == "P3" else "", 'opacity=".72"'
            )
        ]
        sz = 20 if kind in ["terminal", "check"] else 17 if kind == "via" else 18
        el.append(
            text(
                tx,
                ty,
                label,
                sz,
                700,
                cl,
                align,
                'stroke="#f7f9f4" stroke-width="5" stroke-linejoin="round" paint-order="stroke"',
            )
        )
    el += [circ(x, y, 20, "transparent")]
    if kind == "check":
        el += [
            circ(
                x,
                y,
                12.5,
                "white",
                cl,
                2.6,
                'stroke-dasharray="4 3"' if k == "P3" else "",
            ),
            circ(x, y, 6.5, cl),
        ]
    elif kind == "look":
        el += [
            rect(
                x - 9,
                y - 9,
                18,
                18,
                cl,
                3,
                "white",
                f'stroke-width="2.1" transform="rotate(45 {x} {y})"',
            ),
            circ(x, y, 3.1, "#fff"),
        ]
    elif kind == "via":
        el += [circ(x, y, 6, "white", cl, 2.4)]
    else:
        el += [rect(x - 13, y - 13, 26, 26, cl, 6, "white", 'stroke-width="2.3"')]
        if k == "S":
            el.append(arrow(x, y, 180, "white", 1.17))
        else:
            for i in range(3):
                for j in range(3):
                    if (i + j) % 2 == 0:
                        el.append(rect(x - 7.5 + 5 * i, y - 7.5 + 5 * j, 5, 5, "#fff"))
    return group(
        el,
        f'class="station" data-key="{k}" role="button" tabindex="0" aria-label="{k} {p["name"]}"',
    )


def way(pts):
    a = [line(pts, "#fffef8", 9), line(pts, green, 6)]
    for s in [7.7, 25.5, 37.5, 53.6, 61.5, 68, 74.4, 88.5, 101, 112.3]:
        a.append(arrow(*pt(s), yaw(s), green, 1.29))
        a.append(arrow(*pt(s), yaw(s), "white", 0.73))
    return "".join(a)


def posts(annotate=True):
    return "".join(marker(p, *pt(p["s"]), annotate) for p in nodes)


route = way(street_path)
top = posts()
basepic = "".join(earth)
style = 'font-family="-apple-system, PingFang SC, Arial, sans-serif"'


def doc(body, w, h):
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" {style}>'
        + body
        + "</svg>"
    )


cover = [
    defs,
    rect(0, 0, 648, 1016, "#fff"),
    text(
        26,
        36,
        "LIDO   /   VBOT                                      离线模拟",
        14,
        650,
        green,
    ),
    text(24, 78, "丽都巡检路线", 31, 760),
    text(624, 77, "后侧长廊 · 步行街", 17, 540, muted, "end"),
    group([basepic, route, top], 'transform="translate(24 102)"'),
    circ(36, 935, 7, "white", blue, 3),
    text(52, 941, "签到点", 16, 600),
    rect(145, 928, 14, 14, orange, 2, "none", 'transform="rotate(45 152 935)"'),
    text(170, 941, "观察位", 16, 600),
    circ(272, 935, 7, "white", purp, 2.5, 'stroke-dasharray="3 2"'),
    text(288, 941, "P3 待确认", 16, 600),
    line([(418, 935), (446, 935)], green, 5),
    text(459, 941, "模拟行进方向", 16, 600),
    text(
        24,
        971,
        "按截图黄色区域描绘，视频用于推定顺序和朝向。点位、路宽与绕行侧均未实测。",
        15,
        500,
        muted,
    ),
    text(24, 994, "仅用于离线演练，不可用于真机定位或导航。", 15, 600, orange),
]
(HERE / "route.svg").write_text(doc("".join(cover), 648, 1016))
# Two diagnostic layers. The reference follows the undetoured centre line.
gp = (
    rect(0, 0, 600, 800, "#f3f5ef")
    + f'<image x="141" y="25.5" width="382.5" height="739.5" preserveAspectRatio="none" href="{src("grid.png")}" style="image-rendering:pixelated"/>'
)
refimg = (
    f'<image x="70" y="2" width="471.44" height="792.36" href="{src("source.png")}"/>'
)
rr = [ref(s) for s in np.arange(0, 120.05, 0.3)]
refimg += line(rr, "white", 6) + line(rr, green, 3.8, "6 4")
refimg += "".join(marker(p, *ref(p["s"]), False) for p in nodes)
grid = gp + route + top
svg = doc(
    defs
    + group([basepic, route, top], 'id="drawing"')
    + group([grid], 'id="raster" style="display:none"')
    + group([refimg], 'id="original" style="display:none"')
    + """<g id="pointer" pointer-events="none"><circle id="ring" r="19" stroke="#099776" stroke-width="2.5" fill="#16bfa7" fill-opacity=".14"/>
<g id="dog"><path d="M8 -2 L32 -14 A35 35 0 0 1 32 14 L8 2Z" fill="#08bfa8" opacity=".29"/>
<g stroke="#fff" stroke-width="1.3" fill="#0e333a"><rect x="-11" y="-6" width="20" height="12" rx="4"/>
<rect x="6" y="-5" width="8" height="10" rx="3"/><path d="M-10-6h6v-4h-6z M-10 6h6v4h-6z M2-6h6v-4H2z M2 6h6v4H2z"/></g><circle r="2.7" fill="#3de0b3"/></g></g>""",
    600,
    800,
)


def emit():
    data = dict(
        nodes=nodes,
        route=[
            [round(s, 3), round(c, 4), *pt(s), *ref(s)] for s, c in zip(samples, chain)
        ],
        photos={
            p["id"]: src("frames/" + p["id"] + ".jpg")
            for p in nodes
            if p["sec"] != None
        },
        total=runner.finish,
        checks=checks["meters"],
    )
    out = (
        (HERE / "layout.html")
        .read_text()
        .replace("MAP_INLINE", svg)
        .replace(
            "ROUTE_DATA", json.dumps(data, ensure_ascii=False, separators=(",", ":"))
        )
    )
    (HERE / "丽都巡检模拟地图.html").write_text(out)


if (HERE / "layout.html").exists():
    emit()
