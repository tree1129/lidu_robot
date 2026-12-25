"""Pure target sequence. Requires fresh, settled poses for each arrival."""

import math
from route import guard, angle, xy, LOOK, PIDS


class Navigator:
    def __init__(self, cfg):
        self.cfg = cfg
        self.steps = cfg["steps"][1:]
        self.index = 0
        self.phase = "ready"
        self.previous = None
        self.since = None
        self.blocked = None
        self.clear = None
        self.samples = set()
        self.photos = set()
        self.active = False

    @property
    def target(self):
        return self.steps[self.index]

    def advance(self, s, t, obstacle=False, paused=False):
        guard(s, self.cfg, start=self.phase == "ready")
        if t >= 1800:
            raise RuntimeError("已到时限")
        if self.previous:
            if (
                s["seq"] != self.previous["seq"]
                or math.dist(xy(s), xy(self.previous)) > 0.6
                or s["stamp"] < self.previous["stamp"]
            ):
                raise RuntimeError("定位重置或跳变")
        self.previous = s
        if paused or obstacle:
            self.since = None
            self.clear = None
            if self.blocked is None:
                self.blocked = t
            if obstacle and t - self.blocked > 25:
                raise RuntimeError("近距离障碍持续，终止任务")
            self.phase = "paused" if paused else "blocked"
            if self.active:
                self.active = False
                return "stop"
            return "wait"
        if self.blocked is not None:
            if self.clear is None:
                self.clear = t
            if t - self.clear < 2:
                return "wait"
            self.blocked = None
        p = self.target
        if self.phase in ("ready", "paused", "blocked", "next"):
            self.phase = "moving"
            self.best = math.inf
            self.progress = t
            self.since = None
            self.active = True
            self.samples.clear()
            self.photos.clear()
            return "go"
        dist = math.dist(xy(s), xy(p))
        if dist < self.best - 0.12:
            self.best = dist
            self.progress = t
        if t - self.progress > 45:
            raise RuntimeError("45 秒无进展")
        settled = (
            dist <= p["radius"]
            and abs(s["turn"]) < 0.12
            and s["speed"] < 0.08
            and angle(s, p) <= 12
        )
        if not settled:
            self.since = None
            self.samples.clear()
            self.photos.clear()
            return "wait"
        if self.since is None:
            self.since = t
        self.samples.add(s["stamp"])
        dwell = 6 if p["id"] in LOOK else 2 if p["id"] in PIDS else 0.7
        if (
            len(self.samples) < 3
            or t - self.since < dwell
            or (p["id"] in LOOK and len(self.photos) < 3)
        ):
            return "wait"
        self.active = False
        self.since = None
        self.index += 1
        self.phase = "done" if self.index == len(self.steps) else "next"
        return "arrived"
