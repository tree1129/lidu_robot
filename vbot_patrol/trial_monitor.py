"""Additional interlocks for the five-checkpoint field trial. Sends no commands."""

import math

from route import angle, xy
from trial_check import check, graph
from trial_guard import TrialGuard, verify_stop
from trial_route import validate_position


class TrialMonitor:
    def __init__(self, io, cfg, blocked):
        if (
            cfg.get("trial") != "lidu-5"
            or cfg.get("missing") != []
            or [p["id"] for p in cfg["points"]] != ["P1", "P2", "P3", "P4", "P5"]
        ):
            raise ValueError("需实测五点试跑文件")
        self.io = io
        self.cfg = cfg
        self.blocked = blocked
        self.watch = TrialGuard(io)
        self.previous = None

    def preflight(self, detector):
        result = {}
        check(self.io, self.cfg, self.watch, self.blocked, detector, result)
        return result

    def read(self, leg):
        s = self.io.status()
        self.watch.check(s)
        validate_position(self.cfg, s, leg, self.previous)
        self.previous = s
        if self.blocked(self.io):
            raise RuntimeError("前方近障，试跑终止，等待人工复核")
        return s

    def before_goal(self, leg):
        graph(self.io.node)
        s = self.read(None if leg == 0 else leg)
        origin = self.cfg["steps"][leg]
        if (
            math.dist(xy(s), xy(origin)) > origin["radius"]
            or angle(s, origin) > (12 if leg else 15)
            or s["speed"] > 0.08
            or abs(s["turn"]) > 0.1
        ):
            raise RuntimeError("发送目标前机身位置、朝向或静止状态发生变化")

    def confirm(self, leg, beat):
        # Validate each pose through the stop interval, including the last leg of the route.
        def observe():
            beat()
            self.read(leg)

        s = verify_stop(self.io, observe)
        validate_position(self.cfg, s, leg, self.previous)
        self.watch.check(s)
        target = self.cfg["steps"][leg + 1]
        if math.dist(xy(s), xy(target)) > target["radius"] or angle(s, target) > 12:
            raise RuntimeError("停车后未在目标范围，取消签到")
        self.previous = s
        return s
