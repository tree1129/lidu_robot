"""One-shot, robot-side straight run. No pixels, waypoints, mode changes or auto restart."""

import fcntl
import math
import secrets
import threading
import time
from pathlib import Path

DISTANCES = (30, 50, 100)
ACTIVE = ("arming", "ready", "starting", "running", "stopping")
LEASE_S = 0.58
ANCHOR_S = 30
ZERO = (0.0, 0.0, 0.0)


def geometry(anchor, s):
    dx, dy = s["x"] - anchor["x"], s["y"] - anchor["y"]
    c, sn = math.cos(anchor["yaw"]), math.sin(anchor["yaw"])
    return (
        dx * c + dy * sn,
        dy * c - dx * sn,
        math.remainder(s["yaw"] - anchor["yaw"], 2 * math.pi),
    )


def steer(remaining, lateral, heading_rad):
    """Command a bounded velocity along the initial line, expressed in current body axes."""
    if not all(math.isfinite(v) for v in (remaining, lateral, heading_rad)):
        raise ValueError("纠偏数据无效")
    if remaining <= 0.025:
        return ZERO
    forward = min(0.12, max(0.045, remaining * 0.84))
    side = max(-0.035, min(0.035, -0.82 * lateral))
    c, sn = math.cos(heading_rad), math.sin(heading_rad)
    return (
        max(0.0, min(0.12, forward * c + side * sn)),
        max(-0.045, min(0.045, side * c - forward * sn)),
        max(-0.18, min(0.18, -1.1 * heading_rad)),
    )


def reference_of(s):
    return tuple(s[k] for k in ("mode", "loc", "odom", "map_status", "map", "seq"))


def safety_reason(s, stationary=True):
    if s.get("version") != "V1.6.0-17" or s.get("map") == "LIDO_SIM_ONLY":
        return "设备版本或定位来源不匹配"
    if s.get("charging") is not False:
        return "充电状态异常，请确认充电线已拔下"
    if s.get("fault") is not False or not 25 <= s["battery"] <= 100:
        return "电量不足 25% 或电池报警"
    if not all(
        math.isfinite(s[k]) for k in ("x", "y", "yaw", "stamp", "speed", "turn")
    ):
        return "定位或速度数据无效"
    if s["odom"] != 2 or not (
        (s["mode"], s["loc"], s["map_status"]) == (1, 0, 0)
        or ((s["mode"], s["loc"], s["map_status"]) == (3, 3, 4) and s["map"])
    ):
        return "请先确认里程计正常或已在实测地图定位"
    if s.get("blocked") is not False or s["lidar"] < 100:
        return "前方有遮挡或雷达数据不足，请检查净空"
    if not 0 <= s["speed"] < 0.36 or abs(s["turn"]) > 0.50:
        return "实测速度或转速超限"
    if stationary and (s["speed"] > 0.08 or abs(s["turn"]) > 0.12):
        return "等待站稳，保持静止"
    return ""


class StraightDrive:
    """Only the SSH reader may arm/start. The independent device thread owns all writes."""

    def __init__(self, port, lock_path=".session"):
        self.port = port
        self.lock_path = Path(lock_path)
        self.guard = threading.RLock()
        self.cancel = threading.Event()
        self.worker = None
        self.beat = 0
        self.deadline = 0
        self.ref = None
        self.last_stationary = None
        self.good = 0
        self.view = dict(
            phase="idle",
            reason="",
            posture="等待状态",
            can_set=False,
            anchor=None,
            ticket="",
            expires=0,
            cm=30,
            along=0.0,
            lateral=0.0,
            heading=0.0,
            verified=False,
        )

    def alive(self):
        return bool(self.worker and self.worker.is_alive())

    def update(self, **changes):
        with self.guard:
            self.view.update(changes)

    def halt(self, why="已取消起点"):
        with self.guard:
            self.cancel.set()
            if self.view["phase"] in ("starting", "running"):
                self.update(phase="stopping", reason=why, ticket="", can_set=False)
            elif self.view["phase"] == "ready":
                self.update(
                    phase="idle",
                    reason=why,
                    anchor=None,
                    ticket="",
                    expires=0,
                    can_set=False,
                )

    def close(self):
        self.halt("连接结束")
        if self.alive():
            self.worker.join(timeout=3.6)

    def inspect(self, s):
        reason = self.port.check(s, False) or safety_reason(s)
        last = self.last_stationary
        if reason:
            self.good = 0
            self.last_stationary = None
            return reason
        if (
            last is None
            or reference_of(s) != reference_of(last)
            or not 0 <= s["stamp"] - last["stamp"] < 1.1
        ):
            self.good = 1
        elif s["stamp"] > last["stamp"]:
            dx, dy, da = geometry(last, s)
            self.good = (
                self.good + 1 if math.hypot(dx, dy) < 0.03 and abs(da) < 0.05 else 1
            )
        self.last_stationary = dict(s)
        return "等待连续三帧站稳" if self.good < 3 else ""

    def step(self, cmd, s, unavailable="", fresh=False):
        """One request/response. Stale or repeated commands never renew a run."""
        op = cmd.get("op", "")
        if op == "halt":
            self.halt("已请求停止" if self.alive() else "已取消起点")
        now = time.monotonic()
        with self.guard:
            v = self.view
            v["posture"] = self.port.posture()
            if self.alive():
                if unavailable or op not in ("", "beat", "halt") or not fresh:
                    self.halt(unavailable or "连接异常或指令冲突")
                elif op == "beat" and now - self.beat < LEASE_S:
                    self.beat = now
                return dict(v)
            reason = unavailable or self.inspect(s)
            if unavailable:
                self.good = 0
            if v["phase"] == "ready":
                dx, dy, da = geometry(v["anchor"], s)
                if now >= self.deadline:
                    reason = "起点已过期，请重新设置"
                elif (
                    reference_of(s) != self.ref
                    or math.hypot(dx, dy) > 0.04
                    or abs(da) > 0.07
                ):
                    reason = "起点位置、方向或定位参考已变化，请重新设置"
                if reason:
                    self.halt(reason)
                    v["phase"] = "error"
                else:
                    v.update(
                        expires=round(self.deadline - now, 1),
                        along=dx,
                        lateral=dy,
                        heading=math.degrees(da),
                    )
            if op == "origin":
                cm = cmd.get("cm")
                if (
                    not fresh
                    or reason
                    or type(cm) != int
                    or cm not in DISTANCES
                    or v["phase"] == "ready"
                ):
                    self.halt()
                    v.update(
                        phase="error",
                        reason=reason or "起点请求无效，请重试",
                        ticket="",
                        anchor=None,
                        verified=False,
                        expires=0,
                    )
                else:
                    self.deadline = now + ANCHOR_S
                    self.ref = reference_of(s)
                    v.update(
                        phase="ready",
                        reason="已记录起点，请核对前进方向",
                        ticket=secrets.token_hex(16),
                        expires=ANCHOR_S,
                        anchor={k: s[k] for k in ("x", "y", "yaw")},
                        cm=cm,
                        along=0.0,
                        lateral=0.0,
                        heading=0.0,
                        verified=False,
                    )
            if op == "launch":
                if (
                    not fresh
                    or reason
                    or v["phase"] != "ready"
                    or cmd.get("ticket") != v["ticket"]
                    or not v["ticket"]
                    or cmd.get("confirm") is not True
                ):
                    self.halt()
                    v.update(
                        phase="error",
                        reason=reason or "出发确认已失效，请重设起点",
                        ticket="",
                        anchor=None,
                        verified=False,
                        expires=0,
                    )
                else:
                    self.cancel.clear()
                    self.beat = now
                    self.good = 0
                    self.last_stationary = None
                    v.update(
                        phase="starting",
                        reason="正在复核站姿、定位和控制权",
                        ticket="",
                        expires=0,
                        can_set=False,
                    )
                    self.worker = threading.Thread(
                        target=self.run,
                        args=(v["anchor"], v["cm"] / 100, now),
                        daemon=True,
                    )
                    self.worker.start()
            v["can_set"] = v["phase"] not in ACTIVE and not reason
            if v["phase"] == "idle":
                v["reason"] = reason or "把机头对准前进方向，设置当前位置为起点"
            return dict(v)

    def ensure_live(self):
        if self.cancel.is_set():
            raise InterruptedError(self.view["reason"] or "已请求停止")
        if time.monotonic() - self.beat >= LEASE_S:
            raise InterruptedError("控制页面心跳中断")

    def sample(self, anchor, active):
        s = self.port.read()
        why = self.port.check(s, active) or safety_reason(s, not active)
        if why:
            raise ValueError(why)
        if reference_of(s) != self.ref:
            raise ValueError("定位参考已变化")
        a, b, h = geometry(anchor, s)
        self.update(along=a, lateral=b, heading=math.degrees(h))
        if not active and (math.hypot(a, b) > 0.04 or abs(h) > 0.07):
            raise ValueError("起点发生偏移，请重新设置")
        return s, a, b, h

    def run(self, anchor, goal, started):
        try:
            with self.lock_path.open("a") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self.control(anchor, goal, started)
        except BlockingIOError:
            self.update(phase="error", reason="已有其他机载任务")
        except Exception:
            self.update(
                phase="error", reason="控制异常，停止未确认，请现场急停", verified=False
            )

    def control(self, anchor, goal, started):
        result, why, verified = "error", "状态异常", False
        try:
            # Require a second browser pulse and advancing odometry after confirmation.
            previous = None
            advancing = 0
            while True:
                self.ensure_live()
                s, *_ = self.sample(anchor, False)
                if previous is not None and not 0 <= s["stamp"] - previous <= 0.50:
                    raise ValueError("出发前定位时间异常")
                if previous != s["stamp"]:
                    advancing += 1
                previous = s["stamp"]
                age = time.monotonic() - started
                if age > 1.6:
                    raise ValueError("出发前定位未稳定")
                if advancing >= 3 and age >= 0.42 and self.beat > started:
                    break
                self.cancel.wait(0.045)
            self.ensure_live()
            self.port.begin(self.ensure_live)
            self.ensure_live()
            prev, a, b, h = self.sample(anchor, False)
            if not 0 <= prev["stamp"] - previous <= 0.50:
                raise ValueError("控制启动时定位已中断")
            start = mark = last = time.monotonic()
            best = a
            self.update(phase="running", reason="沿起点方向直行纠偏")
            while True:
                self.ensure_live()
                s, a, b, h = self.sample(anchor, True)
                now = time.monotonic()
                if now - last > 0.145 or now - start > goal / 0.055 + 3:
                    raise ValueError("控制周期或行程超时")
                last = now
                dt = s["stamp"] - prev["stamp"]
                dx, dy, da = geometry(prev, s)
                if (
                    not 0 <= dt <= 0.50
                    or math.hypot(dx, dy) > 0.035 + 0.32 * dt
                    or abs(da) > 0.07 + 0.40 * dt
                ):
                    raise ValueError("定位跳变或中断")
                prev = s
                if (
                    a < -0.035
                    or a < best - 0.045
                    or a > goal + 0.08
                    or abs(b) > 0.095
                    or abs(h) > 0.24
                ):
                    raise ValueError("距离、横偏或航偏超限")
                if a - best > 0.014:
                    mark, best = now, a
                if now - mark > 1.7:
                    raise ValueError("未检测到持续前进")
                vel = steer(goal - a, b, h)
                if vel == ZERO:
                    result, why = "done", "已到达目标附近"
                    break
                # Start gently. Never publish a late sample after a stop or expired lease.
                self.ensure_live()
                self.port.send(
                    (min(vel[0], 0.04 + (now - start) * 0.22), vel[1], vel[2])
                )
                self.cancel.wait(0.04)
        except InterruptedError as ex:
            result, why = "stopped", str(ex)
        except (ValueError, RuntimeError) as ex:
            why = str(ex)[:70] or "状态异常"
        except Exception:
            why = "机载控制异常"
        finally:
            self.update(phase="stopping", reason=why + "，核对停稳状态")
            try:
                parked = self.port.finish()
                if (
                    parked is not None
                    and reference_of(parked) == self.ref
                    and all(
                        math.isfinite(parked[k]) for k in ("stamp", "x", "y", "yaw")
                    )
                    and 0 <= parked["speed"] < 0.08
                    and abs(parked["turn"]) < 0.12
                ):
                    a, b, h = geometry(anchor, parked)
                    verified = True
                    self.update(along=a, lateral=b, heading=math.degrees(h))
                    if result == "done" and (
                        abs(a - goal) > 0.08 or abs(b) > 0.06 or abs(h) > 0.14
                    ):
                        result, why = "error", "停车位置超出容差"
                if self.cancel.is_set() and result == "done":
                    result, why = "stopped", "已取消"
            finally:
                if not verified:
                    result, why = "error", why + "，停稳未确认，请现场急停"
                else:
                    why += "，已确认静止"
                self.update(phase=result, reason=why, verified=verified)
