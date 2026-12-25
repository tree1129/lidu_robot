"""Offline evaluator for ordered patrol and alert telemetry. No device I/O."""

import argparse
import json
import math
from pathlib import Path

KINDS = ("垃圾桶垃圾溢出", "自行车乱停乱放", "绿化异物", "道路障碍", "火情模拟")
LIMIT = 1800
ALERT_WINDOW = 30


def number(v):
    if type(v) not in (int, float) or not math.isfinite(v):
        raise ValueError("需要有限数值")
    return v


def xy(p):
    return (number(p["x"]), number(p["y"]))


def identifier(v):
    if not isinstance(v, str) or not v.strip():
        raise ValueError("编号不能为空")
    return v


class Patrol:
    """Feed timestamp-ordered records in seconds since the start signal."""

    def __init__(self, config):
        self.config = config
        self.points = config["points"]
        self.trial = config.get("trial") == "lidu-4"
        expected = 4 if self.trial else 5
        if self.trial and (
            [p["id"] for p in self.points] != ["P1", "P2", "P3", "P4"]
            or config.get("missing") != ["P5"]
        ):
            raise ValueError("四点试跑须保留 P5 缺失标记")
        if (
            len(self.points) != expected
            or len({identifier(p["id"]) for p in self.points}) != expected
        ):
            raise ValueError("需要五个编号不同的签到点")
        for p in [*self.points, config["finish"]]:
            xy(p)
            if number(p["radius"]) <= 0:
                raise ValueError("半径必须大于零")
        self.t = 0
        self.finish = None
        self.poses = []
        self.hits = []
        self.events = {}
        self.log = []
        self.seen_ahead = set()
        self.ignored = 0

    def record(self, t, kind, msg):
        self.log.append(dict(t=t, kind=kind, msg=msg))

    def feed(self, row):
        t = number(row["t"])
        if t < self.t:
            raise ValueError("时间须从零开始且不能倒退")
        op = row["type"]
        if op not in ("pose", "detected", "alert_sent"):
            raise ValueError("未知事件类型")
        self.t = t
        # Pending speech may finish after the robot has stopped at END.
        if t > LIMIT or (self.finish is not None and op != "alert_sent"):
            self.ignored += 1
            return
        if op == "pose":
            pos = xy(row)
            self.poses.append([t, *pos])

            def inside(p):
                return math.dist(pos, xy(p)) <= p["radius"]

            if self.config.get("stationary_check") and not row.get("stationary"):
                return
            n = len(self.hits)
            if n == len(self.points):
                if inside(self.config["finish"]):
                    self.finish = t
                    self.record(
                        t,
                        "ok",
                        "四点试跑到达终点，P5 缺失"
                        if self.trial
                        else "按序通过五点并到达终点",
                    )
            elif inside(self.points[n]):
                self.hits.append(t)
                self.record(
                    t,
                    "ok",
                    self.points[n]["id"]
                    + (" 本地签到" if self.config.get("field") else " 模拟签到"),
                )
            else:
                for p in self.points[n + 1 :]:
                    if inside(p) and p["id"] not in self.seen_ahead:
                        self.seen_ahead.add(p["id"])
                        self.record(t, "warn", p["id"] + " 提前经过，未计入")
            return
        key = identifier(row["id"])
        if op == "detected":
            if row["category"] not in KINDS:
                raise ValueError("异常类别不在五类之内")
            x, y = xy(row)
            if key in self.events:
                item = self.events[key]
                if row["category"] != item["category"]:
                    raise ValueError("同一事件编号对应不同类别")
                item["observations"] += 1
                if not item["photo"] and row.get("photo"):
                    item["photo"] = identifier(row["photo"])
                return
            photo = identifier(row["photo"]) if row.get("photo") else ""
            self.events[key] = dict(
                id=key,
                t=t,
                category=row["category"],
                x=x,
                y=y,
                first=number(row.get("first", t)),
                photo=photo,
                observations=1,
                sent=None,
            )
            self.record(t, "info", key + " 发现" + row["category"])
        else:
            if key not in self.events:
                raise ValueError("告警缺少对应的发现事件")
            item = self.events[key]
            if item["sent"] is None:
                item["sent"] = t
                dt = t - item.get("first", item["t"])
                self.record(
                    t,
                    "ok" if dt <= ALERT_WINDOW else "warn",
                    f"{key} 告警记录，耗时 {dt:g} 秒",
                )

    def report(self):
        end = self.finish if self.finish is not None else min(self.t, LIMIT)
        events = []
        for item in self.events.values():
            sent = item["sent"]
            if sent is None:
                status = (
                    "未告警"
                    if self.finish is not None or end == LIMIT
                    else (
                        "已超时"
                        if end - item.get("first", item["t"]) > ALERT_WINDOW
                        else "待告警"
                    )
                )
            else:
                status = (
                    "按时"
                    if sent - item.get("first", item["t"]) <= ALERT_WINDOW
                    else "延迟"
                )
            events.append(dict(item, status=status))
        state = (
            "已到终点"
            if self.finish is not None
            else ("已到时限" if end == LIMIT else "记录结束，未到终点")
        )
        return dict(
            config=self.config,
            time=end,
            state=state,
            hits=self.hits[:],
            poses=self.poses[:],
            events=events,
            log=self.log[:],
            ignored=self.ignored,
            alert_window=ALERT_WINDOW,
            limit=LIMIT,
        )


def evaluate(config_file, data_file):
    runner = Patrol(json.loads(config_file.read_text(encoding="utf-8")))
    with data_file.open(encoding="utf-8") as stream:
        for line_no, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                runner.feed(json.loads(line))
            except (TypeError, KeyError, ValueError) as ex:
                raise ValueError(f"{data_file} 第 {line_no} 行 {ex}") from ex
    return runner.report()


def export(report, directory):
    directory.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(report, ensure_ascii=False, allow_nan=False)
    template = Path(__file__).with_name("template.html").read_text(encoding="utf-8")
    (directory / "report.json").write_text(payload + "\n", encoding="utf-8")
    (directory / "report.html").write_text(
        template.replace("REPORT_PAYLOAD", payload.replace("<", "\\u003c")),
        encoding="utf-8",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("records", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = evaluate(args.config, args.records)
    export(result, args.output)
    print(result["state"], f"{len(result['hits'])}/5", args.output / "report.html")
