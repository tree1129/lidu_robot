#!/bin/zsh
set -eu
cd "$(dirname "$0")"
exec /usr/bin/python3 -Bu - <<'PY'
import json
import time
import urllib.request
client = urllib.request.build_opener(urllib.request.ProxyHandler({}))
print("大头 · 实时雷达点云   base_link   单位 米   每帧抽取六点   Ctrl+C 退出")
last = None
try:
    while True:
        with client.open("http://127.0.0.1:8797/frame", timeout=2) as response:
            frame = json.load(response)
        if not frame["live"]:
            if last != -1:
                print(frame["message"])
            last = -1
        elif frame["seq"] != last:
            last = frame["seq"]
            print(frame["time"], "#"+str(last), frame["count"], "点", "loc", frame["loc"],
                  "来源",frame["source"], "机位", frame["pose"])
            for x,y,z in frame["sample"]:
                print(f"    X {x:7.3f}    Y {y:7.3f}    Z {z:7.3f}")
        time.sleep(.15)
except KeyboardInterrupt:
    pass
except (OSError, ValueError, KeyError):
    print("实时点云未连接。请先打开同目录下的“实时点云起点.command”。")
PY
