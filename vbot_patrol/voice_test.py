"""One explicitly requested Vbot speaker test, with no navigation or sensor clients."""

import argparse
import fcntl
import json
from pathlib import Path
import threading
import time
from announcements import DeviceVoice, CHECKINS, LINES, COMPLETE


def test_line(key):
    if key in CHECKINS:
        return "播报测试，模拟到达" + "一二三四五"[int(key[1]) - 1] + "号签到点。"
    return "播报测试，" + LINES[key]


def main():
    import rclpy

    p = argparse.ArgumentParser(description="静止语音测试，单条播放，不切换模式")
    p.add_argument("--point", choices=sorted(LINES), default="P1")
    args = p.parse_args()
    lock = Path(__file__).with_name(".session").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    rclpy.init(args=[])
    node = rclpy.create_node("lidu_static_speaker")
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    thread = threading.Thread(target=ex.spin, daemon=True)
    thread.start()
    try:
        voice = DeviceVoice(node)
        time.sleep(0.6)
        begin = time.monotonic()
        log = dict(point=args.point, speech=test_line(args.point), test=True)

        def accepted():
            log["accepted_s"] = round(time.monotonic() - begin, 3)

        log["voice"] = voice.speak(log["speech"], accepted, threading.Event())
        log["elapsed_s"] = round(time.monotonic() - begin, 3)
        print(json.dumps(log, ensure_ascii=False))
        return 0 if log["voice"] == COMPLETE else 1
    finally:
        ex.shutdown(timeout_sec=2)
        thread.join(timeout=2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lock.close()


if __name__ == "__main__":
    raise SystemExit(main())
