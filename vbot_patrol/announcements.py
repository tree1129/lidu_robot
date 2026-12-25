"""Arrival wording, serialized speech and correlated ROS playback events.

Importing this module does not import ROS, open a microphone or start a client.
"""

import itertools
import queue
import threading
import time
import uuid

CHECKINS = {
    f"P{i}": f"已到达{name}号签到点，已完成本地签到。"
    for i, name in enumerate("一二三四五", 1)
}
OBSERVATIONS = {
    "BIN1": "一号垃圾桶",
    "BIN2": "二号垃圾桶",
    "BIKE": "自行车",
    "FIRE": "灯杆",
    "ROAD": "道路",
    "GREEN": "绿化带",
}
LINES = dict(
    CHECKINS,
    **{key: f"到达{name}观察位，正在检查。" for key, name in OBSERVATIONS.items()},
    END="已到达终点，本轮巡检结束。",
)
ACCEPTED = "接口已受理"
COMPLETE = "播放完成"
FAILED = "播报失败"
UNKNOWN = "未确认完成"
INTERRUPTED = "播放中断"
CANCELLED = "已取消"


class Playback:
    """Only the requested sentence and matching session/link can complete a job."""

    def __init__(self, text):
        self.text = text
        self.started = None
        self.session = None
        self.status = UNKNOWN
        self.done = threading.Event()

    def event(self, msg):
        if self.done.is_set():
            return
        kind = msg.payload_type
        if kind == msg.PAYLOAD_TYPE_TTS_START_EVENT:
            data = msg.payload_tts_start_event
            if (
                self.session is None
                and data.text == self.text
                and data.audio_session_id
            ):
                self.started = time.monotonic()
                self.session = (data.audio_session_id, data.link)
        elif kind == msg.PAYLOAD_TYPE_TTS_PLAYBACK_COMPLETE_EVENT:
            data = msg.payload_tts_playback_complete_event
            if self.session != (data.audio_session_id, data.link):
                return
            if data.interrupted:
                self.status = INTERRUPTED
            elif data.reason == "completed":
                self.status = COMPLETE
            self.done.set()
        elif kind == msg.PAYLOAD_TYPE_TTS_AUDIO_TIMEOUT_EVENT and self.session:
            if msg.payload_tts_audio_timeout_event.audio_session_id == self.session[0]:
                self.done.set()


class DeviceVoice:
    """The caller runs the ROS executor. No navigation clients or audio capture."""

    def __init__(self, node):
        from aorta_msgs.msg import VoiceEvent
        from function_msgs.srv import SetSpeak
        from rclpy.qos import qos_profile_sensor_data

        self.service = SetSpeak
        self.current = None
        self.sub = node.create_subscription(
            VoiceEvent, "/voice/event", self.event, qos_profile_sensor_data
        )
        self.client = node.create_client(SetSpeak, "/set_speak")
        if not self.client.wait_for_service(timeout_sec=4):
            raise RuntimeError("播报服务不可用")
        end = time.monotonic() + 3
        while node.count_publishers("/voice/event") < 1:
            if time.monotonic() > end:
                raise RuntimeError("语音事件未就绪，无法确认播放")
            time.sleep(0.1)

    def event(self, msg):
        current = self.current
        if current is not None:
            current.event(msg)

    def speak(self, text, accepted, cancel):
        req = self.service.Request(
            req_id=uuid.uuid4().hex,
            pre_check=False,
            target_state=1,
            mode=self.service.Request.HUMAN_VOICE,
            human_language_text=text,
        )
        tracker = Playback(text)
        if cancel.is_set():
            return CANCELLED
        self.current = tracker
        end = time.monotonic() + 12
        try:
            f = self.client.call_async(req)
            ready = threading.Event()
            f.add_done_callback(lambda _: ready.set())
            while not ready.wait(0.05):
                if cancel.is_set() or time.monotonic() > end - 7:
                    f.cancel()
                    return CANCELLED if cancel.is_set() else UNKNOWN
            response = f.result()
            if not response.success or response.error_code:
                print("播报服务拒绝", response.error_code, response.message)
                return FAILED
            accepted()
            while not tracker.done.wait(0.05):
                if cancel.is_set():
                    return CANCELLED
                if time.monotonic() > end:
                    return UNKNOWN
            return tracker.status
        finally:
            self.current = None


class SpeechQueue:
    """One writer. Alarms precede queued arrivals, never overlap existing speech."""

    def __init__(self, device, begin):
        self.device, self.begin = device, begin
        self.pending = queue.PriorityQueue()
        self.updates = queue.Queue()
        self.serial = itertools.count()
        self.cancel = threading.Event()
        self.active = set()
        self.thread = threading.Thread(target=self.work, daemon=True)

    def put(self, item):
        if item is None or item["id"] in self.active:
            return
        key = item["id"]
        self.active.add(key)
        self.pending.put(
            (
                0 if item.get("severity") == "高" else 1,
                next(self.serial),
                key,
                item["speech"],
            )
        )

    def work(self):
        while not self.cancel.is_set():
            try:
                _, _, key, text = self.pending.get(timeout=0.1)
            except queue.Empty:
                continue

            def notify(status, key=key):
                self.updates.put((key, status, time.monotonic() - self.begin))

            try:
                if self.cancel.is_set() or time.monotonic() - self.begin >= 1800:
                    status = CANCELLED
                else:
                    status = self.device.speak(
                        text, lambda: notify(ACCEPTED), self.cancel
                    )
            except Exception as ex:
                print("播报异常", key, ex)
                status = FAILED
            notify(status)

    def poll(self, mission):
        while True:
            try:
                key, status, t = self.updates.get_nowait()
            except queue.Empty:
                return
            if key in self.active:
                mission.voice_update(key, status, t)
                if status != ACCEPTED:
                    self.active.discard(key)

    def finish(self, mission, normal):
        # Always used *after* the motion watchdog has stopped. Never block navigation.
        deadline = min(self.begin + 1800, time.monotonic() + 25)
        while (
            normal
            and self.active
            and time.monotonic() < deadline
            and self.thread.is_alive()
        ):
            self.poll(mission)
            if self.active:
                time.sleep(0.05)
        self.cancel.set()
        if self.thread.is_alive():
            self.thread.join(timeout=1)
        self.poll(mission)
        for key in sorted(self.active):
            mission.voice_update(key, CANCELLED, time.monotonic() - self.begin)
        self.active.clear()
