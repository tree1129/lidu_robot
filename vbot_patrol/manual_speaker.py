"""One photo per selection, with optional fixed waypoint speech."""
import base64
import fcntl
import json
import select
import sys
import threading
import time

from announcements import DeviceVoice, UNKNOWN

BANKS = [
    [(f"{name}号签到点", f"已到达{name}号签到点。") for name in "一二三四五"]
    + [("终点", "已到达终点，请核对本轮巡检记录。")],
    [
        ("一号垃圾桶", "到达一号垃圾桶巡检点，请检查垃圾是否满溢。"),
        ("自行车", "到达自行车巡检点，请留意通道占用。"),
        ("模拟火源", "巡检演练，此处为模拟异常火源点，请保持距离。"),
        ("道路障碍", "到达道路障碍巡检点，请注意前方障碍，确认安全后绕行。"),
        ("二号垃圾桶", "到达二号垃圾桶巡检点，请及时清运垃圾，防止满溢。"),
        ("绿化带", "到达绿化带巡检点，请留意黑色异物。"),
    ],
]


def phrase(bank, number):
    if type(bank) is int and bank == 2 and type(number) is int and number == 0:
        return None  # Dedicated shutter, independent of the two speech banks.
    if type(bank) is not int or type(number) is not int or bank not in (0, 1) or not 1 <= number <= 6:
        raise ValueError("无效按键")
    return BANKS[bank][number - 1][1]


class Speaker(DeviceVoice):
    """Also listen for playback already in progress from the arrival watcher."""
    active = None

    def __init__(self, node):
        self.node = node
        super().__init__(node)

    def event(self, msg):
        super().event(msg)
        if msg.payload_type == msg.PAYLOAD_TYPE_TTS_START_EVENT:
            self.active = (msg.payload_tts_start_event.audio_session_id, time.monotonic())
        elif msg.payload_type == msg.PAYLOAD_TYPE_TTS_PLAYBACK_COMPLETE_EVENT:
            self.clear(msg.payload_tts_playback_complete_event.audio_session_id)
        elif msg.payload_type == msg.PAYLOAD_TYPE_TTS_AUDIO_TIMEOUT_EVENT:
            self.clear(msg.payload_tts_audio_timeout_event.audio_session_id)

    def clear(self, session):
        current = self.active
        if current and current[0] == session:
            self.active = None

    def unavailable(self):
        current = self.active
        if current and time.monotonic() - current[1] < 15:
            return "大头正在播报"
        if not self.client.service_is_ready() or self.node.count_publishers("/voice/event") < 1:
            return "等待机载语音服务"
        return ""


def jpeg_payload(data):
    # The camera may zero-pad the JPEG buffer to a word boundary.
    raw = bytes(data).rstrip(b"\x00")
    if not (4 < len(raw) <= 4 * 1024 * 1024 and raw.startswith(b"\xff\xd8") and raw.endswith(b"\xff\xd9")):
        raise RuntimeError("相机返回的 JPEG 不完整")
    return raw


class Camera:
    def __init__(self, node):
        from sensors import GetJpegImages

        self.client = node.create_client(GetJpegImages, "/get_jpeg_images")
        self.previous = 0

    def capture(self, pressed):
        from sensors import JpegRequest, GetJpegImages, call, stamp, cv2, np

        if not self.client.wait_for_service(timeout_sec=0.5):
            raise RuntimeError("相机离线")
        request = JpegRequest(channel_id=0, width=960, height=540, quality=90, undistort=False)
        frames = call(self.client, GetJpegImages.Request(request=[request]), 1.5).response
        if len(frames) != 1 or frames[0].status != 0:
            raise RuntimeError("相机未返回照片")
        frame = frames[0]
        ts = stamp(frame)
        if ts <= self.previous or ts < pressed - 0.15 or not -0.1 <= time.time() - ts < 0.8:
            raise RuntimeError("相机画面过期")
        if frame.header.frame_id != "stereo_left":
            raise RuntimeError("相机来源异常")
        raw = jpeg_payload(frame.data)
        image = cv2.imdecode(np.frombuffer(raw, np.uint8), 0)
        if image is None or image.shape != (frame.height, frame.width):
            raise RuntimeError("照片不完整")
        self.previous = ts
        return raw


output_lock = threading.Lock()


def send(**data):
    with output_lock:
        sys.stdout.write("PAD " + json.dumps(data) + "\n")
        sys.stdout.flush()


def take_photo(camera, pressed):
    try:
        jpeg = camera.capture(pressed)
    except TimeoutError:
        send(photo_error="相机响应超时")
    except RuntimeError as exc:
        send(photo_error=str(exc)[:48])
    except Exception:
        send(photo_error="拍照失败")
    else:
        send(jpeg=base64.b64encode(jpeg).decode("ascii"))


def announce_and_capture(voice, camera, text):
    if text is None:
        take_photo(camera, time.time())
        return "仅拍照，未播报"
    photo = threading.Thread(target=take_photo, args=(camera, time.time()))
    photo.start()
    try:
        return voice.speak(text, lambda: send(accepted=True), threading.Event())
    finally:
        # The result closes the local job, so the picture must be sent first.
        photo.join()


def run(voice, camera, lock):
    while True:
        send(block=voice.unavailable(), stamp=time.monotonic(), camera=camera.client.service_is_ready())
        if not select.select([sys.stdin.buffer], [], [], 0.5)[0]:
            continue
        raw = sys.stdin.buffer.readline(256)
        if not raw:
            break
        bank, number, stamp = json.loads(raw)
        text = phrase(bank, number)
        if not 0 <= time.monotonic() - stamp <= 2:
            send(result="指令已过期，未执行")
            continue
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            send(result="巡检任务占用设备，未执行")
            continue
        try:
            blocked = voice.unavailable() if text is not None else ""
            if blocked:
                send(result=blocked + "，未发送")
            else:
                result = announce_and_capture(voice, camera, text)
                send(result=result)
        except Exception:
            send(result=UNKNOWN)
            raise
        finally:
            fcntl.flock(lock, fcntl.LOCK_UN)


def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    rclpy.init(args=[])
    node = rclpy.create_node("lidu_manual_speaker")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        with open(".session", "a") as lock:
            run(Speaker(node), Camera(node), lock)
    finally:
        executor.shutdown(timeout_sec=2)
        thread.join(timeout=2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
