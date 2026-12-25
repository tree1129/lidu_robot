"""Navigation and stop watchdog only. No motion enable or direct velocity."""

import math, subprocess, sys, time, uuid, json, socket
from sensors import rclpy
from function_msgs.srv import ControlFollowing


def request(goal=None, speed=0.24):
    r = ControlFollowing.Request(req_id=uuid.uuid4().hex, pre_check=False)
    if goal is None:
        r.target_state = 0
        r.mode = r.STOP
    else:
        if not 0 < speed <= 0.25:
            raise ValueError("速度超限")
        r.target_state = 1
        r.mode = r.NAV_TO_POINT
        r.goal_frame = "global"
        r.x = float(goal["x"])
        r.y = float(goal["y"])
        r.yaw = math.radians(goal["yaw"])
        r.stop_distance = float(min(0.18, goal["radius"] * 0.7))
        r.max_xvel = float(speed)
    return r


def accepted(resp):
    if not resp.success or resp.error_code:
        raise RuntimeError(f"接口拒绝 {resp.error_code} {resp.message}")


class Output:
    def __init__(self):
        self.wd = None
        self.owned = False

    def start(self):
        self.link, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.link.settimeout(8)
        with child:
            self.wd = subprocess.Popen(
                [sys.executable, "-Bu", __file__, "--guard", str(child.fileno())],
                pass_fds=[child.fileno()],
                start_new_session=True,
            )
        if self.link.recv(100) != b"READY":
            raise RuntimeError("停止监控未就绪")
        self.link.settimeout(1.25)

    def beat(self):
        if self.wd.poll() is not None:
            raise RuntimeError("停止监控退出")
        self.link.sendall(b".")

    def command(self, payload):
        self.link.sendall(json.dumps(payload, allow_nan=False).encode())
        if self.link.recv(64) != b"OK":
            raise RuntimeError("导航接口无确认，检查现场急停")

    def go(self, p, speed):
        self.command(dict(goal=p, speed=speed))
        self.owned = True

    def stop(self):
        if self.owned:
            self.command({})
            self.owned = False

    def end(self):
        try:
            self.stop()
        finally:
            if self.wd:
                self.link.close()
                self.wd.wait(timeout=10)


def watchdog(fd):
    # A single ROS client issues ALL navigation calls, including emergency cancellation.
    link = socket.socket(fileno=fd)
    rclpy.init(args=[])
    node = rclpy.create_node("lidu_stop_guard")
    c = node.create_client(ControlFollowing, "/function/following")
    armed = False

    def send(req, timeout):
        f = c.call_async(req)
        rclpy.spin_until_future_complete(node, f, timeout_sec=timeout)
        if not f.done():
            f.cancel()
            raise TimeoutError("未收到导航响应")
        accepted(f.result())

    try:
        if not c.wait_for_service(timeout_sec=5):
            return
        link.sendall(b"READY")
        link.settimeout(1.4)
        while True:
            try:
                data = link.recv(4096)
            except socket.timeout:
                print("任务心跳中断，退出导航监控并请求停止当前目标", file=sys.stderr)
                break
            if not data:
                break
            if data == b".":
                continue
            cmd = json.loads(data)
            req = request(**cmd)
            if cmd:
                armed = True
            send(req, 0.95)
            armed = bool(cmd)
            link.sendall(b"OK")
    finally:
        link.close()
        if armed:
            for _ in range(4):
                try:
                    send(request(), 1.35)
                    break
                except Exception as ex:
                    print("停止请求未确认，请立即物理急停", ex, file=sys.stderr)
                    time.sleep(0.25)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__" and sys.argv[1:2] == ["--guard"]:
    watchdog(int(sys.argv[2]))
