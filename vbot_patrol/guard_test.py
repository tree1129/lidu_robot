"""Use installed message definitions with a mock client. No rclpy.init, no ROS I/O."""

import socket, threading, json
from unittest.mock import Mock, patch
from types import SimpleNamespace as NS
import actuator


def trial(drop):
    log = []

    def send(req):
        log.append((req.target_state, req.mode))
        return NS(done=lambda: True, result=lambda: NS(success=True, error_code=0))

    client = NS(call_async=send, wait_for_service=lambda **kw: True)
    node = NS(create_client=lambda *args: client, destroy_node=lambda: None)
    with patch.object(actuator, "rclpy", Mock(create_node=Mock(return_value=node))):
        a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        with a:
            a.settimeout(3)
            t = threading.Thread(target=actuator.watchdog, args=(b.detach(),))
            t.start()
            assert a.recv(64) == b"READY"
            a.sendall(
                json.dumps(
                    dict(goal=dict(x=1, y=2, radius=0.24, yaw=12), speed=0.24)
                ).encode()
            )
            assert a.recv(64) == b"OK"
            if not drop:
                a.sendall(b"{}")
                assert a.recv(64) == b"OK"
                a.close()
            t.join(timeout=3)
            assert not t.is_alive() and log == [(1, 3), (0, 0)], log
            print("MOCK client only, heartbeat loss:", drop, log)


if __name__ == "__main__":
    trial(False)
    trial(True)
