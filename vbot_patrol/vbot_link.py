"""Connect only to the previously verified Vbot even when the hotspot reuses IPs."""

import ipaddress
import os
import shlex
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent
IP = str(ipaddress.IPv4Address((ROOT / "大头地址.txt").read_text().strip()))


def open_link(source):
    # Send helper source once over SSH. No installation, network listener or saved credentials on Vbot.
    setup = """set -e
cd "$HOME/lidu_vbot"
export PATH="/opt/vita/aorta/bin:$PATH"
export ZENOH_SESSION_CONFIG_URI=/opt/vita/aorta/edu/edu_session.json5
source /opt/vita/ros/humble/setup.bash
source /opt/vita/aorta/ros/local_setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$PWD/lib:$PYTHONPATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
umask 077
exec timeout 7250 python3 -Bu -c 'import sys,base64;exec(compile(base64.b64decode(sys.stdin.buffer.readline()),"lidu-live","exec"))'
"""
    args = [
        "/usr/bin/ssh",
        "-T",
        "-o",
        "HostKeyAlias=lidu-datou",
        "-o",
        "UserKnownHostsFile=./lidu_vbot.hosts",
        "-o",
        "StrictHostKeyChecking=yes",
        "-o",
        "UpdateHostKeys=no",
        "-o",
        "ConnectTimeout=7",
        "-o",
        "ServerAliveInterval=5",
        "-o",
        "ServerAliveCountMax=2",
        "-o",
        "ClearAllForwardings=yes",
    ]
    if os.environ.get("LIDU_SSH_SOCKET"):
        args += [
            "-S",
            os.environ["LIDU_SSH_SOCKET"],
            "-o",
            "BatchMode=yes",
            "-o",
            "StrictHostKeyChecking=yes",
        ]
    args += ["vbot@" + IP, "bash -c " + shlex.quote(setup)]
    proc = subprocess.Popen(
        args, cwd=ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE
    )
    proc.stdin.write(source)
    proc.stdin.flush()
    return proc
