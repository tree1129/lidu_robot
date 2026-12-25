"""Explicit operator request for one stationary reacquisition on the same V2 map."""
import json
import shlex
import subprocess
import saved_track as track

# Static helper sent in memory only. No velocity, goal, map save or pose injection.
HELPER = r"""
import json, math, time
from sensors import Inputs, rclpy, call, blocked
from trial_check import graph
from trial_guard import TrialGuard
from slam_msgs.srv import SetSlamMode
name="Lidu_V2_20261225_0911_4b7412"

def run(io):
    watch=TrialGuard(io)
    io.wait_ready()
    watch.wait_ready()
    cli=io.node.create_client(SetSlamMode,'/slam/set_slam_mode')
    if not cli.wait_for_service(timeout_sec=2.0):
        return 'unavailable'
    q=[]
    end=time.monotonic()+9
    while time.monotonic()<end:
        time.sleep(.05)
        s=io.status()
        watch.check(s)
        if ((s['version'],s['map'],s['keyframes'],s['seq'],s['mode'],s['loc'],s['odom'],s['map_status'])
                != ('V1.6.0-17',name,125,4,3,0,2,4) or s['fault'] or s['charging']
                or not 20<=s['battery']<=100):
            return 'changed'
        if s['speed']>.08 or abs(s['turn'])>.1:
            q.clear()
            continue
        if q and (not 0<=s['stamp']-q[-1]['stamp']<=.55
                  or math.hypot(s['x']-q[0]['x'],s['y']-q[0]['y'])>.055
                  or abs(math.remainder(s['yaw']-q[0]['yaw'],math.tau))>.035):
            q.clear()
        if not q or s['stamp']>q[-1]['stamp']:
            q.append(s)
        if len(q)>=11 and q[-1]['stamp']-q[0]['stamp']>=1:
            break
    else:
        return 'moving'
    graph(io.node)
    if blocked(io):
        return 'obstacle'
    m=io.get('slam',1.2)
    if ((m.current_map_name,m.operation_mode,m.map_status,m.loc_status)!=(name,3,4,0)
            or m.context!='Relocalization timeout'):
        return 'changed'
    req=SetSlamMode.Request(mode=3,request_reloc=True,map_name=name,client_id='lidu',client_req_id=time.time_ns())
    if not call(cli,req,6).accepted:
        return 'rejected'
    end=time.monotonic()+36
    active=False
    while time.monotonic()<end:
        time.sleep(.3)
        m=io.get('slam',1.4)
        if (m.current_map_name,m.operation_mode,m.map_status)!=(name,3,4):
            return 'changed'
        if m.loc_status==5:
            active=True
        if m.loc_status==3 and m.odom_status==2:
            return 'tracking'
        if m.loc_status==6 or (active and m.loc_status==0):
            return 'timeout'
    return 'unknown'

rclpy.init(args=[])
io=Inputs()
try:
    print('LIDU_RESULT '+run(io), flush=True)
finally:
    io.close()
    if rclpy.ok():
        rclpy.shutdown()
"""


def request():
    args=track.command("check",True)
    shell=shlex.split(args[-1])
    if shell[:2]!=["bash","-c"] or shell[2].count("exec flock")!=1:
        raise ValueError("机载检查版本不符")
    setup=shell[2].split("exec flock")[0]
    if track.PIN not in setup or track.APP_PIN not in setup:
        raise ValueError("机载校验配置缺失")
    args[-1]="bash -c "+shlex.quote(setup+"exec flock -n -E 73 .session timeout 78 python3 -Bu -")
    res=subprocess.run(args,input=HELPER,cwd=track.ROOT,capture_output=True,text=True,timeout=89)
    results=[l.split()[-1] for l in res.stdout.splitlines() if l.startswith("LIDU_RESULT ")]
    code=results[0] if res.returncode==0 and len(results)==1 else "unknown"
    messages=dict(tracking="机载跟踪已恢复，请重新进行赛前检查。",obstacle="前方有近障，未执行搜索。",
                  moving="未取得连续停稳数据。",timeout="V2 搜索超时，机载跟踪未恢复。",
                  rejected="设备拒绝了本次搜索。",unavailable="未发现机载定位服务。",
                  changed="地图或设备状态有变化，请重新核对。")
    return dict(ok=code=="tracking",message=messages.get(code,"无法核实搜索结果，请查看实时机载状态。"))
