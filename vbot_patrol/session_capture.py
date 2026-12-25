from pathlib import Path
from saved_track import selected,command
import datetime,shlex,base64,subprocess,sys,json,hashlib
from site_survey import read_monitor
from trial_start import MAP_NAME
from field import save
import math
folder=Path('verification')/datetime.datetime.now().strftime('V2-session-%Y%m%d-%H%M%S')
folder.mkdir()
print(folder)
doc=read_monitor()
a=doc["s"]
print(a)
assert doc["imu"] and doc["tracking"] and doc['posture']=='站立' and not doc["interrupted"] and doc["system_ok"] and doc["age"]<1.6
assert (a["mode"],a["map_status"],a["map"],a["seq"],a["loc"],a["keyframes"],a["odom"]) == (3,4,MAP_NAME,0,3,125,2)
assert max(abs(a["x"]),abs(a["y"]))<3 and a['speed']<.08 and abs(a['turn'])<.08
raw=Path('survey-log')/Path(doc["log"]).parent/f'grid-{doc["segment"]:03d}.png'
assert raw.read_bytes()==(Path("maps")/MAP_NAME/"grid.png").read_bytes() and doc['grid_age']<12
save(folder/"start.json",{k:v for k,v in doc.items() if k!='trail'})
save(folder/"grid.png",raw.read_bytes())
cmd=command("check",True)
setup=shlex.split(cmd[-1])[2].split('exec flock')[0]
cmd[-1]="bash -c "+shlex.quote(setup+"exec flock -n -E 73 .session timeout 65 python3 -Bu -")
code=Path("line_capture.py").read_text().split("def main(")[0].replace('or s["fault"]','or s["loc"]!=3 or s["keyframes"]!=125 or s["fault"]')
code+="""
rclpy.init(args=[])
robot=Inputs()
try:
    robot.wait_ready()
    for _ in range(2):
        sample(robot, %r, 0, %r)
finally:
    robot.close()
    if rclpy.ok():rclpy.shutdown()
"""%(MAP_NAME,dict(x=a["x"],y=a["y"],yaw=math.degrees(a["yaw"])))
r=subprocess.run(cmd,input=code.encode(),stdout=subprocess.PIPE,timeout=78)
lines=[l[6:] for l in r.stdout.splitlines() if l.startswith(b'CLOUD ')]
for label,b in zip("AB",lines):
 p=folder/(label+'.npz');p.write_bytes(base64.b64decode(b,validate=True));print(p,p.stat().st_size,hashlib.sha256(p.read_bytes()).hexdigest())
doc=read_monitor()
save(folder/"after.json",{k:v for k,v in doc.items() if k!='trail'})
print(doc["s"])
assert r.returncode==0 and len(lines)==2

