"""Read-only body scans, never a substitute for global localization."""
import base64,json,math,time,sys,subprocess
from pathlib import Path
from cloud_start import receive,open_link,ROOT,MAP,NAME,sha
from site_survey import read_monitor
from field import save
import numpy as np

def check():
    d=read_monitor()
    s=d['s']
    assert d['age']<1.5 and d['tracking'] and d['imu'] and d['system_ok'] and not d['interrupted']
    assert d['posture']=='站立' and d['stable'] and s['map']==NAME and s["seq"]==0 and s['mode']==3 and s['keyframes']==125
    p=ROOT/'survey-log'/Path(d["log"]).parent/f'grid-{d["segment"]:03d}.png'
    assert p.read_bytes()==(MAP/'grid.png').read_bytes()
    return {k:v for k,v in d.items() if k!='trail'}

def take(folder):
    a=check()
    folder.mkdir(parents=True)
    save(folder/'first.json',a)
    proc=open_link(base64.b64encode((ROOT/"cloud_feed.py").read_bytes())+b"\n")
    try:
        assert receive(proc)==b'READY'
        end=time.monotonic()+31
        burst=[];last=0;anchor=None
        while time.monotonic()<end and len(burst)<36:
            t=time.monotonic()
            proc.stdin.write(b'scan\n');proc.stdin.flush()
            x=receive(proc)
            if x==b'SKIP':
                time.sleep(.05);continue
            h,b=x.rsplit(b' ',1)
            s=json.loads(h)
            assert (s['mode'],s['map_status'],s['map'],s['seq'],s['odom'],s['keyframes'],s['version'])==(3,4,NAME,0,2,125,'V1.6.0-17')
            assert not s['charging'] and not s['fault'] and s['speed']<=.18 and abs(s["turn"])<=.10
            if s['speed']>.08 or abs(s['turn'])>.08 or time.monotonic()-t+s['scan_age']>.85:continue
            if not 0<s['scan_time']-last<.55 or (anchor and anchor["loc"]!=s["loc"]):
                burst=[]
                anchor=s
            assert abs(math.remainder(s["yaw"]-anchor["yaw"],2*math.pi))<.06 and math.dist((s["x"],s["y"]),(anchor["x"],anchor["y"]))<.09
            points=np.frombuffer(base64.b64decode(b,validate=True),dtype="<i2").reshape(-1,3).astype('f')*.001
            last=s['scan_time']
            burst.append((s,points))
            time.sleep(.075)
        assert len(burst)==36
        z=check()
        assert (z['segment'],z['log'])==(a['segment'],a['log'])
        for label,group in [('A',burst[:18]),('B',burst[18:])]:
            meta=[dict(state=s,lidar_stamp=s["scan_time"],points=len(p)) for s,p in group]
            np.savez_compressed(folder/(label+'.npz'),frame='base_link',meta=json.dumps(meta),**{f'f{i:02d}':p for i,(_,p) in enumerate(group)})
            print(label,len(meta),{r["state"]["loc"] for r in meta},sum(r["points"] for r in meta),meta[0]["lidar_stamp"],meta[-1]["lidar_stamp"])
        save(folder/'last.json',z)
    finally:
        proc.stdin.close()
        try:proc.wait(4)
        except subprocess.TimeoutExpired:proc.terminate()
if __name__=='__main__':take(Path(sys.argv[1]))
