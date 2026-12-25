"""Offline assessment. Never edits maps, trajectories, configuration or robot state."""
import math,sys,json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from field import save
from start_seek import reference
from line_fit import MAP,NAME,grid_cloud,cloud,move,metrics,solve
from line_review import sha,read
from trial_start import SITE
from saved_track import selected

def review(folder):
    pref,s=reference()
    cfg=selected("forward")
    grid=grid_cloud()
    assert sha(folder/'grid.png')==sha(MAP/'grid.png')==pref['hashes']['grid.png']
    origin=read(folder/'start.json'); after=read(folder/'after.json')
    for d in (origin,after):
        assert d["segment"]==origin["segment"] and d["log"]==origin["log"] and d["s"]["loc"]==3
        assert d["grid_meta"]==read(MAP/"grid.json")["grid_meta"]
    report=dict(map=NAME,grid_sha256=sha(MAP/'grid.png'),origin=origin['log'],segment=origin['segment'],
        recorded_seq=cfg["odom_seq"],live_seq=origin['s']['seq'],navigation=False,marker=s,original=cfg['recorded_start'],
        batches=[])
    all_poses=[]
    with np.load(SITE.with_suffix('.npz'),allow_pickle=False) as archive:
        original_cloud=archive["xyz_mm"].astype(float)*.001
    for side in 'AB':
        with np.load(folder/(side+'.npz'),allow_pickle=False) as f:
            meta=json.loads(str(f['meta']))
            assert str(f['frame'])=='base_link' and len(meta)==18
            scans=[f['f%02d'%i] for i in range(len(meta))]
        for i,row in enumerate(meta):
            a=row["state"]
            assert (a['loc'],a['seq'],a['mode'],a['map_status'],a['map'],a['keyframes'],a['odom'])==(3,report['live_seq'],3,4,NAME,125,2)
            assert (not i or 0<row['lidar_stamp']-meta[i-1]['lidar_stamp']<.55) and a['speed']<=.08 and abs(a['turn'])<=.08
            all_poses.append([a['x'],a['y'],math.degrees(a['yaw'])])
        pose=np.median(all_poses[-18:],axis=0)
        d=dict(side=side,count=len(meta),returns=sum(map(len,scans)),sha256=sha(folder/(side+'.npz')),pose=pose.tolist(),fits=[])
        def cells(pts,lo,hi):
            dist=np.linalg.norm(pts[:,:2],axis=1)
            return np.unique(np.rint(pts[(dist>.8)&(dist<15)&(pts[:,2]>=lo)&(pts[:,2]<=hi),:2]/.075).astype(int),axis=0)
        for lo,hi in [(0.06,1.23),(1.6,4.5)]:
            xy,c=np.unique(np.concatenate([cells(pts,lo,hi) for pts in scans]),axis=0,return_counts=True)
            p=xy[c>=3]*.075
            ref=cloud(pref['snapshot']+side,lo,hi,15)[0]
            alignments=[('reference',ref,pref['fit']),('marked_scan',cells(original_cloud,lo,hi)*.075,read(SITE)['pose'])]
            if lo<1:alignments.append(('grid',grid,[0.,0.,0.]))
            for what,q,anchor in alignments:
                if min(len(p),len(q))<150:continue
                peaks=solve(p,q,[0,0,0],radius=2.4,turn=30,step=1.5)
                score,v=peaks[0]
                target=[*move(v[None,:2],anchor)[0],anchor[2]+v[2]]
                res=dict(layer=lo,source=what,points=len(p),best=round(float(score),4),other=round(float(peaks[1][0]),4) if len(peaks)>1 else 0,
                         pose=[round(float(x),4) for x in target],diff_s=round(math.dist(target[:2],s[:2]),3),
                         diff_body=round(math.dist(target[:2],pose[:2]),3),diff_yaw=round(abs(pose[2]-target[2]),2),
                         hit20=float(metrics(cKDTree(q),p,v)[2]))
                d['fits'].append(res)
                print(side,res,flush=True)
        report['batches'].append(d)
    median=np.median(all_poses,axis=0)
    report.update(estimate=median.tolist(),samples=len(all_poses),spread_m=max(math.dist(p[:2],median[:2]) for p in all_poses),
        yaw_spread_deg=float(max(abs(p[2]-median[2]) for p in all_poses)),distance_m=math.dist(s[:2],median[:2]),angle_deg=float(median[2]-s[2]))
    print('Summary',{k:v for k,v in report.items() if k!='batches'})
    save(folder/'verification.json',report)
if __name__=='__main__':review(Path(sys.argv[1]))
