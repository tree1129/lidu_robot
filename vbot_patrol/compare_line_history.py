"""Body-frame scan comparisons. Diagnostic only, with no pose injection or launch."""
import json,math,sys
from pathlib import Path
from datetime import datetime
import numpy as np
from line_fit import cloud,grid_cloud,move,solve,MAP,NAME,DATA
from line_review import read,sha
from start_seek import reference
from trial_start import SITE
from field import save
from saved_track import selected
def compare(folder):
    pref,s=reference()
    cfg=selected('forward')
    grid=grid_cloud()
    early=read(DATA/'start_marker.json')
    later=read(DATA/'start_check_1025.json')
    old=cfg['recorded_start']
    first=read(folder/'first.json')
    last=read(folder/'last.json')
    assert first['s']['map']==last['s']['map']==NAME
    for tag in 'AB':
        fn=f'line_{tag}.npz'
        assert sha(DATA/fn)==early['hashes'][fn]
    assert sha(MAP/'grid.png')==early['hashes']['grid.png']==pref['hashes']['grid.png']
    marks={'10:06':early['fit'],'10:25':later['diagnostic'],'11:27':s,'original':[old[k] for k in ('x','y','yaw')]}
    r=dict(map=NAME,archived_seq=cfg["odom_seq"],seq=first["s"]["seq"],grid_sha256=sha(MAP/'grid.png'),anchors=marks,
        sources=['start_marker.json','start_check_1025.json',SITE.name],launch=False,changed_start=False,location_source='offline-only',fits=[],batches=[])
    with np.load(SITE.with_suffix('.npz'),allow_pickle=False) as f:site=f['xyz_mm'].astype(float)*.001
    for tag in 'AB':
        with np.load(folder/(tag+'.npz'),allow_pickle=False) as f:
            meta=json.loads(str(f["meta"]))
            assert str(f["frame"])=='base_link' and len(meta)==18
            scans=[f['f%02d'%i] for i in range(len(meta))]
        for i,m in enumerate(meta):
            v=m['state']
            assert v['map']==NAME and v['seq']==r['seq'] and v['speed']<=.08 and abs(v['turn'])<=.08
            assert not i or 0<m['lidar_stamp']-meta[i-1]['lidar_stamp']<.55
        r['batches'].append(dict(name=tag,sha256=sha(folder/(tag+'.npz')),frames=len(scans),returns=sum(map(len,scans)),loc=list(set(m['state']['loc'] for m in meta)),t1=meta[0]['lidar_stamp'],t2=meta[-1]['lidar_stamp']))
        def vox(pts,low,high):
            dist=np.linalg.norm(pts[:,:2],axis=1)
            return np.unique(np.rint(pts[(dist>.8)&(dist<15)&(pts[:,2]>=low)&(pts[:,2]<=high),:2]/.075).astype(int),axis=0)
        for lo,hi in [(.06,1.23),(1.6,4.5)]:
            xy,c=np.unique(np.concatenate([vox(p,lo,hi) for p in scans]),axis=0,return_counts=True)
            cluster=xy[c>=3]*.075
            targets=[('10:06',cloud(tag,lo,hi,15)[0],early['fit']),('10:25',cloud('confirmed_1024'+tag,lo,hi,15)[0],later['diagnostic']),('11:27',vox(site,lo,hi)*.075,read(SITE)['pose'])]
            if lo<1:targets.append(('grid',grid,[0.,0.,0.]))
            for what,q,anchor in targets:
                peaks=solve(cluster,q,[0.,0.,0.],radius=2.5,turn=22.5,step=1.5)
                score,v=peaks[0]
                pos=[*move(v[None,:2],anchor)[0],anchor[2]+v[2]]
                res=dict(side=tag,target=what,layer=lo,points=len(cluster),best=round(float(score),4),
                         gap=round(float(score-peaks[1][0]),4) if len(peaks)>1 else None,
                         pose=[round(float(x),4) for x in pos],distance=round(math.dist(pos[:2],marks[what][:2]),4) if what!='grid' else None,
                         yaw_error=round(float(pos[2]-marks[what][2]),3) if what!='grid' else None)
                r["fits"].append(res)
                print(tag,lo,what,res['pose'],'d',res['distance'],'yaw',res['yaw_error'],'score',res['best'],'gap',res['gap'])
    r['medians']={}
    for label,p in marks.items():
        estimates=[x['pose'] for x in r['fits'] if x['target']==('grid' if label=='original' else label)]
        v=np.median(estimates,axis=0)
        r['medians'][label]=dict(position=v.tolist(),distance=round(math.dist(v[:2],p[:2]),3),angle=round(float(v[2]-p[2]),2))
    print(r["medians"])
    save(folder/'line-comparison.json',r)
if __name__=='__main__':compare(Path(sys.argv[1]))
