from PIL import Image,ImageDraw,ImageFont
import numpy as np, json,math,subprocess as sp
from pathlib import Path
from functools import lru_cache
d=json.loads(Path("模拟运行记录.json").read_text());nodes=d['nodes']
events=json.loads(Path("simulation-data.json").read_text())['events']
frames=[];rate=24;speedup=34;audio=bytearray()
for i,n in enumerate(nodes):
    if i:
        last=nodes[i-1]
        start=last['arrival_s']+events.get(last['id'],[0])[-1]
        T=n['arrival_s']-start
        count=max(2,round(T*rate/speedup))
        for k in range(count):frames.append([start+T*k/count,i-1,'walk'])
    if n['id'] in events:
        a=sp.check_output(['ffmpeg','-v','error','-i','voice/'+n['id']+'.mp3','-f','s16le','-ac','1','-ar','24000','-'])
        pos=len(frames)*2000+3000
        audio+=bytes(pos-len(audio))+a
        count=math.ceil((len(a)/48000+(.95 if n['id']=='END' else .36))*rate)
        for k in range(count):frames.append([n['arrival_s']+events[n['id']][3]*k/max(1,count-1),i,'hold'])
frames.extend([frames[-1]]*30)
print('frames',len(frames),round(len(frames)/rate,2),flush=True)
audio+=bytes(2000*len(frames)-len(audio))
Path("narration.pcm").write_bytes(audio)
Path('frames.json').write_text(json.dumps(frames))
js="""const {sample,build}=require('./simulate.js'),p=build(require('./simulation-data.json')),fs=require('fs');const f=require('./frames.json').map(([t,i,a])=>{let q=sample(p,t);return [q.x,q.y,q.yaw,q.signs,q.photos,q.alerts,q.last.id,q.next?.id,q.d,q.done]});fs.writeFileSync('path.json',JSON.stringify(f))"""
sp.run(['node','-e',js],check=True)
path=json.loads(Path('path.json').read_text())
assert path[-1][-1] and path[-1][3:6]==[5,6,4]
W,H=1280,720
@lru_cache(60)
def font(sz,b=False):
    return ImageFont.truetype('/System/Library/Fonts/STHeiti '+('Medium' if b else 'Light')+'.ttc',sz)
def txt(draw,x,y,s,sz=22,c='#deeff1',b=False,anchor='mm'):
    draw.text((x,y),str(s),anchor=anchor,font=font(sz,b),fill=c)
def coord(x,y):return round(1027+10.75*x),round(271-10.75*y)
points=[coord(n['x'],n['y']) for n in nodes]
base=Image.new('RGB',(W,H),'#0b202b');g=ImageDraw.Draw(base)
g.rounded_rectangle((26,90,1254,566),22,'#11323e')
for x in range(50,1250,54):g.line((x,95,x,563),'#1d414c')
for y in range(120,565,54):g.line((29,y,1251,y),'#1d414c')
txt(g,38,46,'丽都巡检   /   大头',34,'#ffffff',True,'lm');txt(g,373,49,'V2   首程实测路线',22,'#afc6c9',False,'lm')
g.rounded_rectangle((1002,22,1250,69),22,'#164842');txt(g,1126,46,'离线模拟  ·  未连接真机',20,'#9df5d5',True)
g.line(points,'#325562',width=27,joint='curve');g.line(points,'#97b2b7',width=4,joint='curve')
labels={'S':('起点 S',-42,-39),'R1':('坡底',58,-4),'P1':('P1',0,52),'P2':('P2',0,48),'BIN1':('垃圾桶 1',-2,-46),'BIKE':('自行车',-2,-46),'P3':('P3',0,47),'FIRE':('异常火源',15,-46),'ROAD':('道路障碍',-22,-64),'PASS':('绕行',-7,55),'P4':('P4',0,49),'BIN2':('垃圾桶 2',-84,0),'GREEN':('绿化异物',-84,0),'P5':('P5',-50,1),'END':('终点',57,-7)}
for i,n in enumerate(nodes):
    if n['id'] not in labels:continue
    key=n['id'];s,dx,dy=labels[key];x,y=points[i];photo=key in ['BIN1','BIKE','FIRE','ROAD','GREEN','BIN2']
    col='#ffc074' if photo else '#b3daff' if key.startswith('P') and key!='PASS' else '#eeffff'
    txt(g,x+dx,y+dy,s,23,col,True)
    if photo:g.polygon([(x-13,y),(x,y-13),(x+13,y),(x,y+13)],fill=col)
    else:g.ellipse((x-10,y-10,x+10,y+10),col)
g.rounded_rectangle((365,144,887,332),20,'#0c252e',outline='#30505b',width=2)
for x,s in [(455,'模拟签到'),(626,'模拟拍照'),(797,'模拟告警')]:txt(g,x,241,s,20,'#a5bfc2')
txt(g,42,635,'任务提示',20,'#9bc3c3',True,'lm')
txt(g,1235,608,'模拟用时     /     12:59',19,'#92b5bd',False,'rm')
def dog(a,phase):
    im=Image.new('RGBA',(100,100));r=ImageDraw.Draw(im)
    r.ellipse((12,12,88,88),(48,228,187,48),outline='#59edc6',width=2)
    for x in (30,56):
        for y in (25,61):
            i=int(phase*(1 if (x==30)==(y==25) else -1))
            r.rounded_rectangle((x+i,y,x+14+i,y+14),4,'#e7f2f4','#0b202b',2)
    r.rounded_rectangle((23,35,69,65),9,'#f3fcfd','#14292f',2)
    r.rounded_rectangle((31,41,53,59),5,'#077463')
    r.rounded_rectangle((60,38,79,62),6,'#123345','#e9f8f4',2)
    r.line((73,43,73,57),'#40ffda',3)
    r.polygon([(83,40),(97,50),(83,60)],'#54eec4')
    return im.rotate(a,resample=Image.Resampling.BICUBIC)
proc=sp.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-s','1280x720','-r',str(rate),'-pix_fmt','rgb24','-i','-','-f','s16le','-ar','24000','-ac','1','-i','narration.pcm','-c:v','libx264','-preset','veryfast','-crf','19','-pix_fmt','yuv420p','-c:a','aac','-b:a','80k','-movflags','+faststart','丽都V2全程演练.mp4'],stdin=sp.PIPE)
for j,((time,i,act),(x,y,yaw,c,ph,al,last,nxt,m,done)) in enumerate(zip(frames,path)):
    im=base.copy();g=ImageDraw.Draw(im);u,v=coord(x,y)
    if i>0 or act=='walk':g.line(points[:i+1]+[(u,v)],'#3bdebd',width=6,joint='curve')
    for k in range(i+1):
        if nodes[k]['id'] in labels:
            xx,yy=points[k];g.ellipse((xx-4,yy-4,xx+4,yy+4),'#0c2a36')
    marker=dog(yaw,0 if act=='hold' else 4*math.sin(j*.79))
    im.paste(marker,(u-50,v-50),marker)
    title='已到终点  ·  模拟完成' if done else '到达  ·  '+events[last][0] if act=='hold' else '正在绕行  →  绕行点' if last=='ROAD' else '下一站  ·  '+events[nxt][0]
    txt(g,626,187,title,31,'#72efd2',True)
    for xx,val,num in [(455,c,5),(626,ph,6),(797,al,4)]:txt(g,xx,286,str(val)+' / '+str(num),32,'#eefeff',True)
    s=events[last][2] if act=='hold' else '沿 V2 实测路线行进   ·   已走 %.1f / 130.7 米'%(m)
    txt(g,157,634,s,27,'#ffd396' if act=='hold' and last in ('FIRE','ROAD','BIN2','GREEN') else '#fbffff',True,'lm')
    txt(g,1235,650,'%02d:%02d'%(time//60,time%60),33,'#6cf5ca',True,'rm')
    g.rounded_rectangle((42,684,1235,694),5,'#2b4752')
    g.rounded_rectangle((42,684,52+1183*min(1,time/d['elapsed_s']),694),5,'#51e5bf')
    proc.stdin.write(im.tobytes())
proc.stdin.close();assert proc.wait()==0
