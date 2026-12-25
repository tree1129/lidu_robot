"use strict";
const photos=new Set(['BIN1','BIKE','FIRE','ROAD','BIN2','GREEN']);
const warnings=new Set(['FIRE','ROAD','BIN2','GREEN']);
const sign=id=>/^P[1-5]$/.test(id);
const turn=a=>((a+180)%360+360)%360-180;
const hm=t=>[Math.floor(t/60),Math.floor(t%60)].map(k=>String(k).padStart(2,'0')).join(':');
function build(data,initial=data.start) {
  if(!Array.isArray(initial)||initial.length!==3||!initial.every(Number.isFinite))throw Error('请填入起点坐标和朝向。');
  const diff=Math.hypot(initial[0]-data.start[0],initial[1]-data.start[1]);
  const angle=Math.abs(turn(initial[2]-data.start[2]));
  if(diff>data.radius+1e-9||angle>15+1e-9)throw Error('模拟点离 S '+diff.toFixed(2)+' 米，朝向差 '+angle.toFixed(1)+'°。请在 0.50 米、15° 内设置。');
  let t=0,d=0,pts=[],events=[];
  for(const [i,org] of data.points.entries()){
    const p={...org,i}, last=pts[i-1];
    if(!i)[p.x,p.y]=initial;
    if(last){
      let length=Math.hypot(p.x-last.x,p.y-last.y);
      if(!(length>0&&length<=25))throw Error('路径段无效 '+p.id);
      d+=length;t+=length/data.speed;
      last.bearing=Math.atan2(p.y-last.y,p.x-last.x)*180/Math.PI
    }
    p.d=d;p.arrive=t;
    if(data.events[p.id]){
      [p.name,p.type,p.voice,p.dwell]=data.events[p.id];t+=p.dwell;
      p.sign=sign(p.id);p.photo=photos.has(p.id);p.alert=warnings.has(p.id);
      p.actions=['到点',...(p.sign?['模拟签到']:[]),...(p.photo?['模拟拍照']:[]),...(p.id==='ROAD'?['预设障碍物','进入绕行段']:[]),...(p.id==='PASS'?['通过绕行点']:[]),...(p.alert?['模拟告警']:[]),'播报提示'];
      events.push(p)
    }
    p.depart=t;pts.push(p);
  }
  const order=events.map(p=>p.id).join('/');
  if(pts.length!==47||new Set(pts.map(p=>p.id)).size!==47||order!=='S/R1/P1/P2/BIN1/BIKE/P3/FIRE/ROAD/PASS/P4/BIN2/GREEN/P5/END')throw Error('五点首程顺序未通过校验');
  pts.at(-1).bearing=pts.at(-2).bearing;
  return {pts,events,d,total:t,initial:[...initial],speed:data.speed,map:data.map}
}
function sample(plan,time){
  const t=Math.max(0,Math.min(plan.total,time)),p=plan.pts.filter(q=>q.arrive<=t).at(-1),b=plan.pts[p.i+1]||p;
  const arrived=plan.events.filter(q=>q.arrive<=t);
  const waiting=t<p.depart,done=t>=plan.total;
  const f=b===p||waiting?0:Math.max(0,Math.min(1,(t-p.depart)/(b.arrive-p.depart)));
  const prev=plan.pts[p.i-1],orig=prev?prev.bearing:plan.initial[2];
  const yaw=turn(orig+turn(p.bearing-orig)*Math.min(1,Math.max(0,(t-p.arrive)/(p.dwell||.6))));
  return {t,p,done,waiting,x:p.x+f*(b.x-p.x),y:p.y+f*(b.y-p.y),yaw,d:p.d+(b.d-p.d)*f,arrived,
    signs:arrived.filter(q=>q.sign).length,photos:arrived.filter(q=>q.photo).length,alerts:arrived.filter(q=>q.alert).length,
    next:plan.events[arrived.length],last:arrived.at(-1),detour:arrived.some(q=>q.id==='ROAD')&&!arrived.some(q=>q.id==='PASS')};
}
function report(plan,until=plan.total){
 const q=sample(plan,until);
 return {mode:'离线运动学模拟，所有任务均为预设事件，未连接真机',map:plan.map,start:plan.initial,speed_mps:plan.speed,elapsed_s:q.t,route_m:q.d,
  complete:q.done,visited:q.p.i+1,checkins:q.signs,simulated_photos:q.photos,simulated_alerts:q.alerts,
  nodes:plan.pts.slice(0,q.p.i+1).map(p=>({id:p.id,x:p.x,y:p.y,arrival_s:p.arrive,mileage_m:p.d,actions:p.actions||[],text:p.voice||''}))};
}
if(typeof module!=='undefined')module.exports={build,sample,report,hm};
