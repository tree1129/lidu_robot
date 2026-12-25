const {build,sample,report,hm}=require('./simulate.js'),data=require('./simulation-data.json');
const assert=require('node:assert/strict'),fs=require('node:fs'),plan=build(data);
const seen=[],log=[];let previous;
for(let i=0;i<=Math.ceil(plan.total*20);i++){
 const q=sample(plan,i/20);
 if(previous){assert(q.d>=previous.d-1e-7);assert(Math.hypot(q.x-previous.x,q.y-previous.y)<=.00901)}
 if(previous?.p!==q.p)seen.push(q.p.id);
 if(previous?.last!==q.last)log.push(q.last.id);
 previous=q;
}
assert.deepEqual(seen,data.points.map(p=>p.id));assert.deepEqual(log,Object.keys(data.events));
assert(previous.done&&previous.p.id==='END'&&previous.signs===5&&previous.photos===6&&previous.alerts===4);
assert(Math.abs(plan.d-130.686333)<.00001);
assert.equal(sample(plan,plan.events.find(p=>p.id==='ROAD').arrive+.1).detour,true);
assert.equal(sample(plan,plan.events.find(p=>p.id==='PASS').arrive+.1).detour,false);
assert.throws(()=>build(data,[1,0,0]));assert.throws(()=>build(data,[0,0,90]));assert.equal(build(data,[0,0,0]).events.length,15);
assert.equal(sample(plan,0).yaw.toFixed(3),data.start[2].toFixed(3));
for(const p of plan.events)assert(fs.statSync('voice/'+p.id+'.mp3').size>1024);
const out=report(plan);
fs.writeFileSync('模拟运行记录.json',JSON.stringify(out,null,2));
let line=plan.events.map(p=>[hm(p.arrive),p.id,p.name,p.d.toFixed(2),p.actions.join('、'),p.voice].join(','));
fs.writeFileSync('赛前流程表.csv','\uFEFF模拟到点时间,编号,点位,累计米数,模拟任务,播报文案\r\n'+line.join('\r\n')+'\r\n');
console.log('PASS',plan.d,plan.total,hm(plan.total),seen.length,log.join(' → '));console.log(line.join('\n'))
