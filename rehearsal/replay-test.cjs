const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const page=fs.readFileSync('丽都V2全程模拟.html','utf8');
const js=page.split('<script>')[1].split('</script>')[0];
const N=()=>({children:[],firstChild:{},hidden:true,scrollTop:0,clientHeight:200,getBoundingClientRect(){return {top:0}},setAttribute(k,v){this[k]=String(v)},querySelectorAll(){return Array.from({length:15},N)}});
const els=Object.fromEntries([...page.matchAll(/id="([^"]+)"/g)].map(m=>[m[1],N()]));
els.list.children=Array.from({length:15},N);els.legs.children=Array.from({length:4},N);
const notes=[];let clock=0,raf;
const context={location:{hash:''},document:{getElementById:id=>els[id]},requestAnimationFrame:f=>{raf=f},performance:{now:()=>clock},Audio:class{pause(){} play(){notes.push(this.src);return Promise.resolve()}}};
vm.runInNewContext(js,context);els.speed.value=30;
assert.equal(els.play.textContent,'开始模拟');
function play(){
 els.play.onclick();let count=0;
 for(let f=0;f<2000;f++){clock+=1000/60;raf(clock);if(els.phase.textContent==='电脑播报中'){vm.runInNewContext('audio.onended()',context);count++}if(els.phase.textContent==='全程结束')break}
 assert.equal(els.signs.textContent,5);assert.equal(els.photos.textContent,6);assert.equal(els.warnings.textContent,4);assert.equal(els.frameText.textContent,'路径点 47 / 47');
 console.log(els.phase.textContent, els.frameText.textContent,els.current.textContent,els.signs.textContent,els.photos.textContent,els.warnings.textContent,'voice',count)
}
play();els.reset.onclick();els.edit.onclick();['x','y','yaw'].forEach(k=>els[k].valueAsNumber=0);els.apply.onclick();els.voice.checked=true;play();assert.equal(notes.length,15);assert(new Set(notes).size===15);els.voice.checked=false;
els.reset.onclick();els.list.children[7].onclick();assert.equal(els.stop.textContent,'异常火源');els.list.children[8].onclick();assert.equal(els.stop.textContent,'道路障碍');els.reset.onclick();assert.equal(els.signs.textContent,0);
