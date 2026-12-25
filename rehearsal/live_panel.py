"""Serve-only telemetry layer. The standalone rehearsal stays offline."""
CSS = """
.live{padding:14px 19px;margin-bottom:16px;border-top:3px solid #087665}
.live .row{flex-wrap:wrap;gap:8px 16px}
.live a{color:#036959;font-weight:650;text-underline-offset:3px}
.liveGrid{margin:10px 0;display:grid;grid-template-columns:1fr 1.1fr 1.25fr 1.1fr;gap:8px}
.liveGrid>div{background:#f2f7f4;border-radius:10px;padding:9px 13px;min-width:0}
.liveGrid b,.liveGrid small{display:block;overflow-wrap:anywhere}
.liveGrid b{font-size:17px;margin-top:2px}
.liveGrid small,.live .muted{font-size:13px}
.live .ok{color:#006b57}.live .wait{color:#905318}
#linkState[data-good="no"]{background:#ffeedb;color:#8d4508}
#linkState[data-good="no"]:before{background:currentColor}
.machineKey{display:inline-block;background:#ff73ba;border:1px solid #ad2c72;border-radius:50%;width:11px;height:11px;margin-right:5px}
.live .footline{border-top:1px solid #e4eee9;padding-top:8px;overflow-wrap:anywhere}
@media(max-width:990px){.liveGrid{grid-template-columns:1fr 1fr}.live{padding:12px;margin-bottom:12px}.liveGrid>div{padding:8px 10px}.liveGrid b{font-size:15px}}
@media(max-width:590px){.live .muted,.liveGrid small{font-size:12px}.live .row{gap:4px 8px}.live a{font-size:13px}}
"""
PANEL = """
<section class="live" aria-label="大头真机数据">
<div class="row"><h2>大头 · 真机监看</h2><a href="http://127.0.0.1:8798/" target="_blank" rel="noopener">比赛启动台与照片 ↗</a></div>
<div class="liveGrid">
<div><small>电量与姿态</small><b id="livePower">—</b></div>
<div><small>机载地图与定位</small><b id="liveMap">—</b></div>
<div><small>到点监听</small><b id="liveListener">—</b></div>
<div><small>实到 / 播完 / 已存照片</small><b id="liveCount">— / — / —</b></div>
</div>
<div class="row"><span id="liveReason" role="status">读取真机状态…</span><span id="liveRecent" class="muted"></span></div>
<div class="row footline" style="margin-top:8px"><span id="liveGap" class="wait">正在复核保存的 S 点</span><a href="http://127.0.0.1:8797/" target="_blank" rel="noopener">查看起点点云 ↗</a></div>
<div class="row muted" style="margin-top:4px"><span><i class="machineKey"></i><span id="livePose">尚无真机位置</span></span><span>白色机器狗为模拟。播放、拖动和复位只改变回放。</span></div>
</section>
"""
MARKER = """
<g id="realDog" display="none" pointer-events="none" aria-label="真机位置">
<circle r="23" fill="none" stroke="#ff73ba" stroke-width="3" stroke-dasharray="5 4"/>
<path id="realHeading" d="M-10-12L17 0 -10 12 -6 0Z" fill="#ff73ba" stroke="#351530" stroke-width="2.8" stroke-linejoin="round"/>
<text x="0" y="-31" text-anchor="middle" font-size="19" font-weight="700" fill="#ff9ad1" stroke="#112936" stroke-width="5" paint-order="stroke">真机</text>
</g>
"""
SCRIPT = """
<script>
(()=>{
 'use strict';
 const text=(id,value)=>{$(id).textContent=value};
 const hide=()=>{$('realDog').setAttribute('display','none')};
 let expires=0;
 function renderMachine(s,delay){
  hide();
  const m=s.machine||{},p=m.pose,a=s.arrival;
  const age=Number.isFinite(s.age)&&s.age>=0?s.age+delay:Infinity;
  const online=s.online===true&&age<1.7;
  expires=online?performance.now()+1000*(1.7-age):0;
  const valid=online&&m.valid===true&&m.map===data.map&&m.loc===3&&Array.isArray(p)&&p.length===3&&p.every(Number.isFinite);
  $('linkState').dataset.good=online?'yes':'no';
  text('linkState',online?'真机在线 · '+age.toFixed(1)+' 秒前':'真机数据中断');
  text('livePower',online?(Number.isFinite(s.battery)?s.battery+'%':'—')+' · '+(s.posture||'未知'):'—');
  text('liveMap',!online?'等待机载数据':valid?'V2 · 已定位':m.map!==data.map?(m.map?'非 V2 地图':'未加载地图'):'V2 · 未定位');
  $('liveMap').className=valid?'ok':'wait';
  const ready=valid&&a?.running===true&&a.ready===true;
  text('liveListener',!a?'状态未知':!a.running?(a.round?'已暂停':'未开启'):!ready?'等待就绪':a.nearest&&Number.isFinite(a.distance)?'距 '+(label[a.nearest]?.[0]||a.nearest)+' '+a.distance.toFixed(2)+' m':'监听中');
  $('liveListener').className=ready?'ok':'wait';
  const events=Array.isArray(a?.events)?a.events:null,recent=events?.at(-1);
  text('liveCount',events?[events.length,events.filter(e=>e.voice==='播放完成').length,events.filter(e=>e.photo==='已保存').length].join(' / '):'— / — / —');
  text('liveReason',!online?'真机数据不可用，已隐藏位置。':a?.reason||(ready?'正在监听真实到点事件。':'请在比赛启动台查看监听状态。'));
  text('liveRecent',recent?'最近到点 · '+(label[recent.id]?.[0]||recent.id)+' · '+recent.voice+' · '+recent.photo:events?'本轮暂无到点记录':'');
  text('livePose','真机位置待确认');
  text('liveGap','没有有效真机位姿，暂停起点复核');
  if(!valid)return;
  const gap=Math.hypot(p[0]-data.start[0],p[1]-data.start[1]),ang=Math.abs((p[2]-data.start[2]+540)%360-180);
  const current=m.seq===data.seq;
  text('liveGap','距保存起点 '+gap.toFixed(2)+' m / 0.50 m　朝向差 '+ang.toFixed(1)+'° / 15°　会话 '+m.seq+' / 实测 '+data.seq+(gap>.5||ang>15||!current?'　· 发车条件未满足':'　· 仍须赛前检查'));
  const x=mapX(p[0]),y=mapY(p[1]),inside=x>=0&&x<=1020&&y>=0&&y<=490;
  text('livePose',(inside?'真机':'真机在图外')+' · X '+p[0].toFixed(2)+' m · Y '+p[1].toFixed(2)+' m · '+p[2].toFixed(1)+'°');
  if(!inside)return;
  $('realDog').setAttribute('transform','translate('+x+' '+y+')');
  $('realHeading').setAttribute('transform','rotate('+(-p[2])+')');
  $('realDog').setAttribute('display','inline');
 }
 async function poll(){
  const start=performance.now();
  try{
   const r=await fetch('/live',{method:'GET',cache:'no-store',redirect:'error',signal:AbortSignal.timeout(1800)});
   if(!r.ok)throw Error();
   const state=await r.json();
   renderMachine(state,(performance.now()-start)/1000);
  }catch{renderMachine({},0)}
  setTimeout(poll,Math.max(100,700-(performance.now()-start)));
 }
 function expire(){if(expires&&performance.now()>=expires)renderMachine({},0)}
 setInterval(expire,100);document.addEventListener('visibilitychange',expire);
 poll();
})();
</script>
"""


def attach(html: str) -> str:
    """Extend only the in-memory response of the known V2 replay template."""
    replacements = [
        ("connect-src 'none'", "connect-src 'self'"),
        ("</style>", CSS + "</style>"),
        ("<title>丽都巡检 · 大头全程模拟</title>", "<title>丽都巡检 · 真机监看与全程模拟</title>"),
        ("<h1>丽都巡检 · 全程模拟</h1>", "<h1>丽都巡检 · 真机与模拟</h1>"),
        ('<span class="badge">离线演练 · 真机未连接</span></header>',
         '<span class="badge" id="linkState" data-good="no">连接真机监看…</span></header>' + PANEL),
        ("</svg></div>\n<div class=\"stats\">", MARKER + '</svg></div>\n<div class="stats">'),
        ("<h2>路线回放</h2>", "<h2>模拟回放</h2>"),
        ("<h2>任务提示</h2>", "<h2>模拟任务提示</h2>"),
        ("<h2>到点顺序</h2>", "<h2>模拟到点顺序</h2>"),
        ('id="reset">复位', 'id="reset">模拟复位'),
        ("画面为路径示意，拍照、告警、签到和绕行均为预设事件。未调用真机摄像头、导航或比赛上报接口。",
         "模拟路线中的拍照、告警、签到和绕行为预设事件。真机监看只读取比赛台数据，回放不会触发真机动作或签到。"),
        ("if(location.hash==='#run')$('play').onclick();", ""),
        ("</script></html>", "</script>" + SCRIPT + "</html>"),
    ]
    for old,new in replacements:
        if html.count(old) != 1:
            raise ValueError("全程模拟模板不匹配 " + old[:35])
        html = html.replace(old,new,1)
    return html
