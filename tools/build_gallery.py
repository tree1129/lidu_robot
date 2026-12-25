"""Rebuild the local, read-only field gallery from the published CSVs and receipts."""
import csv
import json
from pathlib import Path

FIELD = Path(__file__).resolve().parents[1] / 'field'


def records():
    for period in ('morning', 'afternoon'):
        with (FIELD / (period + '.csv')).open(encoding='utf-8-sig', newline='') as f:
            for row in csv.DictReader(f):
                am = period == 'morning'
                name = row['原图文件' if am else '照片文件']
                if not name or not name.endswith('.jpg') or Path(name).name != name:
                    continue
                image = FIELD / 'photos' / period / name
                if not image.is_file() or image.is_symlink():
                    continue
                item = dict(period=period, photo=image.relative_to(FIELD).as_posix())
                if am:
                    item.update(time=row['拍摄时间（北京时间）'], title=row['观察区域'],
                                point=row['实测点编号'], speech='', note='建图采样，未关联语音回执。')
                    receipt = image.with_suffix('.voice.json')
                    if receipt.is_file():
                        data = json.loads(receipt.read_text(encoding='utf-8'))
                        if (data['photo'] != name or data['voice'] != '播放完成'
                                or data['speech'] != row['操作员请求的机载语音']
                                or not row['播放完成时间']):
                            raise ValueError('回执与照片索引不符 ' + name)
                        item.update(speech=data['speech'], note=row['播放完成时间'] + '  机载播放完成',
                                    receipt=receipt.relative_to(FIELD).as_posix())
                else:
                    item.update(time=row['文件记录时间（北京时间）'], title=row['操作标签'] if row['按键'] else '独立拍照',
                                point=row['点位编号'], speech=row['对应固定文案（无逐张播放回执）'],
                                note='点位键对应文案，未保存本次播放回执。' if row['按键'] else '只拍照，未触发播报。')
                    if '需复核' in row['复核提示']:
                        item['warning'] = row['复核提示']
                yield item


PAGE = r"""<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; img-src 'self' file:; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'none'; base-uri 'none'">
<title>丽都巡检 · 现场相册</title>
<style>
*{box-sizing:border-box}body{margin:0;color:#182f30;background:#f3f5f1;font:15px/1.55 system-ui,"PingFang SC",sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1170px;margin:auto;padding:26px 4vw}header,.tools,nav,.caption,.action{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
header,.tools{justify-content:space-between}h1,h2,p{margin:0}h1{font-size:clamp(24px,3vw,32px);letter-spacing:-.03em}h2{font-size:20px}
small,footer,.meta,#note{font-size:13px;color:#536c6a}.brand{font-size:13px;color:#006f64;font-weight:700;letter-spacing:.1em}
button,a{font:inherit;color:#00665c}button{border:1px solid #cedbd6;background:white;border-radius:8px;cursor:pointer;padding:7px 13px;font-size:14px;font-weight:600}
button:hover:not(:disabled){border-color:#007970}button:focus-visible,a:focus-visible{outline:3px solid #d99309;outline-offset:1px}
button:disabled{cursor:default;opacity:.5}button[aria-pressed=true],#speak:not(:disabled){background:#006b60;color:#fff;border-color:#006b60}
.tools{padding:17px 0}nav{gap:6px}.viewer{display:grid;grid-template-columns:minmax(0,1fr) 282px;gap:16px;align-items:start}
article,aside{background:white;border:1px solid #d7e1dc;border-radius:14px;overflow:hidden}
#hero{display:block;width:100%;aspect-ratio:16/9;object-fit:contain;background:#132726;color:#fff}section{padding:16px 19px 18px}
time,#count{font-family:ui-monospace,monospace;font-size:14px}#point{font:bold 13px ui-monospace,monospace;padding:5px 8px;background:#e4f2ec;border-radius:5px;color:#00665c}
#original{margin-left:auto;font-size:13px}#text{font-size:18px;margin:12px 0 6px}#warning{font-size:14px;color:#8d4308;background:#fff1d8;padding:7px 10px;margin:10px 0;border-radius:6px}
.action{margin-top:12px}#receipt{font-size:13px}#list{padding:6px;max-height:min(70vh,630px);overflow:auto}
#list button{display:flex;align-items:center;width:100%;gap:12px;text-align:left;border-color:transparent;padding:8px;color:inherit}
#list img{width:83px;aspect-ratio:16/9;border-radius:5px;object-fit:cover}#list small{display:block;font-weight:400}
#list button[aria-current=true]{background:#e1f2eb;color:#005950}#list button:hover{border-color:#b5d2cb}
footer{margin:16px 0} [hidden]{display:none!important}
@media(max-width:820px){.viewer{grid-template-columns:1fr}main{padding:17px 3vw}#list{display:flex;max-height:none}#list button{display:block;flex:none;width:128px}#list img{width:100%}section{padding:12px}.tools{padding:12px 0}header{gap:3px}button{padding:7px 10px}.caption{gap:6px}h2{font-size:18px}#text{font-size:16px}}
</style>
<main>
<header><div><div class="brand">BSD 动力　/　VBOT 大头</div><h1>丽都巡检 · 现场相册</h1></div><span class="meta">2026 年 12 月 25 日　北京时间</span></header>
<div class="tools">
<nav id="filters" aria-label="按时段筛选"><button data-period="all">全部</button><button data-period="morning">上午建图</button><button data-period="afternoon">下午现场</button></nav>
<nav aria-label="切换照片"><button id="prev">← 上一张</button><span id="count" aria-live="polite"></span><button id="next">下一张 →</button></nav></div>
<div class="viewer">
<article><img id="hero" alt="现场照片">
<section aria-live="polite"><div class="caption"><time id="time"></time><span id="point"></span><h2 id="title"></h2><a id="original" target="_blank" rel="noopener">查看大图 ↗</a></div>
<p id="warning" hidden></p><p id="text"></p><span id="note"></span> <a id="receipt" target="_blank" rel="noopener" hidden>查看回执</a>
<div class="action"><button id="speak" disabled>试听文案</button><small id="status"></small></div></section></article>
<aside id="list" aria-label="照片时间线"></aside>
</div>
<footer>上午记录来自建图采样，下午点位标签由现场人员选择。标签不代表自动识别结果或签到成功。可用键盘左右键切换照片。<br>试听仅使用本机中文合成语音，非现场录音。此页不连接机器人。</footer>
</main>
<script>
const records = __DATA__;
const $ = id => document.getElementById(id);
const engine = window.speechSynthesis;
let selected = [], index = 0, playing = null;
function set(id,value){$(id).textContent = value}
function localVoice(){
  return engine?.getVoices().find(v => v.localService && /^(zh[-_]?(CN|Hans)|cmn|zh$)/i.test(v.lang));
}
function updateVoice(){
  const hasText = Boolean(selected[index]?.speech), voice = localVoice();
  $('speak').disabled = !hasText || !voice;
  set('speak', playing ? '停止试听' : '试听文案');
  set('status', !hasText ? '本张没有可试听的文案。' : !voice ? '未检测到本机中文语音，可阅读上方文案。' : '本机合成语音 · 非现场录音');
}
function stop(){
  if(playing){playing=null;engine.cancel()}
  updateVoice();
}
$('speak').onclick = () => {
  if(playing) return stop();
  const voice=localVoice(), text=selected[index]?.speech;
  if(!voice || !text) return updateVoice();
  const u = new SpeechSynthesisUtterance(text);
  u.voice=voice; u.lang=voice.lang; playing=u;
  u.onend=u.onerror=e=>{
    if(playing!==u)return;
    playing=null;updateVoice();
    if(e.type==='error')set('status','本机语音无法播放，请阅读文案。');
  };
  updateVoice();engine.speak(u);
};
engine?.addEventListener('voiceschanged',updateVoice);
window.addEventListener('pagehide',stop);
function show(i){
  if(i<0 || i>=selected.length)return;
  index=i;stop();
  const r=selected[i];
  $('hero').src=$('original').href=r.photo;
  $('hero').alt=r.time+' '+r.title;
  for(const id of ['time','point','title','note','warning'])set(id,r[id]||'');
  $('point').hidden=!r.point;$('warning').hidden=!r.warning;
  $('receipt').hidden=!r.receipt;
  if(r.receipt)$('receipt').href=r.receipt;else $('receipt').removeAttribute('href');
  set('text',r.speech?'“'+r.speech+'”':'');
  set('count',(i+1)+' / '+selected.length);
  $('prev').disabled=i===0;$('next').disabled=i===selected.length-1;
  const list=$('list'), active=list.children[i];
  Array.from(list.children).forEach((b,n)=>b.setAttribute('aria-current',String(n===i)));
  if(active.offsetTop-list.offsetTop<list.scrollTop || active.offsetTop-list.offsetTop+active.offsetHeight>list.scrollTop+list.clientHeight)
    list.scrollTop=active.offsetTop-list.offsetTop-list.clientHeight/2+active.offsetHeight/2;
  if(active.offsetLeft-list.offsetLeft<list.scrollLeft || active.offsetLeft-list.offsetLeft+active.offsetWidth>list.scrollLeft+list.clientWidth)
    list.scrollLeft=active.offsetLeft-list.offsetLeft-list.clientWidth/2+active.offsetWidth/2;
}
function filter(p){
  for(const b of $('filters').children){
    b.setAttribute('aria-pressed',String(b.dataset.period===p));
    b.disabled=!records.some(r=>b.dataset.period==='all'||r.period===b.dataset.period);
  }
  selected=records.filter(r=>p==='all'||r.period===p);
  $('list').replaceChildren(...selected.map((r,i)=>{
    const b=document.createElement('button'), img=document.createElement('img');
    img.src=r.photo;img.alt='';
    const label=document.createElement('span'), detail=document.createElement('small');
    label.textContent=r.title;
    detail.textContent=r.time+(r.warning?' · 需复核':r.receipt?' · 有回执':'');
    label.append(detail);b.append(img,label);b.onclick=()=>show(i);return b;
  }));
  if(selected.length)show(0);
  else{set('title','暂无公开照片');$('hero').hidden=$('original').hidden=$('prev').disabled=$('next').disabled=true}
}
for(const b of $('filters').children)b.onclick=()=>filter(b.dataset.period);
$('prev').onclick=()=>show(index-1);$('next').onclick=()=>show(index+1);
document.addEventListener('keydown',e=>{
  if(e.altKey || e.ctrlKey || e.metaKey || e.shiftKey)return;
  if(e.key==='ArrowLeft'||e.key==='ArrowRight'){e.preventDefault();show(index+(e.key==='ArrowRight'?1:-1))}
  if(e.key==='Escape')stop();
});
filter('all');
</script>
</html>
"""


if __name__ == '__main__':
    data = list(records())
    payload = json.dumps(data, ensure_ascii=False, separators=(',', ':')).replace('<', r'\u003c')
    (FIELD / 'index.html').write_text(PAGE.replace('__DATA__', payload), encoding='utf-8')
    print('现场相册已生成，共', len(data), '张照片。')
