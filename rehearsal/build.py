import json,base64,zipfile
from pathlib import Path
p=Path('dashboard.html').read_text()
voices={f.stem:'data:audio/mpeg;base64,'+base64.b64encode(f.read_bytes()).decode() for f in Path('voice').glob('*.mp3')}
assert len(voices)==15
p=p.replace('/* ENGINE */',Path('simulate.js').read_text()).replace('/* DATA */',Path('simulation-data.json').read_text()).replace('/* VOICES */',json.dumps(voices))
Path('丽都V2全程模拟.html').write_text(p)
with zipfile.ZipFile('丽都V2赛前模拟.zip','w',zipfile.ZIP_DEFLATED) as z:
    for f in ['丽都V2全程演练.mp4','replay-test.cjs','render.py','丽都V2全程模拟.html','模拟运行记录.json','赛前流程表.csv','simulation-data.json','simulate.js','verify.cjs','dashboard.html','build.py',*Path('voice').glob('*.mp3')]:z.write(f)
