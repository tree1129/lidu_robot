"""Live display proxy. The simulation itself has no route to robot actuators."""
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import http.client
from pathlib import Path
import json,math,time
from live_panel import attach

V2="Lidu_V2_20261225_0911_4b7412"
PAGE=attach(Path(__file__).with_name("丽都V2全程模拟.html").read_text()).encode()

def get(port):
    conn=http.client.HTTPConnection('127.0.0.1',port,timeout=.65)
    try:
        conn.request("GET","/state")
        r=conn.getresponse()
        if r.status!=200: raise ValueError()
        return json.loads(r.read(800000))
    finally:
        conn.close()

def live():
    desk=get(8798)
    data=get(8791)
    s=data["s"]
    # Monitor measures round trip freshness on Mac monotonic time. Robot enforces its own TF age.
    age=max(data["age"],desk["age"])
    if not (data["ip"]==(Path(__file__).resolve().parents[1]/"vbot_patrol"/"大头地址.txt").read_text().strip() and data["online"] and desk["online"]
            and 0<=age<=1.7 and 0<=data["age"]<=1.7 and 0<=desk["age"]<=1.7
            and abs(desk["stamp"]-s["stamp"])<1.6 and desk["session"][1:]==[data["segment"],s["seq"]]):
        return dict(online=False)
    pose=[s["x"],s["y"],math.degrees(s["yaw"])]
    valid=(data["tracking"] and not data["interrupted"] and s["map"]==V2
        and s["version"]=="V1.6.0-17" and s["keyframes"]==125 and s["lidar"]>=500
        and (s["mode"],s["loc"],s["map_status"],s["odom"])==(3,3,4,2)
        and all(map(math.isfinite,pose)))
    return dict(online=True,age=max(data["age"],age),battery=s["battery"],posture=data["posture"],
        arrival=desk.get("arrival"),machine=dict(valid=valid,seq=s["seq"],map=s["map"],loc=s["loc"],pose=pose if valid else None))

class App(BaseHTTPRequestHandler):
    def log_message(self,*args): pass
    def do_GET(self):
        if self.headers.get('Host')!='127.0.0.1:8794':
            return self.send_error(403)
        path=self.path.split('?')[0]
        if path=="/live":
            try:
                b=json.dumps(live(),ensure_ascii=False,allow_nan=False).encode()
            except (ValueError,OSError,TypeError,KeyError,http.client.HTTPException):
                b=b'{"online":false}'
            mime="application/json"
        elif path=="/":
            b,mime=PAGE,"text/html"
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header("Content-Type",mime+"; charset=utf-8")
        self.send_header("Content-Length",str(len(b)))
        self.send_header("Cache-Control","no-store")
        self.send_header("Cross-Origin-Resource-Policy","same-origin")
        self.send_header("X-Frame-Options","DENY")
        self.end_headers()
        try:self.wfile.write(b)
        except OSError:pass

if __name__=="__main__":
    ThreadingHTTPServer(('127.0.0.1',8794),App).serve_forever()
