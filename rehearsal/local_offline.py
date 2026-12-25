from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
class App(BaseHTTPRequestHandler):
 def do_GET(self):
    if self.path.split('?')[0]!='/' :return self.send_error(404)
    b=Path("丽都V2全程模拟.html").read_bytes()
    self.send_response(200)
    self.send_header("Content-Type","text/html; charset=utf-8")
    self.send_header("Content-Length",str(len(b)))
    self.send_header("Cache-Control","no-store")
    self.end_headers()
    self.wfile.write(b)
ThreadingHTTPServer(('127.0.0.1',8794),App).serve_forever()
