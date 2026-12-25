"""Read-only, loopback only. One selected session, explicit artifact whitelist."""

import threading, re, json, sys, time, urllib.request, webbrowser
from pathlib import Path
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from field import ROOT, save


def allowed(name):
    return bool(
        re.fullmatch(
            r"(?:status\.json|latest\.jpg|report\.(?:html|json)|events\.jsonl|route\.json|E\d+\.jpg|view-[A-Z0-9-]+\.jpg)",
            name,
        )
    )


def serve(folder, port=8788):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            name = self.path.split("?", 1)[0][1:]
            if not name:
                p = ROOT / "dashboard.html"
            elif allowed(name):
                p = folder / name
            else:
                return self.send_error(404)
            try:
                data = p.read_bytes()
            except OSError:
                return self.send_error(404)
            self.send_response(200)
            self.send_header(
                "Content-Type",
                {
                    ".html": "text/html; charset=utf-8",
                    ".jpg": "image/jpeg",
                    ".json": "application/json",
                }.get(p.suffix, "text/plain"),
            )
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            try:
                self.wfile.write(data)
            except (ConnectionError, BrokenPipeError):
                pass

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def mirror(port=8789):
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def fetch(name):
        if not allowed(name):
            raise ValueError(name)
        with opener.open(f"http://127.0.0.1:{port}/" + name, timeout=3) as r:
            return r.read()

    folder = None
    while True:
        try:
            raw = fetch("status.json")
            d = json.loads(raw)
            if d["state"] == "静态预览":
                time.sleep(1)
                continue
            if not re.fullmatch("[0-9-]+", d["session"]):
                raise ValueError("任务编号异常")
            new = ROOT / "archive" / d["session"]
            if new != folder:
                folder = new
                if sys.argv[1:] == ["mirror"]:
                    webbrowser.open(f"http://127.0.0.1:{port}/")
                print("回传至", folder, flush=True)
            save(folder / "status.json", raw)
            if d.get("frame_time", -1) >= 0:
                save(folder / "latest.jpg", fetch("latest.jpg"))
            for name in (
                ["route.json"]
                + [a["photo"] for a in d["events"]]
                + [a["photo"] for a in d.get("views", [])]
            ):
                if not (folder / name).exists():
                    save(folder / name, fetch(name))
            if d["state"] not in ("记录中", "静态预览"):
                for name in ["events.jsonl", "report.json", "report.html"]:
                    save(folder / name, fetch(name))
                print("本轮已同步", folder / "report.html", flush=True)
                return
        except (OSError, ValueError, KeyError):
            pass
        time.sleep(0.65)


if __name__ == "__main__":
    if sys.argv[1:] == ["mirror"]:
        mirror()
    else:
        folder = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "demo"
        server = serve(folder, 8790)
        webbrowser.open("http://127.0.0.1:8790/")
        try:
            threading.Event().wait()
        except KeyboardInterrupt:
            server.shutdown()
