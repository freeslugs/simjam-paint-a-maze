"""Preview src/web/index.html against the running module, without publishing a release.
Serves the page from this folder on http://localhost:8766 and passes /api/* to the module's own
server on 8765. Usage: python3 tools/preview_page.py [path/to/index.html]"""
import http.server, urllib.request, sys
from pathlib import Path
PAGE = sys.argv[1] if len(sys.argv) > 1 else str(Path(__file__).resolve().parent.parent / "src" / "web" / "index.html")
class H(http.server.BaseHTTPRequestHandler):
    def _proxy(self, body=None):
        req = urllib.request.Request("http://127.0.0.1:8765" + self.path, data=body, method=self.command)
        with urllib.request.urlopen(req, timeout=10) as r:
            data = r.read(); self.send_response(r.status)
            self.send_header("Content-Type", r.headers.get("Content-Type", "application/json"))
            self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data)
    def do_GET(self):
        if self.path.startswith("/api/"): return self._proxy()
        data = open(PAGE, "rb").read(); self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8"); self.send_header("Content-Length", str(len(data)))
        self.end_headers(); self.wfile.write(data)
    def do_POST(self):
        n = int(self.headers.get("Content-Length", 0)); self._proxy(self.rfile.read(n))
    def log_message(self, *a): pass
print("preview: http://localhost:8766")
http.server.ThreadingHTTPServer(("127.0.0.1", 8766), H).serve_forever()
