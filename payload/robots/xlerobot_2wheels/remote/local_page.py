"""Serves the dashboard page from the remote laptop (localhost only).

The page comes from this laptop's own `web/index.html`, read on every load, so a layout change only
needs a browser reload here. The robot still supplies everything live: the browser connects straight to
its websocket and video. /config.json is passed through from the robot. The robot's own copy at
http://<robot>:8080 keeps working for phones and other devices.
"""

from __future__ import annotations

import json
import threading
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

PAGE = Path(__file__).parent / "web" / "index.html"
LOCAL_PORT = 8088
ROBOT_MARK = "/*ROBOT*/null"  # replaced in the page by {"host": ..., "port": ...}


def start(robot_host: str, robot_port: int = 8080, port: int = LOCAL_PORT) -> str:
    """Start serving in a daemon thread and return the URL. Takes any free port if `port` is in use."""

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = self.path.split("?")[0]
            code, ctype = 200, "text/html; charset=utf-8"
            if path in ("/", "/index.html"):
                robot = json.dumps({"host": robot_host, "port": robot_port}).replace("<", "\\u003c")
                body = PAGE.read_text(encoding="utf-8").replace(ROBOT_MARK, robot).encode()
            elif path == "/config.json":
                ctype = "application/json"
                try:
                    with urllib.request.urlopen(f"http://{robot_host}:{robot_port}/config.json", timeout=4) as r:
                        body = r.read()
                except OSError as e:
                    code, body = 502, json.dumps({"error": str(e)}).encode()
            else:
                code, body = 404, b"not found\n"
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass  # keep the client's status line clean

    try:
        server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    except OSError:
        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, name="local-page", daemon=True).start()
    return f"http://localhost:{server.server_port}"
