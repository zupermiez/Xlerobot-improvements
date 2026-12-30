"""Dashboard server: one port for the page (HTTP GET /) and the live channel (websocket /ws).

The websocket pushes the supervisor snapshot 5×/s and accepts commands as JSON
{"cmd": "engage" | "disengage" | "stop" | "home" | "park" | "save_park" | "reconnect" | "speed" |
"identify_cams" | "swap_wrists" | "release" | "hold", "arg": ...}.
Runs in its own thread with its own asyncio loop and never touches the serial ports.
Video isn't served here: the page embeds MediaMTX's WebRTC players (port 8889).
"""

from __future__ import annotations

import asyncio
import json
import logging
import threading
from pathlib import Path

from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.http11 import Response

logger = logging.getLogger(__name__)

PAGE = Path(__file__).parent / "web" / "index.html"
COMMANDS = {"engage", "disengage", "stop", "home", "park", "save_park", "reconnect", "speed", "identify_cams",
            "swap_wrists", "release", "hold"}


class DashboardServer:
    def __init__(self, supervisor, port: int = 8080, cameras: list[str] | None = None, video_port: int = 8889,
                 video_note: str = ""):
        self.sup = supervisor
        self.port = port
        self.page_config = {"cameras": cameras or [], "video_port": video_port, "video_note": video_note}
        self._thread = threading.Thread(target=self._run, name="dashboard", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def _http(self, connection, request):
        if request.path == "/ws":
            return None  # websocket upgrade
        if request.path in ("/", "/index.html"):
            body, ctype = PAGE.read_bytes(), "text/html; charset=utf-8"
        elif request.path == "/config.json":
            body, ctype = json.dumps(self.page_config).encode(), "application/json"
        elif request.path == "/state.json":  # for scripts and the client's status line
            body, ctype = json.dumps(self.sup.snapshot()).encode(), "application/json"
        else:
            return connection.respond(404, "not found\n")
        headers = Headers([("Content-Type", ctype), ("Content-Length", str(len(body))), ("Cache-Control", "no-store")])
        return Response(200, "OK", headers, body)

    async def _ws(self, ws):
        peer = ws.remote_address[0] if ws.remote_address else "?"
        logger.info(f"[dashboard] {peer} connected")

        async def push():
            while True:
                await ws.send(json.dumps(self.sup.snapshot()))
                await asyncio.sleep(0.2)

        pusher = asyncio.create_task(push())
        try:
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                except ValueError:
                    continue
                cmd = msg.get("cmd")
                if cmd in COMMANDS:
                    logger.warning(f"[dashboard] {peer}: {cmd} {msg.get('arg', '')}")
                    self.sup.command(cmd, msg.get("arg"))
        except Exception:
            pass  # browser tab closed / network gone
        finally:
            pusher.cancel()

    def _run(self) -> None:
        async def main():
            async with serve(self._ws, "0.0.0.0", self.port, process_request=self._http, compression=None):
                await asyncio.Future()

        try:
            asyncio.run(main())
        except Exception:
            logger.exception("[dashboard] server stopped")
