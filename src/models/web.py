"""A tiny HTTP server for the maze page, on localhost only.

GET  /             the page (src/web/index.html)
GET  /api/state    the service's `state` DoCommand: maze, mode, busy, rover telemetry, last result
POST /api/cmd      body: any DoCommand the service takes, e.g. {"command": "random_maze"}.
                   run, reset, set_maze, random_maze and default_maze answer {"started": ...} at
                   once and carry on in the background; poll /api/state to follow them.

Stdlib asyncio only, so the module needs no web framework.
"""

import asyncio
import json
import sys
from pathlib import Path

from viam.logging import getLogger

LOGGER = getLogger(__name__)

BACKGROUND = {"run", "reset", "set_maze", "random_maze", "default_maze", "test_maze"}


def _page_path() -> Path:
    base = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent.parent))  # PyInstaller, or source
    return base / "web" / "index.html"


class WebServer:
    def __init__(self, service, port: int):
        self.service = service
        self.port = port
        self.server = None
        self.last_error = None

    async def start(self):
        try:
            self.server = await asyncio.start_server(self._handle, "127.0.0.1", self.port)
            LOGGER.info(f"maze page: http://localhost:{self.port}")
        except OSError as e:
            LOGGER.error(f"couldn't serve the maze page on port {self.port}: {e}")

    async def stop(self):
        if self.server is not None:
            self.server.close()
            await self.server.wait_closed()
            self.server = None

    async def restart(self, port: int):
        await self.stop()
        self.port = port
        await self.start()

    async def _handle(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        try:
            while True:  # keep-alive
                request_line = await reader.readline()
                if not request_line:
                    break
                method, path, _ = request_line.decode("latin-1").split(" ", 2)
                headers = {}
                while True:
                    line = await reader.readline()
                    if line in (b"\r\n", b"\n", b""):
                        break
                    k, _, v = line.decode("latin-1").partition(":")
                    headers[k.strip().lower()] = v.strip()
                body = await reader.readexactly(int(headers.get("content-length", 0) or 0))
                status, ctype, payload = await self._route(method, path.split("?")[0], body)
                writer.write(
                    f"HTTP/1.1 {status}\r\nContent-Type: {ctype}\r\nContent-Length: {len(payload)}\r\n"
                    "Cache-Control: no-store\r\nConnection: keep-alive\r\n\r\n".encode() + payload
                )
                await writer.drain()
        except (asyncio.IncompleteReadError, ConnectionError, ValueError):
            pass
        except Exception:
            LOGGER.exception("maze page request failed")
        finally:
            writer.close()

    async def _route(self, method: str, path: str, body: bytes):
        if method == "GET" and path in ("/", "/index.html"):
            try:
                return "200 OK", "text/html; charset=utf-8", _page_path().read_bytes()
            except OSError as e:
                return "500 Internal Server Error", "text/plain", f"page missing: {e}".encode()
        if method == "GET" and path == "/api/state":
            state = await self.service.state()
            state["error"] = self.last_error
            return self._json(state)
        if method == "POST" and path == "/api/cmd":
            try:
                cmd = json.loads(body or b"{}")
                if cmd.get("command") in BACKGROUND:
                    if self.service.busy:
                        return self._json({"error": f"busy ({self.service.busy})"}, "409 Conflict")
                    self.last_error = None
                    asyncio.ensure_future(self._background(cmd))
                    return self._json({"started": cmd["command"]})
                return self._json(await self.service.do_command(cmd))
            except Exception as e:
                return self._json({"error": f"{type(e).__name__}: {e}"}, "400 Bad Request")
        return "404 Not Found", "text/plain", b"not found"

    async def _background(self, cmd):
        try:
            await self.service.do_command(cmd)
        except Exception as e:
            self.last_error = f"{cmd.get('command')}: {type(e).__name__}: {e}"
            LOGGER.warning(self.last_error)

    @staticmethod
    def _json(obj, status="200 OK"):
        return status, "application/json", json.dumps(obj).encode()
