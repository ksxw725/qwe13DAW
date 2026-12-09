#!/usr/bin/env python3
"""Start inside the MotionCore IDE. Only the IDE's authenticated proxy exposes the UI."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Event, RLock, Thread
from urllib.parse import urlsplit
import json
import secrets
import signal

from station import SortingCell

ROOT = Path(__file__).resolve().parent
PORT = 8766
lock = RLock()
closing = Event()
cell = None
nonce = secrets.token_urlsafe(24)


def monitor():
    while not closing.wait(.045):
        with lock:
            try:
                cell.tick()
            except Exception as exc:
                cell.disconnect(str(exc))


class Handler(BaseHTTPRequestHandler):
    def answer(self, data, mime="application/json", status=200, filename=None):
        if mime == "application/json":
            data = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        if filename:
            self.send_header("Content-Disposition", 'attachment; filename="' + filename + '"')
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/":
            return self.answer((ROOT/"index.html").read_text().replace("{{TOKEN}}",nonce).encode(),
                               "text/html; charset=utf-8")
        if path in ("/panel.js", "/panel.css"):
            mime = "text/javascript" if path.endswith(".js") else "text/css"
            return self.answer((ROOT/path[1:]).read_bytes(), mime+"; charset=utf-8")
        with lock:
            if path == "/state":
                return self.answer(cell.view())
            if path in ("/download/log", "/download/stats"):
                kind = path.rsplit("/",1)[1]
                name = cell.log.paths.get(kind)
                if name and name.is_file():
                    return self.answer(name.read_bytes(), "application/octet-stream",
                                       filename="module-B"+name.suffix)
        self.send_error(404)

    def do_POST(self):
        if self.path != "/command" or self.headers.get("X-Module-B") != nonce:
            return self.send_error(403)
        try:
            size = int(self.headers.get("Content-Length","0"))
            if not 0 < size <= 2048:
                raise ValueError("Недопустимый размер команды")
            payload = json.loads(self.rfile.read(size))
            if not isinstance(payload, dict) or not isinstance(payload.get("action"), str):
                raise ValueError("Укажите команду пульта")
            with lock:
                result = cell.command(payload.pop("action"),payload)
            self.answer({"ok": True, "result":result})
        except (KeyError, TypeError, ValueError, OSError, RuntimeError, ImportError) as exc:
            self.answer({"error":str(exc)},status=409)

    def log_message(self, *args):
        pass


def main():
    global cell
    cell = SortingCell(ROOT/"results")
    httpd = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    try:
        cell.connect()
    except Exception as exc:
        cell.fault = str(exc)
        cell.log.event("Робот не подключен · "+str(exc))
    Thread(target=monitor, daemon=True).start()
    def finish(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,finish)
    print(f"Модуль Б · http://127.0.0.1:{PORT}/ · в браузере IDE откройте /proxy/{PORT}/", flush=True)
    try:
        httpd.serve_forever(.15)
    except KeyboardInterrupt:
        pass
    finally:
        closing.set()
        with lock:
            if cell.mc:
                try:
                    if cell.phase not in ("off","estop"):
                        cell.emergency("Завершение сервера оператора")
                finally:
                    cell.mc.close()
        httpd.server_close()


if __name__ == "__main__":
    main()
