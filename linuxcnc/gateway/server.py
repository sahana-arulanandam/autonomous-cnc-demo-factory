#!/usr/bin/env python3
"""CNC demo - LinuxCNC controller gateway (HTTP/JSON, Python stdlib only).

Runs inside the LinuxCNC container next to LinuxCNC. API reference: docs/GATEWAY_API.md
(host repository). Usage:  python3 server.py --config ../config/gateway.yaml
"""
import argparse
import json
import os
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import iomap as iomap_mod  # noqa: E402
from controller import Controller, GatewayError  # noqa: E402

API_VERSION = "1.0"
MAX_BODY = 512 * 1024


class JsonLog:
    """Structured JSON-lines log (file) + compact stderr echo."""

    def __init__(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self._f = open(path, "a", buffering=1)
        self._lock = threading.Lock()

    def __call__(self, event, **data):
        rec = {"ts": round(time.time(), 3), "source": "gateway", "event": event, "data": data}
        line = json.dumps(rec, default=str)
        with self._lock:
            self._f.write(line + "\n")
        print(line, file=sys.stderr, flush=True)


def build_routes(ctl, iomap):
    def body_get(b, key, required=True, default=None):
        if key not in b:
            if required:
                raise GatewayError("invalid_request", f"missing field '{key}'", 400)
            return default
        return b[key]

    def opt_timeout(b):
        t = b.get("timeout_s")
        if t is None:
            return None
        if isinstance(t, bool) or not isinstance(t, (int, float)) or not 0 < t <= 3600:
            raise GatewayError("invalid_request", "timeout_s must be a number in (0, 3600]", 400)
        return float(t)

    return {
        ("GET", "/health"): lambda b, q: {"api_version": API_VERSION,
                                          "controller_connected": ctl.snapshot().get("connected", False)},
        ("GET", "/status"): lambda b, q: ctl.snapshot(),
        ("GET", "/io/map"): lambda b, q: iomap.as_dict(),
        ("GET", "/io"): lambda b, q: _connected(ctl.snapshot())["io"],
        ("GET", "/offsets"): lambda b, q: ctl.offsets(),
        ("GET", "/messages"): lambda b, q: {"messages": ctl.messages_since(int(q.get("since", ["0"])[0]))},
        ("GET", "/program/run"): lambda b, q: ctl.get_run(q.get("run_id", [None])[0]),

        ("POST", "/machine/enable"): lambda b, q: ctl.enable(),
        ("POST", "/machine/estop"): lambda b, q: ctl.estop(),
        ("POST", "/mdi"): lambda b, q: ctl.mdi(body_get(b, "command"), opt_timeout(b)),
        ("POST", "/program/upload"): lambda b, q: ctl.upload_program(body_get(b, "name"), body_get(b, "content")),
        ("POST", "/program/validate"): lambda b, q: ctl.validate_program(
            body_get(b, "program"), bool(b.get("require_end_marker", True))),
        ("POST", "/program/run"): lambda b, q: ctl.run_program(body_get(b, "program"), opt_timeout(b)),
        ("POST", "/program/pause"): lambda b, q: ctl.pause(),
        ("POST", "/program/resume"): lambda b, q: ctl.resume(),
        ("POST", "/program/abort"): lambda b, q: ctl.abort(b.get("reason", "abort requested via API")),
        ("POST", "/offsets/work"): lambda b, q: ctl.set_work_offset(
            body_get(b, "x_mm"), body_get(b, "y_mm"), body_get(b, "z_mm")),
        ("POST", "/offsets/tool"): lambda b, q: ctl.set_tool(
            body_get(b, "tool"), b.get("radius_mm"), b.get("length_mm")),
        ("POST", "/io/output"): lambda b, q: ctl.set_output(body_get(b, "name"), body_get(b, "value")),
        ("POST", "/io/inputs"): lambda b, q: ctl.set_inputs(body_get(b, "inputs")),
        ("POST", "/sim/estop"): lambda b, q: ctl.set_ext_estop(body_get(b, "pressed")),
        ("POST", "/sim/probe_surface"): lambda b, q: ctl.set_probe_surface(body_get(b, "z_machine_mm")),
    }


def _connected(snap):
    if not snap.get("connected"):
        raise GatewayError("controller_unavailable", snap.get("reason", "not connected"), 503)
    return snap


def make_handler(routes, log):
    class Handler(BaseHTTPRequestHandler):
        server_version = "CNC demoGateway/" + API_VERSION
        timeout = 30  # socket read timeout for slow/broken clients

        def log_message(self, fmt, *args):  # replace default stderr access log
            pass

        def _send(self, status, payload):
            data = json.dumps(payload, default=str).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _handle(self, method):
            t0 = time.monotonic()
            url = urlparse(self.path)
            status = 200
            try:
                fn = routes.get((method, url.path))
                if fn is None:
                    known = {p for (_, p) in routes}
                    raise GatewayError("method_not_allowed" if url.path in known else "not_found",
                                       f"{method} {url.path} not supported", 405 if url.path in known else 404)
                body = {}
                if method == "POST":
                    n = int(self.headers.get("Content-Length") or 0)
                    if n > MAX_BODY:
                        raise GatewayError("invalid_request", "request body too large", 413)
                    if n:
                        try:
                            body = json.loads(self.rfile.read(n))
                        except json.JSONDecodeError as e:
                            raise GatewayError("invalid_request", f"invalid JSON: {e}", 400)
                    if not isinstance(body, dict):
                        raise GatewayError("invalid_request", "JSON body must be an object", 400)
                result = fn(body, parse_qs(url.query))
                self._send(200, {"ok": True, "result": result})
            except GatewayError as e:
                status = e.http_status
                self._send(status, {"ok": False, "error": {"code": e.code, "message": e.message,
                                                           "details": e.details}})
            except Exception as e:  # unexpected: report, never crash the server
                status = 500
                log("request_exception", path=url.path, error=repr(e))
                self._send(500, {"ok": False, "error": {"code": "internal_error", "message": repr(e),
                                                        "details": {}}})
            finally:
                if url.path not in ("/status", "/health", "/io"):  # avoid logging high-rate polls
                    log("http_request", method=method, path=url.path, status=status,
                        duration_ms=round((time.monotonic() - t0) * 1000, 1))

        def do_GET(self):
            self._handle("GET")

        def do_POST(self):
            self._handle("POST")

    return Handler


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=os.path.join(os.path.dirname(__file__), "..", "config", "gateway.yaml"))
    args = ap.parse_args()
    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    log = JsonLog(cfg["log_file"])
    iomap = iomap_mod.load(cfg["io_map_file"])
    def reexec(reason):
        # Fresh process for the next LinuxCNC session (stale tool-data mmap otherwise, J-011).
        # Same PID, so the pid file stays valid; the listening socket is CLOEXEC.
        log("gateway_reexec", reason=reason)
        os.execv(sys.executable, [sys.executable, os.path.abspath(__file__)] + sys.argv[1:])

    ctl = Controller(cfg, iomap, log, on_session_lost=reexec)
    ctl.start()
    httpd = ThreadingHTTPServer((cfg["bind_host"], int(cfg["port"])), make_handler(build_routes(ctl, iomap), log))
    httpd.daemon_threads = True

    def shutdown(*_):
        log("gateway_stopping")
        threading.Thread(target=httpd.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    log("gateway_started", bind=f"{cfg['bind_host']}:{cfg['port']}", api_version=API_VERSION)
    httpd.serve_forever()
    ctl.stop()
    log("gateway_stopped")


if __name__ == "__main__":
    main()
