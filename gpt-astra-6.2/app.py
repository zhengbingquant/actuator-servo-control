"""Local web interface for the ODrive actuator. Run python app.py --open."""

import argparse
import http.client
import json
import math
import secrets
import socket
import sys
import threading
import time
import uuid
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit


ROOT = Path(__file__).resolve().parent
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/camera.js": ("camera.js", "text/javascript; charset=utf-8"),
    "/actuator-reference.jpg": ("actuator-reference.jpg", "image/jpeg"),
}
SERVER_MARKER = "ODrive actuator console"
LEASE_SECONDS = 2.0
PORT_IDLE_SECONDS = 10.0


class RequestError(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


def client_id(value):
    if not isinstance(value, str) or len(value) != 36:
        raise RequestError(400, "A per-tab client UUID is required.")
    try:
        return str(uuid.UUID(value))
    except ValueError:
        raise RequestError(400, "The client UUID is invalid.") from None


def numeric(value, label, minimum, maximum):
    if type(value) not in (float, int) or not minimum <= value <= maximum or not math.isfinite(value):
        raise RequestError(400, f"{label} must be between {minimum} and {maximum}.")
    return float(value)


class ControlSession:
    """Serialize ownership checks, hardware commands, and timeouts."""

    def __init__(self, motor, clock=time.monotonic):
        self.motor = motor
        self.clock = clock
        self.lock = threading.RLock()
        self.owner = None
        self.lease = None
        self.deadline = 0.0
        self.last_request = None
        self.finished = threading.Event()
        self.worker = threading.Thread(target=self._monitor, name="actuator-lease", daemon=True)

    def start(self):
        self.worker.start()

    def _clear(self):
        self.owner = self.lease = None
        self.deadline = 0.0

    def _stop(self):
        self._clear()
        return self.motor.stop()

    def _expire(self):
        if self.owner is not None and self.clock() >= self.deadline:
            self._stop()

    def _monitor(self):
        while not self.finished.wait(0.15):
            try:
                with self.lock:
                    self._expire()
                    if (self.owner is None and self.last_request is not None
                            and self.clock() - self.last_request >= PORT_IDLE_SECONDS):
                        # MotorController opens COM again lazily on the next status request.
                        self.last_request = None
                        self.motor.close()
            except Exception as exc:
                print(f"Motor release failed: {exc}", file=sys.stderr, flush=True)

    def _is_owner(self, client, lease):
        return (self.owner is not None and client == self.owner
                and isinstance(lease, str) and lease.isascii()
                and secrets.compare_digest(self.lease, lease))

    def _result(self, result, owns):
        state = dict(result if isinstance(result, dict) else self.motor.status())
        if self.owner is not None and state.get("armed") is False:
            self._clear()
        state["owned"] = bool(owns and self.owner is not None)
        if state["owned"]:
            state["lease"] = self.lease
        return state

    def request(self, action, body):
        with self.lock:
            if self.finished.is_set():
                raise RequestError(503, "The actuator console is closing.")
            self._expire()
            self.last_request = self.clock()
            if action == "stop":
                if body.get("onlyIfOwner") is True:
                    if not self._is_owner(client_id(body.get("client")), body.get("lease")):
                        return self._result(self.motor.status(), False)
                return self._result(self._stop(), False)
            client = client_id(body.get("client"))
            owns = self._is_owner(client, body.get("lease"))
            if action == "status":
                if owns:
                    self.deadline = self.clock() + LEASE_SECONDS
                return self._result(self.motor.status(heartbeat=owns), owns)
            if action in ("arm", "reset-fault"):
                if self.owner is not None:
                    raise RequestError(409, "Control is already enabled. Release the motor before enabling again.")
                axis = body.get("axis", 0)
                if type(axis) is not int or axis not in (0, 1):
                    raise RequestError(400, "Choose motor axis 0 or 1.")
                if action == "reset-fault":
                    return self._result(self.motor.reset_fault(axis), False)
                ratio = numeric(body.get("ratio", 36), "Gear ratio", 1, 1000)
                result = self.motor.arm(axis=axis, ratio=ratio)
                self.owner, self.lease = client, secrets.token_urlsafe(32)
                self.deadline = self.clock() + LEASE_SECONDS
                return self._result(result, True)
            if action == "move":
                if not owns:
                    raise RequestError(409, "Control has been released or belongs to another tab.")
                angle = numeric(body.get("degrees"), "Output angle", 0, 360)
                result = self._result(self.motor.move(angle), True)
                if result["owned"]:
                    self.deadline = self.clock() + LEASE_SECONDS
                return result
            raise RequestError(404, "Unknown control request.")

    def close(self):
        self.finished.set()
        if self.worker.is_alive():
            self.worker.join()
        with self.lock:
            self._clear()
            self.motor.close()


class LocalServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False

    def server_bind(self):
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            # On Windows SO_REUSEADDR would permit two consoles on the same port.
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()

    def get_request(self):
        conn, addr = super().get_request()
        conn.settimeout(5)
        return conn, addr


class Handler(BaseHTTPRequestHandler):
    def _host(self):
        hosts = self.headers.get_all("Host", [])
        port = self.server.server_port
        allowed = {f"127.0.0.1:{port}", f"localhost:{port}"}
        if port == 80:
            allowed.update(("localhost", "127.0.0.1"))
        if len(hosts) != 1 or hosts[0] not in allowed:
            raise RequestError(403, "Use the local actuator console address.")
        return hosts[0]

    def _send(self, status, content, kind):
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("X-Actuator-Console", SERVER_MARKER)
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(content)

    def _json(self, status, value):
        self._send(status, json.dumps(value, allow_nan=False).encode(), "application/json; charset=utf-8")

    def do_GET(self):
        try:
            self._host()
            asset = ASSETS.get(urlsplit(self.path).path)
            if not asset:
                raise RequestError(404, "File not found.")
            filename, kind = asset
            self._send(200, (ROOT / filename).read_bytes(), kind)
        except RequestError as exc:
            self._json(exc.status, {"error": str(exc)})
        except FileNotFoundError:
            self._json(404, {"error": "File not found."})
        except (BrokenPipeError, ConnectionResetError):
            pass

    do_HEAD = do_GET

    def _body(self):
        if self.headers.get_all("Origin", []) != ["http://" + self._host()]:
            raise RequestError(403, "Open the console on this computer to issue controls.")
        if self.headers.get_content_type() != "application/json":
            raise RequestError(415, "Controls require a JSON request.")
        lengths = self.headers.get_all("Content-Length", [])
        if (self.headers.get("Transfer-Encoding") or len(lengths) != 1
                or not lengths[0].isascii() or not lengths[0].isdigit() or len(lengths[0]) > 5):
            raise RequestError(400, "Invalid request length.")
        length = int(lengths[0])
        if not 0 < length <= 4096:
            raise RequestError(413, "Control payload is too large or empty.")
        try:
            value = json.loads(self.rfile.read(length).decode("utf-8"))
        except (ValueError, RecursionError):
            raise RequestError(400, "Invalid JSON request.") from None
        if not isinstance(value, dict):
            raise RequestError(400, "The request must contain a JSON object.")
        return value

    def do_POST(self):
        try:
            if self.path not in ("/api/status", "/api/arm", "/api/move", "/api/stop", "/api/reset-fault"):
                raise RequestError(404, "Unknown control request.")
            body = self._body()
            result = self.server.control.request(self.path.removeprefix("/api/"), body)
            self._json(200, result)
        except RequestError as exc:
            self._json(exc.status, {"error": str(exc)})
        except (BrokenPipeError, ConnectionResetError):
            pass
        except TimeoutError:
            self._json(408, {"error": "Control request timed out."})
        except Exception as exc:
            self._json(HTTPStatus.CONFLICT, {"error": str(exc) or "Motor command failed."})

    def log_message(self, format, *args):
        # Frequent readouts are normal. Keep the launcher console readable.
        if not (self.path in ("/api/status", "/api/move") and args[1:2] == ("200",)):
            super().log_message(format, *args)


def running_here(port):
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=1)
    try:
        conn.request("HEAD", "/")
        return conn.getresponse().getheader("X-Actuator-Console") == SERVER_MARKER
    except (OSError, http.client.HTTPException):
        return False
    finally:
        conn.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--open", action="store_true", help="open the console in your browser")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("port must be in the range 1 to 65535")
    url = f"http://127.0.0.1:{args.port}/"
    try:
        server = LocalServer(("127.0.0.1", args.port), Handler)
    except OSError:
        if not running_here(args.port):
            parser.exit(1, f"Cannot start the actuator console on {url}. Choose a free --port.\n")
        print(f"The actuator console is already running at {url}", flush=True)
        if args.open:
            webbrowser.open(url)
        return

    with server:
        from motor import MotorController

        control = server.control = ControlSession(MotorController())
        control.start()
        try:
            print(f"Actuator console at {url}  (Ctrl+C to close)", flush=True)
            if args.open:
                webbrowser.open(url)
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            control.close()


if __name__ == "__main__":
    main()
