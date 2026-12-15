"""The robot's small web server for the monitor panel (spec section 5).

Plain Python (http.server), so the Pi needs nothing new installed.

    GET  /state            the state message once (handy in a browser)
    GET  /feed             Server-Sent Events: "state" every 0.5 s, "vision", "event"
    GET  /video.mjpg       MJPEG stream (when the robot has a camera)
    GET  /map              the explorer's rough map
    GET  /missions         recent missions, newest first   (?limit=20)
    GET  /events           recent events, newest last      (?since=<t>&limit=200)
    POST /cmd/stop                 STOP. No token needed: stopping is always safe.
    POST /cmd/mission/start        token
    POST /cmd/mission/stop         token
    POST /cmd/pir   {"on": false}  token
    POST /cmd/detect               token

The token comes in the X-Robot-Token header. The panel adds it; the browser never sees it.

`robot` is any object with: hub, history, map_json(), video_frames(stop_event) (or None),
and the commands stop(), mission_start(), mission_stop(), set_pir(on), detect().
A command returns a dict, or raises CommandError(status, message).
"""
import hmac
import json
import logging
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional
from urllib.parse import parse_qs, urlparse

log = logging.getLogger(__name__)

KEEPALIVE_S = 10      # an SSE comment line this often, so dead viewers are noticed
MAX_BODY = 4096


class CommandError(Exception):
    def __init__(self, status: int, message: str):
        super().__init__(message)
        self.status = status
        self.message = message


def sse(kind: str, data: dict) -> bytes:
    return f"event: {kind}\ndata: {json.dumps(data, separators=(',', ':'))}\n\n".encode("utf-8")


class MonitorServer:
    def __init__(self, robot, host: str = "0.0.0.0", port: int = 8080, token: Optional[str] = None):
        self.robot = robot
        self.token = token or None
        self.closing = threading.Event()
        handler = _make_handler(self)
        self.httpd = ThreadingHTTPServer((host, port), handler)
        self.httpd.daemon_threads = True
        self.port = self.httpd.server_address[1]
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self.httpd.serve_forever, name="monitor-http", daemon=True)
        self._thread.start()
        log.info("Monitor feed on port %d", self.port)

    def close(self) -> None:
        self.closing.set()
        self.httpd.shutdown()
        self.httpd.server_close()

    def token_ok(self, given: Optional[str]) -> Optional[str]:
        """None if the token is right, else the reason it isn't."""
        if not self.token:
            return "no token set on the robot (run: python robotd.py --make-token)"
        if not given or not hmac.compare_digest(given.encode(), self.token.encode()):
            return "wrong or missing token"
        return None


def _make_handler(server: MonitorServer):
    robot = server.robot

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = "robot-monitor/1"

        def log_message(self, fmt, *args):   # quiet: the feed would fill the log
            log.debug("%s %s", self.address_string(), fmt % args)

        # ------------------------------------------------------------ helpers

        def _json(self, status: int, data) -> None:
            body = json.dumps(data, separators=(",", ":")).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _query(self):
            return {k: v[-1] for k, v in parse_qs(urlparse(self.path).query).items()}

        def _body(self) -> dict:
            length = int(self.headers.get("Content-Length") or 0)
            if length <= 0:
                return {}
            if length > MAX_BODY:
                raise CommandError(413, "body too large")
            try:
                data = json.loads(self.rfile.read(length) or b"{}")
            except ValueError:
                raise CommandError(400, "body is not JSON")
            if not isinstance(data, dict):
                raise CommandError(400, "body must be a JSON object")
            return data

        # ------------------------------------------------------------ GET

        def do_GET(self):
            path = urlparse(self.path).path
            try:
                if path == "/state":
                    return self._json(200, robot.hub.last())
                if path == "/feed":
                    return self._feed()
                if path == "/video.mjpg":
                    return self._video()
                if path == "/map":
                    return self._json(200, robot.map_json())
                if path == "/missions":
                    limit = int(self._query().get("limit", 20))
                    return self._json(200, {"missions": robot.history.missions(limit)})
                if path == "/events":
                    q = self._query()
                    since = float(q["since"]) if "since" in q else None
                    return self._json(200, {"events": robot.history.events(since, int(q.get("limit", 200)))})
            except ValueError:
                return self._json(400, {"ok": False, "error": "bad query"})
            except (BrokenPipeError, ConnectionResetError):
                return
            self._json(404, {"ok": False, "error": "not found"})

        def _feed(self):
            sub = robot.hub.subscribe()
            try:
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                self.close_connection = True
                self.wfile.write(sse("state", robot.hub.last()))   # don't make the viewer wait
                self.wfile.flush()
                while not server.closing.is_set():
                    msg = sub.get(timeout=KEEPALIVE_S)
                    self.wfile.write(sse(*msg) if msg else b": keepalive\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass   # the viewer left
            finally:
                robot.hub.unsubscribe(sub)

        def _video(self):
            frames = robot.video_frames(server.closing) if hasattr(robot, "video_frames") else None
            if frames is None:
                return self._json(503, {"ok": False, "error": "no camera"})
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            try:
                for jpg in frames:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                     + f"Content-Length: {len(jpg)}\r\n\r\n".encode() + jpg + b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass
            finally:
                close = getattr(frames, "close", None)
                if close:
                    close()   # tells the robot this viewer left

        # ------------------------------------------------------------ POST

        def do_POST(self):
            path = urlparse(self.path).path
            commands = {
                "/cmd/stop": (False, lambda body: robot.stop()),
                "/cmd/mission/start": (True, lambda body: robot.mission_start()),
                "/cmd/mission/stop": (True, lambda body: robot.mission_stop()),
                "/cmd/pir": (True, lambda body: robot.set_pir(_want_bool(body, "on"))),
                "/cmd/detect": (True, lambda body: robot.detect()),
            }
            if path not in commands:
                return self._json(404, {"ok": False, "error": "unknown command"})
            needs_token, run = commands[path]
            try:
                body = self._body()
                if needs_token:
                    problem = server.token_ok(self.headers.get("X-Robot-Token"))
                    if problem:
                        return self._json(401, {"ok": False, "error": problem})
                result = run(body) or {}
                return self._json(200, {"ok": True, **result})
            except CommandError as e:
                return self._json(e.status, {"ok": False, "error": e.message})
            except Exception as e:   # a bad command must never kill the server
                log.exception("Command %s failed", path)
                return self._json(500, {"ok": False, "error": str(e)})

    return Handler


def _want_bool(body: dict, key: str) -> bool:
    value = body.get(key)
    if not isinstance(value, bool):
        raise CommandError(400, f'"{key}" must be true or false')
    return value
