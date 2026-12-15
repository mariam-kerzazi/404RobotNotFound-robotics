"""The robots the panel watches (robots.yaml), and the relay to their live feeds.

The browser only ever talks to this panel. The panel talks to each robot's small
web server (pi/robot/service/server.py) and passes things through:
  - the live feed (Server-Sent Events), adding an "online" message when the robot
    can't be reached, and reconnecting by itself
  - the camera stream (MJPEG)
  - commands, with the robot's token added here, so the token never reaches the page
"""
import json
import socket
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterator, Optional, Tuple

import yaml

PANEL_DIR = Path(__file__).resolve().parent
ROBOTS_FILE = PANEL_DIR / "robots.yaml"
TOKENS_FILE = PANEL_DIR / "secrets" / "robot_tokens.yaml"

CONNECT_TIMEOUT_S = 6    # the robot sends a state message every 0.5 s, so 6 s of silence = gone
RETRY_S = 2


@dataclass(frozen=True)
class Robot:
    name: str
    host: str
    port: int = 8080

    @property
    def url(self) -> str:
        return f"http://{ipv4(self.host)}:{self.port}"


def ipv4(host: str) -> str:
    """The host's IPv4 address, looked up fresh each time (the hotspot may hand out a new one).

    The robot listens on IPv4 only. Windows looks up robot1.local and tries its IPv6
    addresses first, and each failed one costs about 2 s, so every reconnect and command
    would be slow. If the lookup fails, the name is used as it is.
    """
    try:
        return socket.getaddrinfo(host, None, socket.AF_INET, socket.SOCK_STREAM)[0][4][0]
    except (OSError, IndexError):
        return host


def load_robots(fake: bool = False) -> Dict[str, Robot]:
    if fake:
        return {"robot1": Robot("robot1", "127.0.0.1", 8080)}
    with open(ROBOTS_FILE, encoding="utf-8") as f:
        entries = (yaml.safe_load(f) or {}).get("robots", [])
    return {e["name"]: Robot(e["name"], e["host"], int(e.get("port", 8080))) for e in entries}


def token_for(name: str) -> Optional[str]:
    """Read each time, so a new token (robotd.py --make-token) works without restarting."""
    try:
        tokens = yaml.safe_load(TOKENS_FILE.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError):
        return None
    token = tokens.get(name)
    return str(token) if token else None


def sse(kind: str, data: dict) -> bytes:
    return f"event: {kind}\ndata: {json.dumps(data)}\n\n".encode("utf-8")


def relay_feed(robot: Robot) -> Iterator[bytes]:
    """The robot's feed, forever. Sends `event: online` whenever the robot comes or goes."""
    while True:
        resp = None
        try:
            resp = urllib.request.urlopen(robot.url + "/feed", timeout=CONNECT_TIMEOUT_S)
            yield sse("online", {"robot": robot.name, "online": True})
            while True:
                line = resp.readline()
                if not line:
                    raise ConnectionError("the robot closed the feed")
                yield line
        except (urllib.error.URLError, OSError, ConnectionError, socket.timeout) as e:
            reason = getattr(e, "reason", None) or e
            yield sse("online", {"robot": robot.name, "online": False, "error": str(reason)})
        finally:
            if resp is not None:
                resp.close()
        time.sleep(RETRY_S)


def open_video(robot: Robot):
    """(response, content type) for the robot's MJPEG stream. Raises on failure."""
    resp = urllib.request.urlopen(robot.url + "/video.mjpg", timeout=CONNECT_TIMEOUT_S)
    return resp, resp.headers.get("Content-Type", "multipart/x-mixed-replace; boundary=frame")


def stream(resp) -> Iterator[bytes]:
    try:
        while True:
            chunk = resp.read1(65536)
            if not chunk:
                return
            yield chunk
    except (OSError, socket.timeout):
        return
    finally:
        resp.close()


def get_json(robot: Robot, path: str) -> Tuple[int, dict]:
    try:
        with urllib.request.urlopen(robot.url + path, timeout=CONNECT_TIMEOUT_S) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, _error_body(e)
    except (urllib.error.URLError, OSError) as e:
        return 502, {"ok": False, "error": f"{robot.name} not reachable: {getattr(e, 'reason', e)}"}


def command(robot: Robot, path: str, body: Optional[dict]) -> Tuple[int, dict]:
    """POST /cmd/<path> to the robot. Adds the token. STOP goes out even without one."""
    token = token_for(robot.name)
    if not token and path != "stop":
        return 401, {"ok": False, "error": f"Commands locked: no token for {robot.name}",
                     "no_token": True}
    req = urllib.request.Request(robot.url + "/cmd/" + path, method="POST",
                                 data=json.dumps(body or {}).encode("utf-8"))
    req.add_header("Content-Type", "application/json")
    if token:
        req.add_header("X-Robot-Token", token)
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, _error_body(e)
    except (urllib.error.URLError, OSError) as e:
        return 502, {"ok": False, "error": f"{robot.name} not reachable: {getattr(e, 'reason', e)}"}


def _error_body(e: urllib.error.HTTPError) -> dict:
    try:
        data = json.loads(e.read())
        if isinstance(data, dict):
            return data
    except ValueError:
        pass
    return {"ok": False, "error": f"HTTP {e.code}"}
