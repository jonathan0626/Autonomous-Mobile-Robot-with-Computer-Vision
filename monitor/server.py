"""Read-only loopback bridge. The static replay also works without this server."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import threading
import time
import uuid

COMMAND_TTL_MS = 500
COMMAND_TTL = COMMAND_TTL_MS / 1000

ASSETS = {
    "/": ("index.html", "text/html"),
    "/index.html": ("index.html", "text/html"),
    "/style.css": ("style.css", "text/css"),
    "/monitor.js": ("monitor.js", "text/javascript"),
    "/traces.js": ("traces.js", "text/javascript"),
}


class Telemetry:
    """Keep the last sample from each topic. An expired value becomes JSON null."""

    def __init__(self, mode, hardware=False, clock=time.monotonic):
        self.mode = mode
        self.node = "/rpi_light_nav" if mode == "navigation" else "/smile_photo_node"
        self.topic = "/cmd_vel" if hardware else self.node + "/cmd_vel_preview"
        self.session = uuid.uuid4().hex
        self.clock = clock
        self.start = clock()
        self.values = {}
        self.command_segment = 0
        self.lock = threading.Lock()

    def update(self, channel, value):
        with self.lock:
            now = self.clock()
            if channel == "command":
                # A command can expire and be replaced between two HTTP polls.
                # Track continuity at receipt, even if no client saw the gap.
                if not all(v is not None and math.isfinite(v) for v in value):
                    self.values.pop(channel, None)
                    return
                previous = self.values.get(channel)
                if previous is None or now >= previous[0] + COMMAND_TTL:
                    self.command_segment += 1
            self.values[channel] = (now, value)

    def snapshot(self):
        with self.lock:
            now = self.clock()

            def read(key, ttl, default=None):
                stamp, value = self.values.get(key, (0, default))
                return value if now < stamp + ttl else default

            linear, angular = read("command", COMMAND_TTL, (None, None))
            light = read("light", 0.30)
            ir = read("ir", 0.30)
            sample = [
                round(1000 * (now - self.start)), read("state", 1.2, "NO_SIGNAL"),
                linear, angular,
                light if light is not None and 0 <= light <= 1023 else None,
                ir if ir is not None and 0 <= ir <= 1 else None, "",
            ]
            return {
                "mode": self.mode, "topic": self.topic, "sample": sample,
                "session": self.session, "command_ttl_ms": COMMAND_TTL_MS,
                "command_segment": self.command_segment,
            }

    def subscribe(self):
        import rospy
        from geometry_msgs.msg import Twist
        from std_msgs.msg import Float32, Int16, String

        topics = [
            (self.node + "/state", String, lambda msg: self.update("state", msg.data)),
            (self.topic, Twist, lambda msg: self.update("command", (msg.linear.x, msg.angular.z))),
        ]
        if self.mode == "navigation":
            topics.extend([
                ("/light_data", Int16, lambda msg: self.update("light", msg.data)),
                ("/ir_ratio", Float32, lambda msg: self.update("ir", msg.data)),
            ])
        self.subscribers = [rospy.Subscriber(*args, queue_size=1) for args in topics]


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        port = self.server.server_port
        if self.headers.get("Host") not in (f"127.0.0.1:{port}", f"localhost:{port}"):
            self.send_error(403)
            return
        if self.path == "/api/snapshot":
            payload = self.server.feed.snapshot() if self.server.feed else {"mode": "replay"}
            body = json.dumps(payload, allow_nan=False).encode()
            mime = "application/json"
        elif self.path in ASSETS:
            filename, mime = ASSETS[self.path]
            body = Path(__file__).with_name(filename).read_bytes()
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(body)

    def log_request(self, code="-", size="-"):
        if str(code) != "200":
            super().log_request(code, size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--mode", choices=["replay", "navigation", "photo"], default="replay")
    parser.add_argument("--hardware", action="store_true", help="Read /cmd_vel instead of preview")
    args = parser.parse_args()
    if args.hardware and args.mode == "replay":
        parser.error("--hardware requires navigation or photo")
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.feed = None
        if args.mode != "replay":
            import rospy
            rospy.init_node("rover_telemetry", anonymous=True, disable_signals=True)
            server.feed = Telemetry(args.mode, args.hardware)
            server.feed.subscribe()
        print(f"Rover monitor at http://127.0.0.1:{server.server_port}/ ({args.mode})")
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
