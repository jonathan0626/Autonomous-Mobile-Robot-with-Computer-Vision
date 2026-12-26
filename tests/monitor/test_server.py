import http.client
import json
import threading
import unittest
from http.server import ThreadingHTTPServer

from monitor.server import Handler, Telemetry


class TelemetryTest(unittest.TestCase):
    def test_command_gaps_between_polls(self):
        now = 0.0
        feed = Telemetry("navigation", clock=lambda: now)
        feed.update("command", (0.1, 0.2))
        now = 0.45
        first = feed.snapshot()
        # The bridge sees a replacement at the 500 ms deadline. Both polls
        # have valid commands only 100 ms apart, but they cannot be joined.
        now = 0.50
        feed.update("command", (0.1, 0.2))
        now = 0.55
        second = feed.snapshot()
        self.assertEqual(first["sample"][2:4], second["sample"][2:4])
        self.assertNotEqual(first["command_segment"], second["command_segment"])
        now = 0.999
        feed.update("command", (0, 0))
        self.assertEqual(feed.snapshot()["command_segment"], second["command_segment"])
        feed.update("command", (0, float("nan")))
        feed.update("command", (0, 0))
        self.assertNotEqual(feed.snapshot()["command_segment"], second["command_segment"])
        self.assertEqual(feed.snapshot()["sample"][2:4], [0, 0])

    def test_session_and_expiry(self):
        now = 0
        feed = Telemetry("photo", clock=lambda: now)
        feed.update("command", (0.2, 0))
        first = feed.snapshot()
        self.assertEqual(first["command_ttl_ms"], 500)
        now = 0.499
        self.assertEqual(feed.snapshot()["sample"][2], 0.2)
        now = 0.5
        self.assertIsNone(feed.snapshot()["sample"][2])
        self.assertEqual(feed.snapshot()["session"], first["session"])
        restarted = Telemetry("photo", clock=lambda: now)
        self.assertNotEqual(restarted.snapshot()["session"], first["session"])

    def test_snapshot(self):
        now = 0.0
        feed = Telemetry("navigation", clock=lambda: now)
        self.assertEqual(feed.topic, "/rpi_light_nav/cmd_vel_preview")
        self.assertEqual(feed.snapshot()["sample"][1:6], ["NO_SIGNAL", None, None, None, None])
        feed.update("state", "CRUISE")
        feed.update("command", (0.9, -0.05))
        feed.update("light", 550)
        feed.update("ir", 0.295)
        self.assertEqual(feed.snapshot()["sample"][1:6], ["CRUISE", 0.9, -0.05, 550, 0.295])
        now = 0.31
        self.assertEqual(feed.snapshot()["sample"][2:6], [0.9, -0.05, None, None])
        now = 0.51
        self.assertEqual(feed.snapshot()["sample"][1:4], ["CRUISE", None, None])
        now = 1.3
        self.assertEqual(feed.snapshot()["sample"][1], "NO_SIGNAL")

    def test_invalid_packets(self):
        feed = Telemetry("photo", hardware=True)
        self.assertEqual(feed.topic, "/cmd_vel")
        feed.update("command", (float("inf"), 0))
        feed.update("ir", float("nan"))
        feed.update("light", 2000)
        self.assertEqual(feed.snapshot()["sample"][2:6], [None] * 4)

    def test_loopback(self):
        with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
            server.feed = None
            worker = threading.Thread(target=server.serve_forever, daemon=True)
            worker.start()
            try:
                def fetch(path, method="GET", headers=None):
                    client = http.client.HTTPConnection(*server.server_address, timeout=3)
                    try:
                        client.request(method, path, headers=headers or {})
                        response = client.getresponse()
                        return response.status, response.read()
                    finally:
                        client.close()

                self.assertEqual(json.loads(fetch("/api/snapshot")[1]), {"mode": "replay"})
                for path in ["/", "/style.css", "/monitor.js", "/traces.js"]:
                    status, data = fetch(path)
                    self.assertEqual(status, 200)
                    self.assertTrue(data)
                server.feed = Telemetry("photo")
                self.assertEqual(json.loads(fetch("/api/snapshot")[1])["topic"],
                                 "/smile_photo_node/cmd_vel_preview")
                self.assertEqual(fetch("/api/snapshot", "POST")[0], 501)
                self.assertEqual(fetch("/../README.md")[0], 404)
                self.assertEqual(fetch("/server.py")[0], 404)
                self.assertEqual(fetch("/", headers={"Host": "outside.invalid"})[0], 403)
            finally:
                server.shutdown()
                worker.join()
