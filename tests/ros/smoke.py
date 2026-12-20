#!/usr/bin/env python3
"""Exercise both production launch files on an isolated, running ROS master."""

import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
from contextlib import contextmanager

import rosgraph
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Int16, String

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from monitor.server import Telemetry


def isolated_master():
    uri = os.environ.get("ROS_MASTER_URI", "")
    if not re.fullmatch(r"http://127\.0\.0\.1:113[0-9]{2}/?", uri):
        raise RuntimeError("Set ROS_MASTER_URI to an isolated http://127.0.0.1:113xx master")
    os.environ.pop("ROS_HOSTNAME", None)
    os.environ.pop("ROS_NAMESPACE", None)
    os.environ["ROS_IP"] = "127.0.0.1"
    master = rosgraph.Master("/navigation_smoke", master_uri=uri)
    nodes = {node for group in master.getSystemState()
             for _, providers in group for node in providers}
    unexpected = nodes - {"/rosout"}
    if unexpected:
        raise RuntimeError(f"Refusing to inject simulated data on an occupied master: {unexpected}")
    return master


@contextmanager
def launch_node(filename, *args):
    launch = subprocess.Popen(
        ["roslaunch", "mobile_robot", filename, "dry_run:=true", *args],
        stdin=subprocess.DEVNULL,
        start_new_session=True,
    )
    try:
        yield launch
    finally:
        # Let roslaunch shut its own child nodes down first.
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=10)
            except subprocess.TimeoutExpired:
                launch.terminate()
                try:
                    launch.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    launch.kill()
                    launch.wait()


class Observations:
    """Record both ROS callback streams without assuming their arrival order."""

    def __init__(self):
        self.lock = threading.Lock()
        self.state = None
        self.preview = None
        self.guard = False
        self.violation = None
        self.states = self.commands = 0
        self.status_sub = rospy.Subscriber("/rpi_light_nav/state", String, self.on_state)
        self.preview_sub = rospy.Subscriber("/rpi_light_nav/cmd_vel_preview", Twist, self.on_command)

    def on_state(self, message):
        with self.lock:
            self.state = message.data
            self.states += 1
            if self.guard and self.state != "SENSOR_FAULT":
                self.violation = f"Unexpected state after restoring telemetry: {self.state}"

    def on_command(self, message):
        with self.lock:
            self.preview = (message.linear.x, message.angular.z)
            self.commands += 1
            if self.guard and self.preview != (0.0, 0.0):
                self.violation = f"Motion after restoring telemetry: {self.preview}"


def exercise(master, launch, trace, light, ir):
    def tick(stream):
        if rospy.is_shutdown() or launch.poll() is not None:
            raise RuntimeError("Navigation launch stopped early")
        publishers, _, _ = master.getSystemState()
        for topic, nodes in publishers:
            if topic == "/cmd_vel" and nodes:
                raise AssertionError(f"Dry run exposed a motor publisher: {nodes}")
        if stream:
            light.publish(Int16(data=550))
            ir.publish(Float32(data=0.0))
        time.sleep(0.05)

    def wait_for(state, timeout, stream=False):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            tick(stream)
            with trace.lock:
                if trace.state != state or trace.preview is None:
                    continue
                if state == "PRE_CALIB_FWD":
                    if trace.preview[0] > 0:
                        return
                elif trace.preview == (0.0, 0.0):
                    return
        raise AssertionError(f"Expected {state}, got {trace.state} and {trace.preview}")

    wait_for("WAIT_START", 15)
    wait_for("PRE_CALIB_FWD", 5, stream=True)
    wait_for("SENSOR_FAULT", 2)
    with trace.lock:
        trace.guard = True
        trace.states = trace.commands = 0

    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        if not light.get_num_connections() or not ir.get_num_connections():
            raise AssertionError("Navigation unsubscribed from simulated sensors")
        tick(stream=True)
    with trace.lock:
        if trace.violation:
            raise AssertionError(trace.violation)
        if min(trace.states, trace.commands) < 5:
            raise AssertionError("Missing state or preview heartbeat after sensor fault")


def check_photo(master):
    # A sequence of flat frames exercises VideoCapture and both cascades'
    # initialization without a camera, a physical subject or a codec download.
    feed = Telemetry("photo")
    feed.subscribe()
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        for i in range(100):
            (root / f"frame{i:03}.ppm").write_bytes(b"P6\n160 120\n255\n" + bytes(160 * 120 * 3))
        args = (f"video_file:={root}/frame%03d.ppm", f"save_dir:={root}/photos")
        received = False
        with launch_node("smile_photo.launch", *args) as process:
            deadline = time.monotonic() + 25
            while process.poll() is None and time.monotonic() < deadline:
                publishers = dict(master.getSystemState()[0])
                if publishers.get("/cmd_vel"):
                    raise AssertionError("Photo preview exposed a motor publisher")
                _, state, linear, angular, *_ = feed.snapshot()["sample"]
                if linear not in (None, 0.0) or angular not in (None, 0.0):
                    raise AssertionError("Photo default must be stationary")
                received |= state == "WAIT_HAND" and linear == angular == 0.0
                time.sleep(0.1)
            if not received or process.poll() != 0:
                raise AssertionError(f"Expected stationary video preview, received={received}, "
                                     f"exit={process.poll()}, last={feed.snapshot()}")
        if list((root / "photos").glob("*.jpg")):
            raise AssertionError("Captured a blank image")


def main():
    master = isolated_master()
    rospy.init_node("navigation_smoke", anonymous=True)
    try:
        light = rospy.Publisher("/light_data", Int16, queue_size=1)
        ir = rospy.Publisher("/ir_ratio", Float32, queue_size=1)
        trace = Observations()
        with launch_node("light_receive_data.launch", "auto_start:=true") as launch:
            exercise(master, launch, trace, light, ir)
        print("Navigation ROS smoke test passed")
        check_photo(master)
        print("Photography and telemetry ROS smoke test passed")
    finally:
        rospy.signal_shutdown("Smoke test finished")


if __name__ == "__main__":
    main()
