#!/usr/bin/env python3
"""Fake-bus walkthrough of sts3215_ros2 driver_node.

Starts driver_node with use_fake_bus, then drives it through:
start -> command -> heartbeat loss -> reset -> servo disconnect -> e-stop.
Uses rclpy directly (not the ros2 CLI) so timing is deterministic.
Run after `colcon build` with the workspace sourced:
    python3 src/sts3215_ros2_driver/scripts/demo_fake.py
"""
import os
import signal
import subprocess
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool, Trigger

NS = "/sts3215_driver"


class Demo(Node):
    def __init__(self):
        super().__init__("sts3215_demo")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.state = None
        self.joints = {}
        self.diag = None
        self.create_subscription(String, f"{NS}/state", lambda m: setattr(self, "state", m.data), latched)
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self.create_subscription(DiagnosticArray, "/diagnostics", lambda m: setattr(self, "diag", m), 10)
        self.cmd_pub = self.create_publisher(JointState, f"{NS}/command", 10)
        self.hb_pub = self.create_publisher(Empty, f"{NS}/heartbeat", 10)
        self.heartbeat_on = False
        self._last_hb = 0.0
        self.triggers = {n: self.create_client(Trigger, f"{NS}/{n}") for n in ("start", "stop", "reset", "estop")}
        self.disconnect = self.create_client(SetBool, f"{NS}/fake/disconnect")

    def _on_js(self, m):
        self.joints = dict(zip(m.name, m.position))

    def _spin_step(self):
        # Heartbeats are sent here rather than from an rclpy timer: spin_once serves one
        # ready entity per call and the 50 Hz joint_states would starve a timer.
        now = time.monotonic()
        if self.heartbeat_on and now - self._last_hb >= 0.1:
            self.hb_pub.publish(Empty())
            self._last_hb = now
        rclpy.spin_once(self, timeout_sec=0.02)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._spin_step()

    def wait_state(self, target, timeout):
        start = time.monotonic()
        while self.state != target and time.monotonic() - start < timeout:
            self._spin_step()
        return time.monotonic() - start

    def call(self, client, req):
        fut = client.call_async(req)
        end = time.monotonic() + 5.0
        while not fut.done() and time.monotonic() < end:
            self._spin_step()
        return fut.result()

    def trigger(self, name):
        r = self.call(self.triggers[name], Trigger.Request())
        print(f"   call {name:5s} -> {r.message if r else 'no response'}")
        self.spin_for(0.3)

    def set_disconnected(self, value):
        self.call(self.disconnect, SetBool.Request(data=value))

    def command(self, joint, rad):
        self.cmd_pub.publish(JointState(name=[joint], position=[rad]))

    def diag_line(self):
        if not self.diag or not self.diag.status:
            return "none received"
        s = self.diag.status[0]
        level = {0: "OK", 1: "WARN", 2: "ERROR"}.get(int.from_bytes(s.level, "little") if isinstance(s.level, bytes) else s.level, "?")
        vals = ", ".join(f"{kv.key}={kv.value}" for kv in s.values)
        return f"{level} {s.message} ({vals})"


def main():
    driver = subprocess.Popen(
        ["ros2", "run", "sts3215_ros2", "driver_node", "--ros-args",
         "-p", "use_fake_bus:=true",
         "-p", "joint_names:=[shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper]"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    rclpy.init()
    demo = Demo()
    try:
        for c in list(demo.triggers.values()) + [demo.disconnect]:
            if not c.wait_for_service(timeout_sec=15.0):
                print("driver services did not appear")
                return 1
        demo.spin_for(1.0)

        print(f"1) state at launch: {demo.state}")
        demo.heartbeat_on = True
        demo.spin_for(0.5)
        demo.trigger("start")

        print("2) command shoulder_pan -> 0.5 rad")
        demo.command("shoulder_pan", 0.5)
        demo.spin_for(2.0)
        print(f"   shoulder_pan = {demo.joints.get('shoulder_pan', float('nan')):.3f} rad, state {demo.state}")

        print("3) controller stops sending heartbeats")
        demo.heartbeat_on = False
        waited = demo.wait_state("FAULT", 5.0)
        demo.spin_for(0.5)
        print(f"   state {demo.state} after {waited:.2f} s, shoulder_pan held at "
              f"{demo.joints.get('shoulder_pan', float('nan')):.3f} rad")
        demo.trigger("start")
        demo.trigger("reset")

        print("4) servos disconnect while ACTIVE")
        demo.heartbeat_on = True
        demo.spin_for(0.5)
        demo.trigger("start")
        demo.set_disconnected(True)
        waited = demo.wait_state("FAULT", 5.0)
        print(f"   state {demo.state} after {waited:.2f} s")
        demo.spin_for(1.2)
        print(f"   diagnostics: {demo.diag_line()}")
        demo.set_disconnected(False)
        demo.spin_for(0.3)
        demo.trigger("reset")

        print("5) e-stop")
        demo.trigger("start")
        demo.trigger("estop")
        demo.trigger("stop")
        demo.trigger("reset")
        print(f"   final state {demo.state}")
        return 0
    finally:
        demo.heartbeat_on = False
        demo.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(driver.pid, signal.SIGINT)
            out, _ = driver.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(driver.pid, signal.SIGKILL)
            out, _ = driver.communicate()
        print("--- driver log")
        for line in out.splitlines():
            if "[sts3215_driver]" in line:
                print("   " + line.split("] [sts3215_driver]: ", 1)[-1] if "]: " in line else line)


if __name__ == "__main__":
    sys.exit(main())
