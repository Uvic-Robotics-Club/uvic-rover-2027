#!/usr/bin/env python3
"""
E-Stop and watchdog integration tests for rover_arm (sim backend).

    launch_test src/rover_arm/test/test_arm_safety.py
    ARM_TEST_ONLY=test_name launch_test ...        # run one test (comma-separate several)

CMakeLists.txt:  add_ros_isolated_launch_test(test/test_arm_safety.py TIMEOUT 300)
package.xml:     <test_depend> ros_testing, launch_testing_ament_cmake,
                               launch_testing_ros, diagnostic_msgs

Rules that keep these tests meaningful:
  * Commands are STREAMED whenever a test needs "continued input", so the 200 ms
    watchdog is never what stops the arm in an E-Stop test.
  * Every test starts from a known state (latch cleared, watchdog disarmed).
  * Each test shows the arm DID move (or the watchdog DID arm) before asserting
    that it stopped, so a dead arm cannot make a test pass.
  * Only received messages feed the watchdog: one IK goal then silence is stopped.
"""

import os
import threading
import time
import unittest
import xml.etree.ElementTree as ET

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

JOINTS = ["turret_joint", "shoulder_joint", "elbow_joint",
          "wrist_roll_joint", "wrist_pitch_joint", "hand_joint"]
SHOULDER = "shoulder_joint"
# Bent, non-singular pose (calibrated home). IK cannot move from the all-zero pose.
PARK = dict(zip(JOINTS, [0.20944, 0.174533, 0.872665, -0.785398, -0.523599, 0.0]))
IK_DELTA = (0.0, 0.0, 0.08)            # tool-tip move (m) for IK goals; adjust if unreachable

ESTOP_LIMIT_S = 0.5                    # FR-1.4.1
WD_MIN_S, WD_MAX_S = 0.19, 0.45        # FR-1.4.3: 0.2 s timeout, with CI slack
EPS = 0.002                            # rad change between samples that counts as "moving"
HOLD_TOL = 0.005                       # rad of drift allowed while "held"

URDF = open(os.path.join(get_package_share_directory("rover_arm"),
                         "urdf", "rover_arm.urdf"), encoding="utf-8").read()


def limits(joint):
    """(lower, upper) from the URDF; a wide default if the joint has none."""
    lim = ET.fromstring(URDF).find(f"./joint[@name='{joint}']/limit")
    if lim is None or "lower" not in lim.attrib:
        return -3.0, 3.0
    return float(lim.attrib["lower"]), float(lim.attrib["upper"])


def wait_for(pred, timeout, msg, poll=0.01):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        time.sleep(poll)
    raise AssertionError(msg() if callable(msg) else msg)


def generate_test_description():
    node = launch_ros.actions.Node(
        package="rover_arm", executable="arm_control_node", name="arm_control_node",
        output="screen",
        parameters=[{"backend": "sim", "publish_rate_hz": 20.0, "robot_description": URDF}])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]), {"arm_node": node}


class TestArmSafety(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    # ---- fixture ----------------------------------------------------------
    def setUp(self):
        only = os.environ.get("ARM_TEST_ONLY")
        if only and not any(n in self.id() for n in only.split(",")):
            self.skipTest("filtered out by ARM_TEST_ONLY")

        self.lock = threading.Lock()
        self.samples, self.diags, self.ee = [], [], None   # (t, {joint: pos}), (t, status), (x, y, z)
        self.streams, self.last_pub = [], None
        self.node = Node("arm_safety_test")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.addCleanup(self._cleanup)

        n = self.node
        n.create_subscription(JointState, "/arm/joint_states", self._on_joints, 10)
        n.create_subscription(DiagnosticArray, "/diagnostics", self._on_diag, 10)
        n.create_subscription(PoseStamped, "/arm/end_effector_pose", self._on_ee, 10)
        self.pubs = {
            "joint": n.create_publisher(JointState, "/arm/cmd_joint", 10),
            "relative": n.create_publisher(JointState, "/arm/cmd_joint_relative", 10),
            "ik": n.create_publisher(PoseStamped, "/arm/cmd_ik_pose", 10),
            "estop": n.create_publisher(Bool, "/system/estop", 10),
        }
        self.clear_client = n.create_client(Trigger, "/arm_control_node/clear_estop")
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()

        wait_for(lambda: all(p.get_subscription_count() for p in self.pubs.values())
                 and self.samples, 15, "arm_control_node did not become ready")
        self.reset()

    def _cleanup(self):
        for s in list(self.streams):
            self.stop_stream(s)
        self.executor.shutdown()
        self.spin_thread.join(timeout=2.0)
        self.node.destroy_node()

    def _on_joints(self, m):
        with self.lock:
            self.samples.append((time.monotonic(), dict(zip(m.name, m.position))))

    def _on_diag(self, m):
        t = time.monotonic()
        with self.lock:
            self.diags.extend((t, s) for s in m.status)

    def _on_ee(self, m):
        p = m.pose.position
        self.ee = (p.x, p.y, p.z)

    # ---- state ------------------------------------------------------------
    def pos(self, joint=SHOULDER):
        with self.lock:
            return self.samples[-1][1][joint]

    def all_pos(self):
        with self.lock:
            return dict(self.samples[-1][1])

    def travel(self, since):
        """Total joint motion (rad) since a snapshot from all_pos()."""
        now = self.all_pos()
        return sum(abs(now[j] - since[j]) for j in JOINTS)

    def stationary(self, quiet=0.3):
        cutoff = time.monotonic() - quiet
        with self.lock:
            snap = [s for s in self.samples if s[0] >= cutoff]
        return len(snap) >= 2 and all(
            abs(b[1][j] - a[1][j]) <= EPS for a, b in zip(snap, snap[1:]) for j in JOINTS)

    def motion_times(self, joint, since, until=None):
        with self.lock:
            snap = list(self.samples)
        return [b[0] for a, b in zip(snap, snap[1:])
                if b[0] >= since and (until is None or b[0] <= until)
                and abs(b[1][joint] - a[1][joint]) > EPS]

    def watchdog_events(self, since):
        with self.lock:
            return [(t, s) for t, s in self.diags
                    if t >= since and s.name == "arm_command_watchdog"]

    # ---- commands ---------------------------------------------------------
    def cmd_joint(self, positions, topic="joint"):
        m = JointState()
        m.name, m.position = list(positions), [float(v) for v in positions.values()]
        self.pubs[topic].publish(m)

    def cmd_ik(self, xyz):
        m = PoseStamped()
        m.header.frame_id = "base_link"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz
        m.pose.orientation.w = 1.0
        self.pubs["ik"].publish(m)

    def estop(self, value):
        self.pubs["estop"].publish(Bool(data=value))

    def clear_estop(self):
        wait_for(self.clear_client.service_is_ready, 5, "clear_estop service not available")
        fut = self.clear_client.call_async(Trigger.Request())
        wait_for(fut.done, 5, "clear_estop call timed out")
        return fut.result()

    def stream(self, fn, hz=20.0):
        """Call fn() at hz in a thread; self.last_pub is the time of the latest call."""
        stop = threading.Event()

        def run():
            period, nxt = 1.0 / hz, time.monotonic()
            while not stop.is_set():
                fn()
                self.last_pub = time.monotonic()
                nxt += period
                stop.wait(max(0.0, nxt - time.monotonic()))

        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        self.streams.append((stop, thread))
        return self.streams[-1]

    def stop_stream(self, s):
        s[0].set()
        s[1].join(1.0)
        if s in self.streams:
            self.streams.remove(s)

    # ---- known-state helpers ----------------------------------------------
    def disarm(self):
        """Clear the latch (which also disarms the watchdog) and drop old diagnostics."""
        r = self.clear_estop()
        self.assertTrue(r.success, f"clear_estop failed during reset: {r.message}")
        time.sleep(0.15)
        with self.lock:
            self.diags.clear()

    def reset(self):
        for s in list(self.streams):
            self.stop_stream(s)
        self.estop(False)
        time.sleep(0.1)
        self.cmd_joint({SHOULDER: self.pos()})   # a joint command cancels any leftover IK goal
        time.sleep(0.1)
        self.disarm()

    def go_to(self, targets, tol=0.03, timeout=30.0):
        s = self.stream(lambda: self.cmd_joint(targets))
        try:
            wait_for(lambda: all(abs(self.pos(j) - v) <= tol for j, v in targets.items()),
                     timeout, lambda: "arm did not reach the park pose; still off by "
                     + ", ".join(f"{j} {v - self.pos(j):+.2f}" for j, v in targets.items()
                                 if abs(v - self.pos(j)) > tol))
            wait_for(lambda: self.stationary(0.2), 3.0, "arm did not settle")
        finally:
            self.stop_stream(s)
        self.disarm()

    def park_for_ik(self):
        """Park at PARK and return the tool-tip XYZ."""
        self.go_to(PARK)
        self.ee = None
        wait_for(lambda: self.ee is not None, 3.0, "no /arm/end_effector_pose: is IK ready?")
        return self.ee

    def far_command(self):
        """Park the shoulder low, send ONE command toward the top. Returns (t_cmd, target, start)."""
        lo, hi = limits(SHOULDER)
        self.go_to({SHOULDER: lo + 0.05})
        start, target, t_cmd = self.pos(), hi - 0.05, time.monotonic()
        self.cmd_joint({SHOULDER: target})
        return t_cmd, target, start

    def expect_watchdog(self, since, timeout=1.5):
        """Wait for the diagnostic; check content and that it came 0.19-0.45 s after `since`."""
        wait_for(lambda: self.watchdog_events(since), timeout,
                 "watchdog did not publish an arm_command_watchdog diagnostic")
        t, status = self.watchdog_events(since)[0]
        self.assertEqual(status.level, DiagnosticStatus.ERROR)
        self.assertEqual(status.hardware_id, "rover_arm")
        self.assertEqual({kv.key: kv.value for kv in status.values}.get("timeout_ms"), "200")
        self.assertTrue(WD_MIN_S <= t - since <= WD_MAX_S,
                        f"watchdog fired {t - since:.3f}s after the last command "
                        f"(want {WD_MIN_S}-{WD_MAX_S}s)")

    # =======================================================================
    # E-Stop
    # =======================================================================
    def test_estop_halts_all_joints_within_limit(self):
        """FR-1.4.1: every joint is stationary within 0.5 s, while commands keep streaming."""
        # A short, identical 0.9 rad move for every joint, centred on zero and far from any limit.
        starts = {j: -0.45 for j in JOINTS}
        targets = {j: 0.45 for j in JOINTS}
        self.go_to(starts)
        self.stream(lambda: self.cmd_joint(targets))
        wait_for(lambda: all(abs(self.pos(j) - starts[j]) >= 0.1 for j in JOINTS), 5.0,
                 "not every joint was moving before the E-Stop")

        t0 = time.monotonic()
        self.estop(True)
        time.sleep(1.0)

        report = []
        for j in JOINTS:
            self.assertTrue(self.motion_times(j, t0 - 0.25, t0),
                            f"{j} was not moving at the E-Stop; test is vacuous")
            moving = self.motion_times(j, t0)
            latency = max(moving) - t0 if moving else 0.0
            report.append(f"{j}: {latency * 1000:.0f} ms")
            self.assertLessEqual(latency, ESTOP_LIMIT_S, f"{j} took {latency:.3f}s to stop")
            self.assertGreater(abs(targets[j] - self.pos(j)), 0.05,
                               f"{j} reached its target; the E-Stop did not stop it")
        print("\n[E-Stop latency] " + ", ".join(report) + "  (resolution 50 ms)", flush=True)
        self.assertTrue(self.stationary(0.3), "arm still moving after the E-Stop")

    def test_latch_ignores_every_command_type_and_survives_release(self):
        """While latched, joint / relative / IK commands do nothing, even after /system/estop is released."""
        _, hi = limits(SHOULDER)
        for kind in ("joint", "relative", "ik"):
            with self.subTest(kind=kind):
                self.reset()
                goal = tuple(a + d for a, d in zip(self.park_for_ik(), IK_DELTA))
                send = {"joint": lambda: self.cmd_joint({SHOULDER: hi - 0.05}),
                        "relative": lambda: self.cmd_joint({SHOULDER: 0.02}, "relative"),
                        "ik": lambda: self.cmd_ik(goal)}[kind]
                before = self.all_pos()
                self.stream(send)
                wait_for(lambda: self.travel(before) >= 0.02, 3.0,
                         f"{kind} commands did not move the arm before the E-Stop")

                self.estop(True)
                time.sleep(0.4)
                held = self.all_pos()
                self.estop(False)                 # release: the latch must stay
                time.sleep(1.0)
                self.assertLess(self.travel(held), 0.01,
                                f"{kind} commands moved the arm while latched")

    def test_clear_estop_rules(self):
        """clear_estop is refused while the signal is active; after it, nothing moves until a NEW command."""
        lo, hi = limits(SHOULDER)
        self.go_to({SHOULDER: lo + 0.05})
        start = self.pos()
        s = self.stream(lambda: self.cmd_joint({SHOULDER: hi - 0.05}))
        wait_for(lambda: abs(self.pos() - start) >= 0.1, 3.0, "arm did not start moving")

        self.estop(True)
        time.sleep(0.4)
        self.stop_stream(s)                       # the operator stops sending
        self.assertFalse(self.clear_estop().success,
                         "clear_estop must be refused while /system/estop is true")
        self.estop(False)
        time.sleep(0.1)
        held, t_clear = self.pos(), time.monotonic()
        self.assertTrue(self.clear_estop().success)
        time.sleep(1.0)                           # no new commands
        self.assertAlmostEqual(self.pos(), held, delta=HOLD_TOL,
                               msg="arm moved toward a stale target after clear_estop")
        self.assertEqual(self.watchdog_events(t_clear), [],
                         "watchdog fired after clear_estop without a new command")

        self.stream(lambda: self.cmd_joint({SHOULDER: hi - 0.05}))   # positive control
        wait_for(lambda: abs(self.pos() - held) >= 0.05, 1.5,
                 "arm did not move on a fresh command after clear_estop")

    # =======================================================================
    # Watchdog
    # =======================================================================
    def test_watchdog_stops_arm_once_in_window(self):
        """FR-1.4.3: one command then silence -> one ERROR diagnostic 0.19-0.45 s later, arm stopped."""
        t_cmd, target, start = self.far_command()
        self.expect_watchdog(t_cmd)
        self.assertGreater(abs(self.pos() - start), 0.01, "arm never moved; test is vacuous")
        time.sleep(0.2)
        p = self.pos()
        time.sleep(0.4)
        self.assertAlmostEqual(self.pos(), p, delta=HOLD_TOL, msg="arm kept moving after the timeout")
        self.assertGreater(abs(target - self.pos()), 0.5,
                           "arm reached its target; the watchdog did not stop it")
        self.assertEqual(len(self.watchdog_events(t_cmd)), 1, "watchdog must fire once per timeout")

    def test_watchdog_fed_by_each_command_type(self):
        """Streaming joint, relative or IK messages keeps it quiet; silence then trips it."""
        _, hi = limits(SHOULDER)
        for kind in ("joint", "relative", "ik"):
            with self.subTest(kind=kind):
                self.reset()
                origin = self.park_for_ik()
                # The IK goal is the CURRENT pose: it needs no solve, so only the message itself can feed the watchdog.
                send = {"joint": lambda: self.cmd_joint({SHOULDER: hi - 0.05}),
                        "relative": lambda: self.cmd_joint({SHOULDER: 0.01}, "relative"),
                        "ik": lambda: self.cmd_ik(origin)}[kind]
                t0 = time.monotonic()
                s = self.stream(send)
                time.sleep(1.0)
                self.assertEqual(self.watchdog_events(t0), [],
                                 f"watchdog fired while {kind} commands were streaming")
                self.stop_stream(s)
                self.expect_watchdog(self.last_pub)   # also proves the stream armed it

    def test_invalid_commands_do_not_feed_watchdog(self):
        bad = {"unknown joint": lambda: self.cmd_joint({"not_a_joint": 0.2}),
               "empty message": lambda: self.pubs["joint"].publish(JointState()),
               "size mismatch": lambda: self.pubs["joint"].publish(
                   JointState(name=[SHOULDER], position=[0.1, 0.2]))}
        for label, send in bad.items():
            with self.subTest(label):
                self.reset()
                t_cmd, _, _ = self.far_command()
                s = self.stream(send)
                try:
                    self.expect_watchdog(t_cmd)
                finally:
                    self.stop_stream(s)

    def test_watchdog_recovers_on_next_command_and_rearms(self):
        t_cmd, target, _ = self.far_command()
        self.expect_watchdog(t_cmd)
        wait_for(lambda: self.stationary(0.3), 2.0, "arm did not stop after the watchdog")
        held, t_resume = self.pos(), time.monotonic()
        s = self.stream(lambda: self.cmd_joint({SHOULDER: target}), hz=10.0)
        wait_for(lambda: abs(self.pos() - held) >= 0.05, 1.5, "arm did not resume after a trip")
        self.assertEqual(self.watchdog_events(t_resume), [],
                         "watchdog fired again while commands were streaming")
        self.stop_stream(s)
        self.expect_watchdog(self.last_pub)           # and it re-armed

    def test_single_ik_goal_is_stopped_by_watchdog(self):
        """Only received messages feed the watchdog: ONE IK goal then silence stops the arm short."""
        origin = self.park_for_ik()
        t0 = time.monotonic()
        self.cmd_ik(tuple(a + d for a, d in zip(origin, IK_DELTA)))
        self.expect_watchdog(t0)
        time.sleep(0.2)
        self.assertTrue(self.stationary(0.15), "arm still moving after the watchdog fired")
        moved = sum((a - b) ** 2 for a, b in zip(self.ee, origin)) ** 0.5
        self.assertGreater(moved, 0.001, "IK never moved the arm; test is vacuous")
        self.assertLess(moved, 0.04, "arm was not stopped short of the goal")

    # =======================================================================
    # E-Stop / watchdog interaction
    # =======================================================================
    def test_watchdog_silent_while_latched_and_disarmed_after_clear(self):
        lo, hi = limits(SHOULDER)
        self.go_to({SHOULDER: lo + 0.05})
        s = self.stream(lambda: self.cmd_joint({SHOULDER: hi - 0.05}))
        wait_for(lambda: abs(self.pos() - (lo + 0.05)) >= 0.05, 3.0,
                 "commands were not accepted, so the watchdog was never armed")
        self.stop_stream(s)
        t_last = self.last_pub

        self.estop(True)                          # inside the 200 ms window
        time.sleep(0.8)
        self.assertEqual(self.watchdog_events(t_last), [], "watchdog published while latched")

        self.estop(False)
        time.sleep(0.1)
        t_clear = time.monotonic()
        self.assertTrue(self.clear_estop().success)
        time.sleep(0.8)                           # no commands after clear
        self.assertEqual(self.watchdog_events(t_clear), [],
                         "watchdog fired after clear_estop without a new command")


@launch_testing.post_shutdown_test()
class TestArmNodeExit(unittest.TestCase):
    def test_arm_node_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)