#!/usr/bin/env python3
"""
ROS 2 integration tests for rover_arm: joint limits, E-Stop, watchdog.

Run (after `colcon build --symlink-install` and sourcing install/setup.bash):

    colcon test --packages-select rover_arm --event-handlers console_direct+
    colcon test-result --verbose

Fast iteration on this file only:

    launch_test src/rover_arm/test/test_arm_safety.py

CMakeLists.txt:

    if(BUILD_TESTING)
      find_package(ros_testing REQUIRED)
      add_ros_isolated_launch_test(test/test_arm_safety.py TIMEOUT 300)
    endif()

package.xml:

    <test_depend>ros_testing</test_depend>
    <test_depend>launch_testing_ament_cmake</test_depend>
    <test_depend>launch_testing_ros</test_depend>
    <test_depend>diagnostic_msgs</test_depend>
    <test_depend>xacro</test_depend>   <!-- only if your URDF is a xacro -->

Design rules that make these tests meaningful:
  * Commands are STREAMED (20-30 Hz) whenever a test needs "continued input",
    so the 200 ms watchdog cannot be what stops the arm in an E-Stop test.
  * Every test starts from a known state (latch cleared, watchdog disarmed,
    arm parked at a known pose), so tests do not depend on each other.
  * Timing is measured from timestamped feedback samples, not from a
    "wait until it looks stopped" loop.
  * Each test has a positive control (the arm demonstrably moves when it
    should), so a dead arm cannot make a "did not move" assertion pass.
"""

import functools
import glob
import os
import subprocess
import threading
import time
import unittest
import xml.etree.ElementTree as ET

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


# --------------------------------------------------------------------------
# Constants
# --------------------------------------------------------------------------
JOINTS = [
    "turret_joint",
    "shoulder_joint",
    "elbow_joint",
    "wrist_roll_joint",
    "wrist_pitch_joint",
    "hand_joint",
]
ARM_JOINT = "shoulder_joint"          # joint used for E-Stop / watchdog tests

FEEDBACK_PERIOD_S = 0.05              # publish_rate_hz = 20
MOVE_EPS_RAD = 0.002                  # per-sample change that counts as "moving"
HOLD_TOL_RAD = 0.005                  # allowed drift while "held"
LIMIT_TOL_RAD = 0.01                  # allowed numerical overshoot of a limit

ESTOP_LIMIT_S = 0.5                   # FR-1.4.1
WATCHDOG_TIMEOUT_S = 0.2              # FR-1.4.3
WATCHDOG_MIN_S = 0.19                 # fired "suspiciously early" below this
WATCHDOG_MAX_S = 0.45                 # fired "too late" above this (CI slack)

SIM_MAX_SPEED = 1.0                   # rad/s (README: trapezoidal, <= 1 rad/s)
SPEED_TOL = 1.10                      # 10 % slack for sample-time jitter
MIN_SPAN_RAD = 1.1                    # ARM_JOINT range needed for E-Stop tests


# --------------------------------------------------------------------------
# URDF discovery (the node needs robot_description; tests need the limits)
# --------------------------------------------------------------------------
@functools.lru_cache(maxsize=1)
def _robot_description():
    """Find the installed arm URDF/xacro and return its expanded XML."""
    share_dir = get_package_share_directory("rover_arm")
    urdf_dir = os.path.join(share_dir, "urdf")

    candidates = []
    for pattern in ("**/*.urdf", "**/*.urdf.xacro", "**/*.xacro"):
        candidates.extend(glob.glob(os.path.join(urdf_dir, pattern), recursive=True))
    candidates = sorted(set(candidates), key=lambda p: (p.endswith(".xacro"), p))

    for path in candidates:
        try:
            if path.endswith(".xacro"):
                try:
                    import xacro
                    description = xacro.process_file(path).toxml()
                except ImportError:
                    description = subprocess.check_output(["xacro", path], text=True)
            else:
                with open(path, "r", encoding="utf-8") as f:
                    description = f.read()

            root = ET.fromstring(description)
            joint = root.find(f"./joint[@name='{ARM_JOINT}']")
            limit = joint.find("limit") if joint is not None else None
            if limit is not None and "lower" in limit.attrib and "upper" in limit.attrib:
                return description
        except (ET.ParseError, OSError, subprocess.CalledProcessError):
            continue

    raise RuntimeError(
        f"Could not find an installed URDF/xacro containing limited joint "
        f"'{ARM_JOINT}'. Check rover_arm/urdf and the package install rules."
    )


def _joint_limits(joint_name):
    """Return (lower, upper) for a joint, or None if it has no position limits."""
    root = ET.fromstring(_robot_description())
    joint = root.find(f"./joint[@name='{joint_name}']")
    if joint is None:
        raise AssertionError(f"URDF does not contain joint '{joint_name}'")
    limit = joint.find("limit")
    if (
        joint.get("type") == "continuous"
        or limit is None
        or "lower" not in limit.attrib
        or "upper" not in limit.attrib
    ):
        return None
    return float(limit.attrib["lower"]), float(limit.attrib["upper"])


def _wait_for(predicate, timeout, message, poll=0.01):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(poll)
    raise AssertionError(message)


# --------------------------------------------------------------------------
# Launch description
# --------------------------------------------------------------------------
def generate_test_description():
    arm_node = launch_ros.actions.Node(
        package="rover_arm",
        executable="arm_control_node",
        name="arm_control_node",
        output="screen",
        parameters=[{
            "backend": "sim",
            "publish_rate_hz": 20.0,
            "robot_description": _robot_description(),
        }],
    )
    return (
        launch.LaunchDescription([arm_node, launch_testing.actions.ReadyToTest()]),
        {"arm_node": arm_node},
    )


# --------------------------------------------------------------------------
# Tests
# --------------------------------------------------------------------------
class TestArmSafety(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    # ---- fixture ----------------------------------------------------------
    def setUp(self):
        self._lock = threading.Lock()
        self._samples = []        # (monotonic_time, {joint: position})
        self._diagnostics = []    # (monotonic_time, DiagnosticStatus)
        self._ee = None           # latest end-effector (x, y, z)
        self._streams = []

        self.node = Node("arm_safety_integration_test")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.addCleanup(self._cleanup)

        self.node.create_subscription(JointState, "/arm/joint_states", self._on_joint_state, 10)
        self.node.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)
        self.node.create_subscription(PoseStamped, "/arm/end_effector_pose", self._on_ee, 10)

        self.joint_pub = self.node.create_publisher(JointState, "/arm/cmd_joint", 10)
        self.relative_pub = self.node.create_publisher(JointState, "/arm/cmd_joint_relative", 10)
        self.ik_pub = self.node.create_publisher(PoseStamped, "/arm/cmd_ik_pose", 10)
        self.estop_pub = self.node.create_publisher(Bool, "/system/estop", 10)
        self.clear_client = self.node.create_client(Trigger, "/arm_control_node/clear_estop")

        # Spin in a background thread so sample timestamps are taken when the
        # message arrives, not whenever the test thread next calls spin_once().
        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()

        _wait_for(
            lambda: (
                self.joint_pub.get_subscription_count() > 0
                and self.relative_pub.get_subscription_count() > 0
                and self.ik_pub.get_subscription_count() > 0
                and self.estop_pub.get_subscription_count() > 0
                and self._have_samples()
            ),
            timeout=15.0,
            message="arm_control_node did not become ready",
        )
        self._reset_arm_state()

    def _cleanup(self):
        self._stop_all_streams()
        self.executor.shutdown()
        self._spin_thread.join(timeout=2.0)
        self.node.destroy_node()

    # ---- callbacks ----------------------------------------------------------
    def _on_joint_state(self, msg):
        now = time.monotonic()
        with self._lock:
            self._samples.append((now, dict(zip(msg.name, msg.position))))

    def _on_diagnostics(self, msg):
        now = time.monotonic()
        with self._lock:
            for status in msg.status:
                self._diagnostics.append((now, status))

    def _on_ee(self, msg):
        p = msg.pose.position
        self._ee = (p.x, p.y, p.z)

    # ---- state access -------------------------------------------------------
    def _have_samples(self):
        with self._lock:
            return bool(self._samples)

    def _latest(self, joint=ARM_JOINT):
        with self._lock:
            self.assertTrue(self._samples, "No joint feedback received")
            positions = self._samples[-1][1]
        self.assertIn(joint, positions, f"No feedback for {joint}")
        return positions[joint]

    def _all_positions(self):
        with self._lock:
            return dict(self._samples[-1][1])

    def _samples_since(self, since):
        with self._lock:
            return [s for s in self._samples if s[0] >= since]

    def _motion_times(self, joint, since, until=None):
        """Times of samples (>= since) whose position changed by > MOVE_EPS."""
        with self._lock:
            snap = list(self._samples)
        times = []
        for prev, cur in zip(snap, snap[1:]):
            if cur[0] < since:
                continue
            if until is not None and cur[0] > until:
                break
            if abs(cur[1][joint] - prev[1][joint]) > MOVE_EPS_RAD:
                times.append(cur[0])
        return times

    def _is_stationary(self, joints, quiet):
        """True if all `joints` were still for the last `quiet` seconds of feedback."""
        cutoff = time.monotonic() - quiet
        with self._lock:
            snap = [s for s in self._samples if s[0] >= cutoff]
        if len(snap) < max(2, int(quiet / FEEDBACK_PERIOD_S * 0.5)):
            return False
        return all(
            abs(b[1][j] - a[1][j]) <= MOVE_EPS_RAD
            for a, b in zip(snap, snap[1:]) for j in joints
        )

    def _limits(self, joint=ARM_JOINT):
        limits = _joint_limits(joint)
        self.assertIsNotNone(limits, f"{joint} has no position limits in the URDF")
        return limits

    # ---- diagnostics --------------------------------------------------------
    def _clear_diagnostics(self):
        with self._lock:
            self._diagnostics.clear()

    def _watchdog_events(self, since):
        with self._lock:
            return [
                (t, s) for t, s in self._diagnostics
                if t >= since and s.name == "arm_command_watchdog"
            ]

    def _wait_for_watchdog(self, since, timeout=1.5):
        _wait_for(
            lambda: bool(self._watchdog_events(since)),
            timeout,
            "Watchdog did not publish an arm_command_watchdog diagnostic",
        )
        return self._watchdog_events(since)[0]

    def _assert_watchdog_status(self, status):
        self.assertEqual(status.level, DiagnosticStatus.ERROR)
        self.assertEqual(status.hardware_id, "rover_arm")
        values = {kv.key: kv.value for kv in status.values}
        self.assertEqual(values.get("timeout_ms"), str(int(WATCHDOG_TIMEOUT_S * 1000)))

    def _assert_watchdog_timing(self, elapsed):
        self.assertGreaterEqual(
            elapsed, WATCHDOG_MIN_S, f"Watchdog fired too early ({elapsed:.3f}s)")
        self.assertLessEqual(
            elapsed, WATCHDOG_MAX_S, f"Watchdog fired too late ({elapsed:.3f}s)")

    # ---- publishing / streaming --------------------------------------------
    def _publish_joint_command(self, joint, position):
        msg = JointState()
        msg.name = [joint]
        msg.position = [float(position)]
        self.joint_pub.publish(msg)

    def _publish_relative(self, joint, delta):
        msg = JointState()
        msg.name = [joint]
        msg.position = [float(delta)]
        self.relative_pub.publish(msg)

    def _publish_estop(self, value):
        self.estop_pub.publish(Bool(data=value))

    def _start_stream(self, publish_fn, hz=10.0):
        stop = threading.Event()

        def run():
            period = 1.0 / hz
            next_t = time.monotonic()
            while not stop.is_set():
                publish_fn()
                next_t += period
                delay = next_t - time.monotonic()
                if delay > 0:
                    stop.wait(delay)

        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        stream = (stop, thread)
        self._streams.append(stream)
        return stream

    def _stop_stream(self, stream):
        stop, thread = stream
        stop.set()
        thread.join(timeout=1.0)
        if stream in self._streams:
            self._streams.remove(stream)

    def _stop_all_streams(self):
        for stream in list(self._streams):
            self._stop_stream(stream)

    def _call_clear_estop(self, timeout=5.0):
        _wait_for(self.clear_client.service_is_ready, timeout,
                  "clear_estop service was not available")
        future = self.clear_client.call_async(Trigger.Request())
        _wait_for(future.done, timeout, "clear_estop service call timed out")
        return future.result()

    # ---- known-state helpers -----------------------------------------------
    def _disarm_and_clear(self):
        """Clear the latch (which also disarms the watchdog) and drop old diagnostics."""
        response = self._call_clear_estop()
        self.assertTrue(response.success, f"clear_estop failed during reset: {response.message}")
        time.sleep(0.15)
        self._clear_diagnostics()

    def _reset_arm_state(self):
        self._stop_all_streams()
        self._publish_estop(False)
        time.sleep(0.1)
        self._disarm_and_clear()

    def _go_to(self, joint, target, tol=0.02, timeout=10.0):
        """Stream commands until `joint` is parked at `target`, then disarm the watchdog."""
        stream = self._start_stream(lambda: self._publish_joint_command(joint, target))
        try:
            _wait_for(lambda: abs(self._latest(joint) - target) <= tol, timeout,
                      f"{joint} did not reach {target:.3f} rad")
            _wait_for(lambda: self._is_stationary([joint], 0.2), 3.0,
                      f"{joint} did not settle at {target:.3f} rad")
        finally:
            self._stop_stream(stream)
        self._disarm_and_clear()

    def _single_command_far(self):
        """Park at the low end, send ONE command toward the high end. Returns (t_cmd, target, start)."""
        lower, upper = self._limits()
        self.assertGreaterEqual(
            upper - lower, MIN_SPAN_RAD,
            f"{ARM_JOINT} range too small for this test; change ARM_JOINT")
        self._go_to(ARM_JOINT, lower + 0.05)
        start = self._latest()
        target = upper - 0.05
        t_cmd = time.monotonic()
        self._publish_joint_command(ARM_JOINT, target)
        return t_cmd, target, start

    # =======================================================================
    # E-Stop
    # =======================================================================
    def test_estop_stops_motion_within_limit(self):
        """FR-1.4.1: halt <= 0.5 s, measured while commands keep streaming."""
        lower, upper = self._limits()
        self.assertGreaterEqual(upper - lower, MIN_SPAN_RAD,
                                f"{ARM_JOINT} range too small for this test")
        target = upper - 0.05
        self._go_to(ARM_JOINT, lower + 0.05)
        start = self._latest()

        # Stream for the whole test so the watchdog can never be the thing that stops the arm.
        self._start_stream(lambda: self._publish_joint_command(ARM_JOINT, target))
        _wait_for(lambda: abs(self._latest() - start) >= 0.10, 3.0,
                  "Arm did not start moving before E-Stop")

        t0 = time.monotonic()
        self._publish_estop(True)
        time.sleep(1.0)

        # Positive control: it was really moving right before the E-Stop.
        self.assertTrue(
            self._motion_times(ARM_JOINT, since=t0 - 0.25, until=t0),
            "Arm was not moving at the moment of E-Stop; test is vacuous")
        # Enough feedback arrived to trust the measurement (20 Hz * 1 s = 20).
        self.assertGreaterEqual(len(self._samples_since(t0)), 10,
                                "Too little feedback after E-Stop to measure latency")

        motion = self._motion_times(ARM_JOINT, since=t0)
        latency = (max(motion) - t0) if motion else 0.0
        print(f"\n[E-Stop latency] {latency * 1000:.0f} ms "
              f"(limit {ESTOP_LIMIT_S * 1000:.0f} ms, feedback resolution "
              f"{FEEDBACK_PERIOD_S * 1000:.0f} ms)", flush=True)

        self.assertLessEqual(latency, ESTOP_LIMIT_S,
                             f"E-Stop latency {latency:.3f}s exceeds {ESTOP_LIMIT_S}s")
        self.assertTrue(self._is_stationary([ARM_JOINT], 0.3), "Arm is not stationary after E-Stop")
        # It stopped because of the E-Stop, not because it arrived.
        self.assertGreater(abs(target - self._latest()), 0.2,
                           "Arm reached its target; stop was not caused by E-Stop")

    def test_estop_latch_holds_under_continued_commands_until_clear(self):
        """Latch survives continued /arm/cmd_joint input AND signal release; only clear_estop frees it."""
        lower, upper = self._limits()
        target = upper - 0.05
        self._go_to(ARM_JOINT, lower + 0.05)
        start = self._latest()

        self._start_stream(lambda: self._publish_joint_command(ARM_JOINT, target))
        _wait_for(lambda: abs(self._latest() - start) >= 0.10, 3.0,
                  "Arm did not start moving before E-Stop")

        self._publish_estop(True)
        time.sleep(0.8)                       # let it stop (commands still streaming)
        held = self._latest()

        time.sleep(1.0)                       # 1 s of continued commands while latched
        self.assertAlmostEqual(self._latest(), held, delta=HOLD_TOL_RAD,
                               msg="Arm moved while E-Stop was active")

        rejected = self._call_clear_estop()
        self.assertFalse(rejected.success,
                         "clear_estop must reject while /system/estop is still true")
        time.sleep(0.3)
        self.assertAlmostEqual(self._latest(), held, delta=HOLD_TOL_RAD,
                               msg="Arm moved after a rejected clear")

        self._publish_estop(False)            # release the signal, commands still streaming
        time.sleep(1.0)
        self.assertAlmostEqual(self._latest(), held, delta=HOLD_TOL_RAD,
                               msg="Latch was lost when the E-Stop signal was released")

        cleared = self._call_clear_estop()
        self.assertTrue(cleared.success, cleared.message)
        _wait_for(lambda: abs(self._latest() - held) >= 0.05, 1.5,
                  "Arm did not resume after clear_estop")

    def test_estop_blocks_relative_commands(self):
        lower, _ = self._limits()
        self._go_to(ARM_JOINT, lower + 0.3)

        # Positive control: relative commands DO move the arm when not latched.
        before = self._latest()
        stream = self._start_stream(lambda: self._publish_relative(ARM_JOINT, 0.02), hz=10.0)
        time.sleep(0.5)
        self._stop_stream(stream)
        self.assertGreaterEqual(abs(self._latest() - before), 0.02,
                                "Relative commands did not move the arm (control failed)")
        _wait_for(lambda: self._is_stationary([ARM_JOINT], 0.2), 3.0, "Arm did not settle")

        self._publish_estop(True)
        time.sleep(0.3)
        held = self._latest()
        self._start_stream(lambda: self._publish_relative(ARM_JOINT, 0.02), hz=10.0)
        time.sleep(1.0)
        self.assertAlmostEqual(self._latest(), held, delta=HOLD_TOL_RAD,
                               msg="Relative commands moved the arm while E-Stop was latched")

    def test_estop_blocks_ik_goals(self):
        lower, upper = self._limits()
        self._go_to(ARM_JOINT, (lower + upper) / 2.0)

        try:
            _wait_for(lambda: self._ee is not None, 3.0, "no end-effector pose")
        except AssertionError:
            self.skipTest("IK solver not ready (no /arm/end_effector_pose)")

        def ik_goal(dz):
            base = self._ee
            msg = PoseStamped()
            msg.header.frame_id = "base_link"
            msg.pose.position.x, msg.pose.position.y = base[0], base[1]
            msg.pose.position.z = base[2] + dz
            msg.pose.orientation.w = 1.0
            return msg

        def motion_since(before):
            after = self._all_positions()
            return sum(abs(after[j] - before[j]) for j in JOINTS)

        # Positive control.
        before = self._all_positions()
        goal = ik_goal(0.03)
        stream = self._start_stream(lambda: self.ik_pub.publish(goal), hz=20.0)
        time.sleep(1.0)
        self._stop_stream(stream)
        if motion_since(before) < 0.01:
            self.skipTest("IK positive control did not move the arm "
                          "(IK not ready or goal unreachable); cannot test the latch")
        _wait_for(lambda: self._is_stationary(JOINTS, 0.3), 4.0, "Arm did not settle after IK")

        self._publish_estop(True)
        time.sleep(0.3)
        held = self._all_positions()
        goal = ik_goal(-0.03)
        self._start_stream(lambda: self.ik_pub.publish(goal), hz=20.0)
        time.sleep(1.0)
        self.assertLess(motion_since(held), 0.01,
                        "IK goal moved the arm while E-Stop was latched")

    # =======================================================================
    # Watchdog
    # =======================================================================
    def test_watchdog_fires_in_window_and_stops_arm(self):
        """FR-1.4.3: one valid command then silence -> diagnostic in [0.19, 0.45] s and arm stops."""
        t_cmd, target, start = self._single_command_far()
        t_diag, status = self._wait_for_watchdog(since=t_cmd)

        self._assert_watchdog_status(status)
        self._assert_watchdog_timing(t_diag - t_cmd)
        self.assertGreaterEqual(abs(self._latest() - start), 0.01,
                                "Arm never moved; test is vacuous")

        time.sleep(0.2)                       # stop + one feedback tick
        p1 = self._latest()
        time.sleep(0.4)
        self.assertAlmostEqual(self._latest(), p1, delta=HOLD_TOL_RAD,
                               msg="Arm kept moving after watchdog timeout")
        self.assertGreater(abs(target - self._latest()), 0.5,
                           "Arm reached its target; it was not stopped by the watchdog")

    def test_invalid_commands_do_not_refresh_watchdog(self):
        """Streams of invalid commands, started immediately, must not keep the watchdog quiet."""
        def size_mismatch():
            msg = JointState()
            msg.name = [ARM_JOINT]
            msg.position = [0.1, 0.2]
            self.joint_pub.publish(msg)

        cases = {
            "unknown_joint": lambda: self._publish_joint_command("not_a_real_joint", 0.25),
            "empty_message": lambda: self.joint_pub.publish(JointState()),
            "size_mismatch": size_mismatch,
        }
        for label, publish_invalid in cases.items():
            with self.subTest(case=label):
                self._reset_arm_state()
                t_cmd, _, _ = self._single_command_far()
                stream = self._start_stream(publish_invalid, hz=20.0)
                try:
                    t_diag, status = self._wait_for_watchdog(since=t_cmd)
                finally:
                    self._stop_stream(stream)
                self._assert_watchdog_status(status)
                self._assert_watchdog_timing(t_diag - t_cmd)

    def test_valid_command_stream_keeps_watchdog_quiet(self):
        """Positive control: a watchdog that fires during healthy streaming is also a bug."""
        lower, upper = self._limits()
        self._go_to(ARM_JOINT, lower + 0.05)
        t0 = time.monotonic()
        stream = self._start_stream(
            lambda: self._publish_joint_command(ARM_JOINT, upper - 0.05), hz=10.00)
        time.sleep(1.0)
        self.assertEqual(self._watchdog_events(t0), [],
                         "Watchdog fired while valid commands were streaming")
        self._stop_stream(stream)

        # ...and it must fire once the stream stops.
        t_stop = time.monotonic()
        self._wait_for_watchdog(since=t_stop, timeout=1.0)

    # =======================================================================
    # E-Stop / watchdog interaction
    # =======================================================================
    def test_watchdog_silent_while_latched_and_disarmed_after_clear(self):
        t_cmd, _, _ = self._single_command_far()
        self._publish_estop(True)             # well inside the 200 ms window
        time.sleep(0.8)
        self.assertEqual(self._watchdog_events(t_cmd), [],
                         "Watchdog published while the E-Stop latch was active")

        self._publish_estop(False)
        time.sleep(0.1)
        cleared = self._call_clear_estop()
        self.assertTrue(cleared.success, cleared.message)
        time.sleep(0.8)                       # no commands sent after clear
        self.assertEqual(self._watchdog_events(t_cmd), [],
                         "Watchdog fired after clear_estop without any new command")

    def test_estop_after_watchdog_trigger_still_latches(self):
        t_cmd, _, _ = self._single_command_far()
        self._wait_for_watchdog(since=t_cmd)

        self._publish_estop(True)
        time.sleep(0.2)
        self._publish_estop(False)
        time.sleep(0.1)

        lower, upper = self._limits()
        held = self._latest()
        self._start_stream(lambda: self._publish_joint_command(ARM_JOINT, upper - 0.05), hz=10.0)
        time.sleep(0.6)
        self.assertAlmostEqual(self._latest(), held, delta=HOLD_TOL_RAD,
                               msg="Arm moved: E-Stop after a watchdog trip did not latch")

        cleared = self._call_clear_estop()
        self.assertTrue(cleared.success, cleared.message)
        _wait_for(lambda: abs(self._latest() - held) >= 0.05, 1.5,
                  "Arm did not resume after clear_estop")
