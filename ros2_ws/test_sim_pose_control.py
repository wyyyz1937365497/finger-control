#!/usr/bin/env python3
"""End-to-end MuJoCo experiment verifier for sequential one-way pose control.

Run next to ``ros2 launch finger_bringup sim_control.launch.py view_mode:=headless``.
Publishes target poses on ``/finger/pose/target`` and audits live MuJoCo
ground truth, ``/finger/pose/setpoint``, ``/finger/sim/motor/J1..J4``,
``/finger/pose/status``, and ``/finger/pose/result`` across five scenarios:

  1. Multi-joint sequential pose ``[20, 10, 30, 15]`` (boot disarmed -> auto-arm
     via ``/finger/sim/arm`` -> strict J1->J2->J3->J4 order -> one-way -> reach).
  2. Reverse pass + NaN-skipped axes ``[NaN, -10, NaN, -15]``.
  3. Loose-shaft overshoot non-reversal (injected coast via ``/finger/sim/coast_s``:
     joint coasts past target, controller releases without ever reversing or holding).
  4. Manual STOP mid-pose (``/finger/pose/stop`` calls ``/finger/sim/stop``,
     disarms sim, releases all axes without driving remaining queued joints).
  5. Per-axis timeout abort (injected stall on J2 via ``/finger/sim/stall_joint``:
     J1 reaches, J2 times out, pose ends ``incomplete``, J3/J4 never dispatched).

Also audits strict namespace separation: zero publishers on real
``/finger/motor/J1..J4`` or ``/finger/arm`` and zero ``/finger/stop`` service.
"""
from __future__ import annotations

import argparse
import json
from math import degrees, isfinite, isnan
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, Float64MultiArray, Int32, String

JOINTS = ("J1", "J2", "J3", "J4")
NS = 1_000_000_000
NAN = float("nan")


def stamp_ns(header) -> int:
    return int(header.stamp.sec) * NS + int(header.stamp.nanosec)


class PoseExperimentHarness(Node):
    def __init__(self):
        super().__init__("sim_pose_experiment_verifier")
        self.truth_deg: np.ndarray | None = None
        self.pose_state_deg: np.ndarray | None = None
        self.motor_state_rad: np.ndarray | None = None
        self.armed: bool | None = None
        self.fault: bool | None = None

        self.target_pub = self.create_publisher(Float64MultiArray, "/finger/pose/target", 10)
        self.stop_pub = self.create_publisher(Bool, "/finger/pose/stop", 10)
        self.coast_pub = self.create_publisher(Float64, "/finger/sim/coast_s", 1)
        self.stall_pub = self.create_publisher(Int32, "/finger/sim/stall_joint", 1)

        self.create_subscription(JointState, "/finger/sim/ground_truth", self._on_truth, 20)
        self.create_subscription(JointState, "/finger/pose/state", self._on_pose_state, 10)
        self.create_subscription(JointState, "/finger/sim/motors/state", self._on_motor_state,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, "/finger/sim/motors/armed", self._on_armed,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, "/finger/sim/motors/fault", self._on_fault,
                                 qos_profile_sensor_data)
        self.create_subscription(String, "/finger/pose/status", self._on_pose_status, 50)
        self.create_subscription(
            String, "/finger/pose/result", self._on_pose_result,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for j in range(1, 5):
            self.create_subscription(
                Float64, f"/finger/sim/motor/J{j}",
                lambda msg, j=j: self._on_motor_cmd(j, msg), 50)
            self.create_subscription(
                String, f"/finger/j{j}/target_status",
                lambda msg, j=j: self._on_joint_status(j, msg), 50)

        self.reset_recording()

    def reset_recording(self):
        self.motor_cmds: dict[int, list[tuple[float, float, float | None]]] = {
            j: [] for j in range(1, 5)}
        self.truth_trace: list[tuple[float, np.ndarray]] = []
        self.pose_statuses: list[tuple[float, dict]] = []
        self.pose_results: list[tuple[float, dict]] = []
        self.joint_statuses: dict[int, list[tuple[float, dict]]] = {
            j: [] for j in range(1, 5)}
        self.armed_trace: list[tuple[float, bool]] = []

    # ------------------------------------------------------------ callbacks
    def _on_truth(self, msg: JointState):
        if list(msg.name) != list(JOINTS) or len(msg.position) != 4:
            return
        vals = np.degrees(np.asarray(msg.position, dtype=float))
        if np.all(np.isfinite(vals)):
            self.truth_deg = vals
            self.truth_trace.append((time.monotonic(), vals.copy()))

    def _on_pose_state(self, msg: JointState):
        if list(msg.name) != list(JOINTS) or len(msg.position) != 4:
            return
        vals = np.degrees(np.asarray(msg.position, dtype=float))
        self.pose_state_deg = vals

    def _on_motor_state(self, msg: JointState):
        if list(msg.name) != list(JOINTS) or len(msg.position) != 4:
            return
        vals = np.asarray(msg.position, dtype=float)
        if np.all(np.isfinite(vals)):
            self.motor_state_rad = vals

    def _on_armed(self, msg: Bool):
        self.armed = bool(msg.data)
        self.armed_trace.append((time.monotonic(), self.armed))

    def _on_fault(self, msg: Bool):
        self.fault = bool(msg.data)

    def _on_motor_cmd(self, joint: int, msg: Float64):
        model = None if self.motor_state_rad is None else float(self.motor_state_rad[joint - 1])
        self.motor_cmds[joint].append((time.monotonic(), float(msg.data), model))

    def _on_pose_status(self, msg: String):
        try:
            self.pose_statuses.append((time.monotonic(), json.loads(msg.data)))
        except ValueError:
            pass

    def _on_pose_result(self, msg: String):
        try:
            self.pose_results.append((time.monotonic(), json.loads(msg.data)))
        except ValueError:
            pass

    def _on_joint_status(self, joint: int, msg: String):
        try:
            self.joint_statuses[joint].append((time.monotonic(), json.loads(msg.data)))
        except ValueError:
            pass

    # -------------------------------------------------------------- helpers
    def spin_until(self, predicate, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if predicate():
                return True
        return predicate()

    def spin_for(self, duration_s: float):
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def ready(self) -> bool:
        return (
            self.truth_deg is not None
            and self.motor_state_rad is not None
            and self.pose_state_deg is not None
            and bool(np.all(np.isfinite(self.pose_state_deg)))
            and self.armed is not None
            and self.fault is False
            and self.target_pub.get_subscription_count() >= 1
            and self.stop_pub.get_subscription_count() >= 1
            and self.coast_pub.get_subscription_count() >= 1
            and self.stall_pub.get_subscription_count() >= 1
            and all(self.count_publishers(f"/finger/sim/motor/J{j}") == 1 for j in range(1, 5))
            and self.count_publishers("/finger/sim/arm") == 1
            and self.count_subscribers("/finger/sim/motors/armed") >= 6
            and self.count_subscribers("/finger/sim/motors/fault") >= 6
        )

    def missing(self) -> list[str]:
        gaps = []
        if self.truth_deg is None:
            gaps.append("/finger/sim/ground_truth")
        if self.motor_state_rad is None:
            gaps.append("/finger/sim/motors/state")
        if self.pose_state_deg is None or not np.all(np.isfinite(self.pose_state_deg)):
            gaps.append("/finger/pose/state (4 finite joints)")
        if self.armed is None:
            gaps.append("/finger/sim/motors/armed")
        if self.fault is not False:
            gaps.append("/finger/sim/motors/fault==False")
        if self.target_pub.get_subscription_count() < 1:
            gaps.append("/finger/pose/target subscriber")
        if self.stop_pub.get_subscription_count() < 1:
            gaps.append("/finger/pose/stop subscriber")
        for j in range(1, 5):
            if self.count_publishers(f"/finger/sim/motor/J{j}") != 1:
                gaps.append(f"/finger/sim/motor/J{j} publisher")
        if self.count_publishers("/finger/sim/arm") != 1:
            gaps.append("/finger/sim/arm publisher")
        if self.count_subscribers("/finger/sim/motors/armed") < 6:
            gaps.append("/finger/sim/motors/armed subscribers (<6)")
        if self.count_subscribers("/finger/sim/motors/fault") < 6:
            gaps.append("/finger/sim/motors/fault subscribers (<6)")
        return gaps

    def send_pose(self, targets_deg: list[float]):
        self.target_pub.publish(Float64MultiArray(data=[float(v) for v in targets_deg]))

    def set_coast(self, seconds: float):
        self.coast_pub.publish(Float64(data=float(seconds)))
        self.spin_for(0.15)

    def set_stall(self, joint: int):
        self.stall_pub.publish(Int32(data=int(joint)))
        self.spin_for(0.15)


# ---------------------------------------------------------- audit assertions
def assert_safety_isolation(node: PoseExperimentHarness, failures: list[str]):
    for j in range(1, 5):
        real_pubs = node.count_publishers(f"/finger/motor/J{j}")
        sim_pubs = node.count_publishers(f"/finger/sim/motor/J{j}")
        if real_pubs != 0:
            failures.append(f"[safety] real /finger/motor/J{j} has {real_pubs} publishers (expected 0)")
        if sim_pubs != 1:
            failures.append(f"[safety] /finger/sim/motor/J{j} has {sim_pubs} publishers (expected 1)")
    if node.count_publishers("/finger/arm") != 0:
        failures.append("[safety] real /finger/arm has publishers (expected 0)")
    if node.count_publishers("/finger/sim/arm") != 1:
        failures.append("[safety] /finger/sim/arm does not have exactly 1 publisher")
    services = {name for name, _ in node.get_service_names_and_types()}
    if "/finger/stop" in services:
        failures.append("[safety] real /finger/stop service present in sim stack")
    if "/finger/sim/stop" not in services:
        failures.append("[safety] /finger/sim/stop service missing")
    print("[safety] verified strict /finger/sim/* isolation (0 real motor/arm/stop endpoints)")


def audit_sequential_and_one_way(
    node: PoseExperimentHarness,
    label: str,
    expected_order: list[int],
    skipped_joints: list[int],
    expected_dirs: dict[int, int] | None,
    failures: list[str],
    require_all_dispatched: bool = True,
):
    # 1. Pose status active_joint sequence and per-joint accepted sequence must
    #    follow strict J1 -> J2 -> J3 -> J4 order, never activating skipped axes.
    active_seq: list[int] = []
    for _, status in node.pose_statuses:
        active = status.get("active_joint")
        if active in JOINTS:
            j = JOINTS.index(active) + 1
            if j in skipped_joints:
                failures.append(f"[{label}] skipped joint J{j} appeared as active_joint")
            if not active_seq or active_seq[-1] != j:
                active_seq.append(j)
            tracking = [
                i + 1 for i, name in enumerate(JOINTS)
                if status.get("results", {}).get(name, {}).get("state") == "tracking"
            ]
            if len(tracking) > 1:
                failures.append(f"[{label}] concurrent tracking joints in pose status: {tracking}")

    accepted_events: list[tuple[float, int]] = []
    for j in range(1, 5):
        for t, st in node.joint_statuses[j]:
            if st.get("state") == "accepted":
                accepted_events.append((t, j))
    accepted_events.sort()
    accepted_seq = [j for _, j in accepted_events]
    for j in skipped_joints:
        if j in accepted_seq:
            failures.append(f"[{label}] skipped joint J{j} accepted a target")

    if require_all_dispatched:
        if active_seq != expected_order:
            failures.append(f"[{label}] active_joint order {active_seq} != expected {expected_order}")
        if accepted_seq != expected_order:
            failures.append(f"[{label}] joint accepted order {accepted_seq} != expected {expected_order}")
    else:
        if active_seq != expected_order[:len(active_seq)]:
            failures.append(f"[{label}] active_joint sequence {active_seq} is not a prefix of {expected_order}")
        if accepted_seq != expected_order[:len(accepted_seq)]:
            failures.append(f"[{label}] accepted sequence {accepted_seq} is not a prefix of {expected_order}")

    # 2. Motor commands: skipped axes silent, active axes non-overlapping & strictly one-way.
    for j in skipped_joints:
        finite_cmds = [v for _, v, _ in node.motor_cmds[j] if isfinite(v)]
        if finite_cmds:
            failures.append(f"[{label}] skipped joint J{j} emitted {len(finite_cmds)} finite motor cmds")

    intervals: list[tuple[int, float, float]] = []
    for j in expected_order:
        cmds = node.motor_cmds[j]
        finite_rows = [(t, v, m) for t, v, m in cmds if isfinite(v)]
        if not finite_rows:
            continue
        intervals.append((j, finite_rows[0][0], finite_rows[-1][0]))
        if not isnan(cmds[-1][1]):
            failures.append(f"[{label}] J{j} did not end with NaN motor release")

        # Strict one-way non-reversal: check sign of (cmd - model) across entire pass.
        signs = []
        for _, v, m in finite_rows:
            if m is not None and abs(v - m) > 1e-4:
                signs.append(1 if (v - m) > 0 else -1)
        unique_signs = set(signs)
        if len(unique_signs) > 1:
            failures.append(f"[{label}] J{j} REVERSED motor command direction during pass: {signs[:10]}")
        elif expected_dirs and j in expected_dirs and unique_signs:
            actual_sign = next(iter(unique_signs))
            if actual_sign != expected_dirs[j]:
                failures.append(
                    f"[{label}] J{j} drove sign {actual_sign:+d}, expected {expected_dirs[j]:+d}")

    # Verify non-overlapping sequential motor intervals.
    for (j_a, start_a, end_a), (j_b, start_b, end_b) in zip(intervals, intervals[1:]):
        if expected_order.index(j_a) >= expected_order.index(j_b):
            failures.append(f"[{label}] motor intervals out of order: J{j_a} then J{j_b}")
        if end_a > start_b + 0.02:
            failures.append(
                f"[{label}] overlapping motor drive: J{j_a} ended at {end_a:.3f}s "
                f"after J{j_b} started at {start_b:.3f}s")

    print(
        f"[{label}] active_order={active_seq} accepted_order={accepted_seq} "
        f"driven_joints={[j for j, _, _ in intervals]} "
        f"cmd_counts={{ {', '.join(f'J{j}:{len(node.motor_cmds[j])}' for j in range(1, 5))} }}"
    )


def run_experiments(node: PoseExperimentHarness, args) -> tuple[bool, list[str]]:
    failures: list[str] = []

    assert_safety_isolation(node, failures)
    if node.armed is not False:
        failures.append(f"[startup] hardware_sim expected disarmed at boot, got armed={node.armed}")

    # =========================================================================
    # Scenario 1: Multi-joint sequential pose [20, 10, 30, 15]
    # =========================================================================
    goal1 = [20.0, 10.0, 30.0, 15.0]
    node.reset_recording()
    node.send_pose(goal1)
    ok = node.spin_until(lambda: bool(node.pose_results), args.scenario_timeout)
    if not ok:
        failures.append("[s1] timed out waiting for /finger/pose/result")
        return False, failures
    res1 = node.pose_results[-1][1]
    node.spin_for(0.4)
    truth1 = node.truth_deg.copy()
    print(f"[s1] result={res1['state']} truth_deg={np.array2string(truth1, precision=2)} goal={goal1}")

    if res1["state"] != "reached":
        failures.append(f"[s1] expected state 'reached', got {res1['state']!r}: {res1.get('message')}")
    if node.armed is not True:
        failures.append("[s1] sim did not stay armed after auto-arm")
    for name in JOINTS:
        if res1["results"][name]["state"] != "reached":
            failures.append(f"[s1] {name} state={res1['results'][name]['state']!r} != 'reached'")
    audit_sequential_and_one_way(
        node, "s1", [1, 2, 3, 4], [], {1: 1, 2: 1, 3: 1, 4: 1}, failures)
    err1 = np.abs(truth1 - np.asarray(goal1))
    if np.any(err1 > args.truth_tol_deg):
        failures.append(
            f"[s1] MuJoCo ground truth {np.round(truth1, 2)} exceeds {args.truth_tol_deg} deg tol "
            f"from {goal1} (err={np.round(err1, 2)})")

    # =========================================================================
    # Scenario 2: Reverse pass + NaN-skipped axes [NaN, -10, NaN, -15]
    # =========================================================================
    before2 = node.truth_deg.copy()
    goal2 = [NAN, -10.0, NAN, -15.0]
    node.reset_recording()
    node.send_pose(goal2)
    ok = node.spin_until(lambda: bool(node.pose_results), args.scenario_timeout)
    if not ok:
        failures.append("[s2] timed out waiting for /finger/pose/result")
        return False, failures
    res2 = node.pose_results[-1][1]
    node.spin_for(0.4)
    truth2 = node.truth_deg.copy()
    print(f"[s2] result={res2['state']} truth_deg={np.array2string(truth2, precision=2)} goal=[nan, -10, nan, -15]")

    if res2["state"] != "reached":
        failures.append(f"[s2] expected state 'reached', got {res2['state']!r}: {res2.get('message')}")
    for skipped in ("J1", "J3"):
        if res2["results"][skipped]["state"] != "skipped":
            failures.append(f"[s2] {skipped} expected 'skipped', got {res2['results'][skipped]['state']!r}")
    for moved in ("J2", "J4"):
        if res2["results"][moved]["state"] != "reached":
            failures.append(f"[s2] {moved} expected 'reached', got {res2['results'][moved]['state']!r}")
    audit_sequential_and_one_way(
        node, "s2", [2, 4], [1, 3], {2: -1, 4: -1}, failures)
    for idx in (0, 2):
        # Released axes have zero active holding torque; allow minor passive
        # mechanical coupling / coarse bbox contact (< 1.5 deg) while other axes move.
        if abs(truth2[idx] - before2[idx]) > 1.5:
            failures.append(
                f"[s2] skipped J{idx + 1} drifted by {abs(truth2[idx] - before2[idx]):.2f} deg")
    for idx, target in ((1, -10.0), (3, -15.0)):
        if abs(truth2[idx] - target) > args.truth_tol_deg:
            failures.append(
                f"[s2] J{idx + 1} truth {truth2[idx]:.2f} deg differs from {target} by "
                f"{abs(truth2[idx] - target):.2f} deg (> {args.truth_tol_deg})")

    # =========================================================================
    # Scenario 3: Loose-shaft overshoot -> strict one-way non-reversal
    # =========================================================================
    node.set_coast(0.65)
    goal3 = [0.0, 5.0, NAN, NAN]
    node.reset_recording()
    node.send_pose(goal3)
    ok = node.spin_until(lambda: bool(node.pose_results), args.scenario_timeout)
    if not ok:
        node.set_coast(0.0)
        failures.append("[s3] timed out waiting for /finger/pose/result")
        return False, failures
    res3 = node.pose_results[-1][1]
    # Wait past the full coast duration and verify NO corrective reverse command is issued.
    node.spin_for(0.9)
    truth3 = node.truth_deg.copy()
    node.set_coast(0.0)
    min_j1_deg = min(sample[1][0] for sample in node.truth_trace)
    print(
        f"[s3] result={res3['state']} min_J1_deg={min_j1_deg:.2f} "
        f"final_truth_deg={np.array2string(truth3, precision=2)}"
    )

    if res3["state"] != "reached":
        failures.append(f"[s3] expected state 'reached', got {res3['state']!r}: {res3.get('message')}")
    if min_j1_deg > -2.5:
        failures.append(
            f"[s3] loose-shaft coast did not produce real J1 overshoot past 0 deg (min={min_j1_deg:.2f} deg)")
    # Strictly REV (-1) on J1 and FWD (+1) on J2; zero reversals even after J1 coasts past 0 deg!
    audit_sequential_and_one_way(
        node, "s3", [1, 2], [3, 4], {1: -1, 2: 1}, failures)

    # =========================================================================
    # Scenario 4: Manual STOP mid-pose
    # =========================================================================
    cur4 = node.truth_deg.copy()
    j1_stop_goal = 28.0 if cur4[0] < 0.0 else -28.0
    goal4 = [j1_stop_goal, -10.0, -20.0, 20.0]
    node.reset_recording()
    node.send_pose(goal4)
    driving = node.spin_until(
        lambda: sum(1 for _, v, _ in node.motor_cmds[1] if isfinite(v)) >= 2,
        timeout_s=8.0,
    )
    if not driving:
        failures.append("[s4] J1 never began driving before STOP test")
        return False, failures
    node.stop_pub.publish(Bool(data=True))
    stopped = node.spin_until(
        lambda: (
            any(r["state"] == "interrupted" for _, r in node.pose_results)
            and any(s["state"] == "stopped" for _, s in node.pose_statuses)
            and node.armed is False
        ),
        timeout_s=5.0,
    )
    node.spin_for(0.5)
    print(
        f"[s4] stopped={stopped} armed={node.armed} "
        f"results={[r['state'] for _, r in node.pose_results]}"
    )
    if not stopped:
        failures.append("[s4] manual STOP did not interrupt pose, confirm /finger/sim/stop, and disarm")
    audit_sequential_and_one_way(
        node, "s4", [1], [2, 3, 4], None, failures, require_all_dispatched=False)

    # =========================================================================
    # Scenario 5: Stalled J2 -> timeout -> incomplete without advancing J3/J4
    # =========================================================================
    cur5 = node.truth_deg.copy()
    j1_goal5 = 15.0 if cur5[0] < 0.0 else -15.0
    j2_goal5 = -15.0 if cur5[1] > 0.0 else 15.0
    goal5 = [j1_goal5, j2_goal5, 5.0, 5.0]
    node.set_stall(2)
    node.reset_recording()
    node.send_pose(goal5)
    ok = node.spin_until(lambda: bool(node.pose_results), args.scenario_timeout)
    node.set_stall(0)
    if not ok:
        failures.append("[s5] timed out waiting for incomplete /finger/pose/result")
        return False, failures
    res5 = node.pose_results[-1][1]
    node.spin_for(0.4)
    axis_summary = ", ".join(f"{n}:{res5['results'][n]['state']}" for n in JOINTS)
    print(f"[s5] result={res5['state']} msg={res5.get('message')!r} axis_states={{{axis_summary}}}")
    if res5["state"] != "incomplete":
        failures.append(f"[s5] expected 'incomplete', got {res5['state']!r}: {res5.get('message')}")
    if res5["results"]["J1"]["state"] != "reached":
        failures.append(f"[s5] J1 expected 'reached', got {res5['results']['J1']['state']!r}")
    if res5["results"]["J2"]["state"] not in ("not_reached", "blocked"):
        failures.append(f"[s5] J2 expected 'not_reached'/'blocked', got {res5['results']['J2']['state']!r}")
    for later in ("J3", "J4"):
        if res5["results"][later]["state"] != "not_dispatched":
            failures.append(
                f"[s5] {later} expected 'not_dispatched' after J2 timeout, got {res5['results'][later]['state']!r}")
    audit_sequential_and_one_way(
        node, "s5", [1, 2], [3, 4],
        {1: 1 if j1_goal5 > cur5[0] else -1, 2: 1 if j2_goal5 > cur5[1] else -1},
        failures)

    return not failures, failures


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--startup-timeout", type=float, default=30.0)
    parser.add_argument("--scenario-timeout", type=float, default=25.0)
    parser.add_argument("--truth-tol-deg", type=float, default=3.5)
    args = parser.parse_args(argv)

    rclpy.init(args=None)
    node = PoseExperimentHarness()
    if not node.spin_until(node.ready, args.startup_timeout):
        print(f"[startup] missing endpoints after {args.startup_timeout:.0f}s: {node.missing()}",
              file=sys.stderr)
        node.destroy_node()
        rclpy.try_shutdown()
        print("RESULT FAIL startup")
        return 1

    # Allow one 20 Hz status cycle for all controllers to receive initial flags.
    node.spin_for(0.3)
    print(
        f"[startup] ready; armed={node.armed} "
        f"truth_deg={np.array2string(node.truth_deg, precision=2)} "
        f"estimate_deg={np.array2string(node.pose_state_deg, precision=2)}"
    )
    passed, failures = run_experiments(node, args)
    node.destroy_node()
    rclpy.try_shutdown()
    if passed:
        print("RESULT PASS")
        return 0
    for reason in failures:
        print(f"FAIL: {reason}", file=sys.stderr)
    print("RESULT FAIL")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
