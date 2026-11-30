#!/usr/bin/env python3
"""Capture a stationary J2 visual/IMU reference without commanding motors."""
import argparse
from datetime import datetime, timezone
from itertools import product
import json
from pathlib import Path
import time

from apriltag_msgs.msg import AprilTagDetectionArray
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR_QOS
from sensor_msgs.msg import CameraInfo, Imu
from std_msgs.msg import Bool

IDS = (1, 2)
CHANNELS = {"link1": 3, "link2": 2}
NS = 1_000_000_000
SQUARE = np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])


def stamp_ns(msg):
    return msg.header.stamp.sec * NS + msg.header.stamp.nanosec


def xyz(v):
    return [v.x, v.y, v.z]


class Capture(Node):
    def __init__(self, camera):
        super().__init__("capture_j2_zero")
        self.camera = camera
        self.infos, self.frames, self.armed, self.fault = set(), {}, [], []
        self.imu = {link: {} for link in CHANNELS}
        self.create_subscription(CameraInfo, "/finger/camera/camera_info", self.on_info, SENSOR_QOS)
        self.create_subscription(AprilTagDetectionArray, "/finger/tags", self.on_tags, SENSOR_QOS)
        for link in CHANNELS:
            self.create_subscription(Imu, f"/finger/imu/{link}",
                                     lambda msg, link=link: self.on_imu(link, msg), SENSOR_QOS)
        for topic, rows in (("armed", self.armed), ("fault", self.fault)):
            self.create_subscription(Bool, f"/finger/motors/{topic}",
                                     lambda msg, rows=rows: rows.append(msg.data), SENSOR_QOS)

    def on_info(self, msg):
        camera = self.camera
        if (msg.header.frame_id == camera["frame_id"]
                and (msg.width, msg.height) == (camera["width"], camera["height"])
                and np.allclose(msg.p, camera["p"], atol=.001, rtol=1e-6)):
            self.infos.add(stamp_ns(msg))

    def on_tags(self, msg):
        if msg.header.frame_id != self.camera["frame_id"]:
            return
        tags = {d.id: {"corners_px": [(p.x, p.y) for p in reversed(d.corners)],
                       "decision_margin": d.decision_margin}
                for d in sorted(msg.detections, key=lambda d: d.decision_margin)
                if d.id in IDS and d.hamming == 0 and d.decision_margin >= 20}
        if all(i in tags for i in IDS):
            self.frames[stamp_ns(msg)] = tags

    def on_imu(self, link, msg):
        if msg.header.frame_id != f"{link}_imu":
            return
        self.imu[link][stamp_ns(msg)] = {
            "receipt_ns": time.time_ns(), "gyro_rad_s": xyz(msg.angular_velocity),
            "accel_m_s2": xyz(msg.linear_acceleration),
        }


def poses(pixels, size, k):
    points = SQUARE * (size / 2)
    ok, rotations, translations, _ = cv2.solvePnPGeneric(
        points, pixels, k, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    result = []
    for r, t in zip(rotations, translations) if ok else ():
        rotation = cv2.Rodrigues(r)[0]
        if np.min((points @ rotation.T + t.ravel())[:, 2]) <= 0:
            continue
        projected = cv2.projectPoints(points, r, t, k, None)[0].reshape(4, 2)
        error = np.sqrt(np.mean(np.sum((projected - pixels)**2, axis=1)))
        if not np.isfinite(error) or error > 2.5:
            continue
        transform = np.eye(4)
        transform[:3, :3], transform[:3, 3] = rotation, t.ravel()
        result.append((float(error), transform))
    return sorted(result, key=lambda x: x[0])


def normal_angle(rot):
    return float(np.degrees(np.arccos(np.clip(rot[2, 2], -1., 1.))))


def reference(snapshot, archive):
    if not snapshot.armed or any(snapshot.armed) or not snapshot.fault or any(snapshot.fault):
        raise ValueError("motor disarm/fault-free status was not confirmed throughout capture")
    stamps = sorted(snapshot.frames.keys() & snapshot.infos)
    # Use the latest stationary interval, not earlier frames from when the
    # operator or camera may still have been settling.
    if stamps:
        cutoff = stamps[-1] - 2_500_000_000
        stamps = [s for s in stamps if s >= cutoff]
    if (len(stamps) < 12 or stamps[-1] - stamps[0] < 1_500_000_000
            or time.time_ns() - stamps[-1] > 650_000_000):
        raise ValueError("need a current, sustained window of paired ID1/ID2 frames")
    frames = [dict(stamp_ns=s, tags=snapshot.frames[s]) for s in stamps]
    k = np.array(archive["camera"]["p"]).reshape(3, 4)[:, :3].copy()
    pixels = {i: np.asarray([f["tags"][i]["corners_px"] for f in frames]) for i in IDS}
    med = {i: np.median(pixels[i], axis=0) for i in IDS}
    noise = {i: float(np.quantile(np.linalg.norm(pixels[i] - med[i], axis=-1), .95)) for i in IDS}
    if max(noise.values()) > 2.:
        raise ValueError(f"tags moved or were unstable: corner p95 {noise!r}")
    sizes = {i: archive["tags"][str(i)]["black_side_m"] for i in IDS}
    solutions = [poses(med[i], sizes[i], k) for i in IDS]
    if not all(solutions):
        raise ValueError("could not solve a positive-depth pose for both tags")
    old = [np.array(archive["tags"][str(i)]["T_id0_from_tag"]) for i in IDS]
    old_relative = np.linalg.solve(*old)
    candidates = []
    for (e1, t1), (e2, t2) in product(*solutions):
        relative = np.linalg.solve(t1, t2)
        rot = relative[:3, :3]
        delta = cv2.Rodrigues(rot @ old_relative[:3, :3].T)[0].ravel()
        candidates.append({"reprojection_rmse_px_id1_id2": [e1, e2],
                           "T_camera_from_ID1": t1.tolist(), "T_camera_from_ID2": t2.tolist(),
                           "T_ID1_from_ID2": relative.tolist(),
                           "center_distance_m": float(np.linalg.norm(relative[:3, 3])),
                           "tag_normal_angle_deg": normal_angle(rot),
                           "rotation_relative_to_archive_deg": np.degrees(delta).tolist()})
    candidates.sort(key=lambda row: sum(row["reprojection_rmse_px_id1_id2"]))
    imu = {}
    for link, channel in CHANNELS.items():
        rows = [dict(stamp_ns=s, **row) for s, row in sorted(snapshot.imu[link].items())
                if stamps[0] <= row["receipt_ns"] <= stamps[-1]]
        if len(rows) < 100:
            raise ValueError(f"not enough {link} IMU samples")
        vectors = np.array([(row["gyro_rad_s"], row["accel_m_s2"]) for row in rows])
        bias, gravity = np.median(vectors, axis=0)
        gyro_noise, accel_noise = np.quantile(np.linalg.norm(vectors - [bias, gravity], axis=-1), .95, axis=0)
        if (not np.isfinite(vectors).all() or gyro_noise > .035 or np.linalg.norm(bias) > .12
                or accel_noise > .60 or not 8. <= np.linalg.norm(gravity) <= 11.5):
            raise ValueError(f"{link} IMU is not stationary or plausible")
        imu[link] = {"mux_channel": channel, "topic": f"/finger/imu/{link}",
                     "frame_id": f"{link}_imu", "gyro_bias_rad_s": bias.tolist(),
                     "gravity_m_s2": gravity.tolist(), "gyro_residual_p95_rad_s": float(gyro_noise),
                     "accel_residual_p95_m_s2": float(accel_noise), "samples": rows}
    center_delta = pixels[2].mean(axis=1) - pixels[1].mean(axis=1)
    return {"schema": "finger-j2-zero/1", "reference": "operator_indicated_stationary_j2_zero",
            "created_utc": datetime.now(timezone.utc).isoformat(), "camera": archive["camera"],
            "timing": "CameraInfo and tags matched by stamp; legacy camera stamps reception; IMUs keep board stamps and host receipt stamps.",
            "vision": {"black_side_m": sizes, "median_corners_px": {i: med[i].tolist() for i in IDS},
                       "corner_residual_p95_px": noise, "median_center_delta_px": np.median(center_delta, axis=0).tolist(),
                       "median_center_distance_px": float(np.median(np.linalg.norm(center_delta, axis=1))),
                       "pose_hypotheses_by_reprojection": candidates, "frames": frames},
            "imu": imu, "disarmed_observations": len(snapshot.armed), "fault_clear_observations": len(snapshot.fault)}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", required=True, type=Path, help="archived mechanical zero (camera and tag sizes)")
    p.add_argument("--output", required=True, type=Path)
    args = p.parse_args()
    archive = json.loads(args.archive.read_text())
    rclpy.init(args=[])
    node = Capture(archive["camera"])
    try:
        end = time.monotonic() + 6.
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.04)
        record = reference(node, archive)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    with args.output.open("x") as output:
        json.dump(record, output, separators=(",", ":"), allow_nan=False)
        output.write("\n")
    print(args.output)


if __name__ == "__main__":
    main()
