"""Rectified camera source for the real bench.

Sources: USB/V4L2, Jetson H.264 over RTSP, the SSH-forwarded Matroska tunnel,
a video file, a custom GStreamer pipeline, or an external ROS image topic.

Every source is rectified with a measured ``finger-camera-intrinsics-1``
profile and published as one matched pair::

    /finger/camera/image_rect     sensor_msgs/Image       (reliable)
    /finger/camera/camera_info    sensor_msgs/CameraInfo  (reliable)

Both messages carry the same acquisition stamp and ``camera_optical_frame``.
The measured profile is mandatory: there is deliberately no nominal
``f = 0.83 * width`` fallback, and a profile marked nominal/unmeasured is
rejected. Uniform resolution changes are scaled explicitly and logged; a
different aspect ratio is an error.

Timestamps
----------
USB uses the V4L2 buffer timestamp when the driver supplies one, converting
the host monotonic clock to Unix time. File replay and legacy H.264 use host
receive time minus ``stamp_delay_s``: the H.264 stream has no capture clock
that survives the tunnel.
``stamp_delay_s`` is an explicit constant latency correction chosen by the
operator, never a recovered source time. If true source stamps matter, run a
timestamping camera driver on the source host and use ``source:=ros``
(``input_image_topic``), or set ``camera:=false`` and let that driver publish
the rectified pair directly.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image

PROFILE_SCHEMA = "finger-camera-intrinsics-1"
ASPECT_TOLERANCE = 0.005  # allow integer resize rounding, not a different crop


def _as_size(value, name):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise RuntimeError(f"{name} must be [width, height], got {value!r}")
    try:
        width, height = int(value[0]), int(value[1])
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"{name} must contain integers, got {value!r}") from exc
    if width <= 0 or height <= 0:
        raise RuntimeError(f"{name} must be positive, got {value!r}")
    return width, height


class CameraNode(Node):
    def __init__(self):
        super().__init__("finger_camera")
        self.declare_parameter("source", "usb")  # usb|jetson|jetson-tcp|file|gst|ros
        self.declare_parameter("device", "/dev/video0")
        self.declare_parameter("file", "")
        self.declare_parameter("gst_pipeline", "")
        self.declare_parameter("intrinsics", "")
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("width", 960)
        self.declare_parameter("height", 720)
        self.declare_parameter("fps", 15.0)
        self.declare_parameter("loop", True)
        self.declare_parameter("stamp_delay_s", 0.0)
        self.declare_parameter("input_image_topic", "/camera/image_raw")
        p = lambda name: self.get_parameter(name).value

        self.source = str(p("source"))
        if self.source not in ("usb", "jetson", "jetson-tcp", "file", "gst", "ros"):
            raise RuntimeError(f"unknown camera source {self.source!r}")
        self.frame_id = str(p("frame_id"))
        if self.source != "ros" and not self.frame_id:
            self.frame_id = "camera_optical_frame"
        self.file_path = str(p("file"))
        self.loop = bool(p("loop"))
        self.stamp_delay_ns = int(round(float(p("stamp_delay_s")) * 1e9))
        self.profile_k, self.profile_d, self.profile_size, profile_path = \
            self._load_profile(str(p("intrinsics")))
        self.bridge = CvBridge()
        self.k = None
        self.width = self.height = None
        self.info = None
        self.map1 = self.map2 = None
        self.capture = None

        output_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.image_pub = self.create_publisher(
            Image, "/finger/camera/image_rect", output_qos)
        self.info_pub = self.create_publisher(
            CameraInfo, "/finger/camera/camera_info", output_qos)

        if self.source == "ros":
            topic = str(p("input_image_topic"))
            self.create_subscription(Image, topic, self.on_ros_image,
                                     qos_profile_sensor_data)
            self.get_logger().info(
                f"external ROS camera source: {topic}; preserving source stamps")
        else:
            self.capture = self._open(self.source, str(p("device")), self.file_path,
                                      str(p("gst_pipeline")), int(p("width")),
                                      int(p("height")), float(p("fps")))
            if not self.capture.isOpened():
                raise RuntimeError(
                    f"camera source {self.source!r} did not open "
                    "(check device/file/pipeline and the GStreamer plugins)")
            fps = float(p("fps"))
            self.create_timer(1.0 / (fps if fps > 0 else 15.0), self.tick)
        if self.source in ("jetson", "jetson-tcp", "gst"):
            self.get_logger().warning(
                "H.264/transport sources carry no source capture timestamp; stamps are "
                f"host receive time minus stamp_delay_s={self.stamp_delay_ns / 1e9:.3f}. "
                "The true source time cannot be reconstructed from legacy H.264; "
                "use source:=ros with a timestamping driver if source time matters.")
        self.get_logger().info(
            f"camera up: {self.source}; intrinsics {profile_path} "
            f"({self.profile_size[0]}x{self.profile_size[1]})")

    @staticmethod
    def _load_profile(path):
        if not path:
            raise RuntimeError(
                "camera intrinsics are required: pass intrinsics:=<measured "
                "finger-camera-intrinsics-1 JSON> (for example "
                "/ws/simulation/results/jetson-camera-intrinsics.json on the Jetson). "
                "The nominal fallback was removed.")
        profile_path = Path(path)
        if not profile_path.is_file():
            raise RuntimeError(f"camera intrinsics profile not found: {path}")
        try:
            profile = json.loads(profile_path.read_text())
        except (OSError, json.JSONDecodeError) as exc:
            raise RuntimeError(f"cannot read camera intrinsics {path}: {exc}") from exc
        if profile.get("schema") != PROFILE_SCHEMA:
            raise RuntimeError(f"{path}: schema must be {PROFILE_SCHEMA!r}")
        if profile.get("status") != "ready":
            raise RuntimeError(
                f"{path}: calibration status is {profile.get('status')!r}, not 'ready'")
        if (profile.get("measured") is False
                or "nominal" in str(profile.get("source", "")).lower()):
            raise RuntimeError(f"{path}: profile is marked nominal/unmeasured")
        image_size = _as_size(profile.get("image_size"), f"{path}: image_size")
        try:
            k = np.asarray(profile["K"], dtype=float).reshape(3, 3)
            d = np.asarray(profile["distortion"], dtype=float).ravel()
        except (KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(f"{path}: invalid K/distortion") from exc
        if not np.all(np.isfinite(k)) or k[0, 0] <= 0 or k[1, 1] <= 0:
            raise RuntimeError(f"{path}: K must be finite with positive focal lengths")
        if not np.all(np.isfinite(d)):
            raise RuntimeError(f"{path}: distortion must be finite")
        return k, d, image_size, str(profile_path)

    @staticmethod
    def _open(source, device, file, pipeline, width, height, fps):
        if source == "usb":
            capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
            if width > 0:
                capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            if height > 0:
                capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            if fps > 0:
                capture.set(cv2.CAP_PROP_FPS, fps)
            return capture
        if source == "file":
            if not file:
                raise RuntimeError("source:=file needs file:=<path>")
            return cv2.VideoCapture(file)
        if source == "gst":
            if not pipeline:
                raise RuntimeError("source:=gst needs gst_pipeline:=<pipeline>")
            return cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        if source == "jetson":
            pipeline = pipeline or (
                f'rtspsrc location="{device}" latency=0 ! rtph264depay ! h264parse ! '
                "avdec_h264 ! videoconvert ! appsink drop=true max-buffers=1 sync=false")
        else:  # jetson-tcp: SSH forwards the Jetson H.264/Matroska stream to host:port
            host, port = (device.rsplit(":", 1) if ":" in device
                          else ("127.0.0.1", "8081"))
            pipeline = pipeline or (
                f"tcpclientsrc host={host} port={port} ! matroskademux ! "
                "avdec_h264 ! videoconvert ! appsink drop=true max-buffers=1 sync=false")
        return cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)

    def _configure(self, width, height):
        profile_w, profile_h = self.profile_size
        aspect_profile = profile_w / profile_h
        aspect_actual = width / height
        if abs(aspect_actual - aspect_profile) > ASPECT_TOLERANCE * aspect_profile:
            raise RuntimeError(
                f"intrinsics profile {profile_w}x{profile_h} "
                f"(aspect {aspect_profile:.4f}) does not match the {width}x{height} "
                f"capture (aspect {aspect_actual:.4f}); measure this camera/resolution")
        sx, sy = width / profile_w, height / profile_h
        k = self.profile_k.copy()
        k[0, 0] *= sx
        k[1, 1] *= sy
        k[0, 2] *= sx
        k[1, 2] *= sy
        self.k = k
        self.width, self.height = width, height
        if np.any(self.profile_d != 0.0):
            self.map1, self.map2 = cv2.initUndistortRectifyMap(
                k, self.profile_d, None, k, (width, height), cv2.CV_16SC2)
        else:
            self.map1 = self.map2 = None
        info = CameraInfo()
        info.width, info.height = width, height
        info.distortion_model = "plumb_bob"
        info.k = k.ravel().tolist()
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [k[0, 0], 0.0, k[0, 2], 0.0,
                  0.0, k[1, 1], k[1, 2], 0.0,
                  0.0, 0.0, 1.0, 0.0]
        self.info = info
        self.get_logger().info(
            f"rectified {width}x{height} from profile {profile_w}x{profile_h} "
            f"(fx={k[0, 0]:.2f} fy={k[1, 1]:.2f} cx={k[0, 2]:.2f} cy={k[1, 2]:.2f})"
            + ("" if self.map1 is not None
               else "; measured distortion is zero, rectification is identity"))

    def _stamp(self):
        now = time.time_ns()
        if self.source == "usb":
            # OpenCV's V4L2 backend exposes v4l2_buffer.timestamp in ms.
            # Most drivers use CLOCK_MONOTONIC; some report Unix time.
            mono = time.monotonic_ns()
            ms = self.capture.get(cv2.CAP_PROP_POS_MSEC)
            if np.isfinite(ms) and ms > 0:
                raw = round(ms * 1_000_000)
                if -50_000_000 <= now - raw <= 10_000_000_000:
                    return Time(nanoseconds=raw).to_msg()
                if -50_000_000 <= mono - raw <= 10_000_000_000:
                    return Time(nanoseconds=now - mono + raw).to_msg()
            self.get_logger().warn("no usable V4L2 timestamp; stamping on receipt",
                                   throttle_duration_sec=5.0)
        return Time(nanoseconds=now - self.stamp_delay_ns).to_msg()

    def _publish(self, frame, stamp, frame_id):
        if frame.ndim == 2:
            frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        elif frame.shape[2] == 4:
            frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
        if (self.info is None or frame.shape[1] != self.width
                or frame.shape[0] != self.height):
            self._configure(frame.shape[1], frame.shape[0])
        rectified = frame if self.map1 is None else cv2.remap(
            frame, self.map1, self.map2, interpolation=cv2.INTER_LINEAR)
        image = self.bridge.cv2_to_imgmsg(rectified, encoding="bgr8")
        image.header.stamp = stamp
        image.header.frame_id = frame_id
        self.image_pub.publish(image)
        info = self.info
        info.header.stamp = stamp
        info.header.frame_id = frame_id
        self.info_pub.publish(info)

    def tick(self):
        ok, frame = self.capture.read()
        if not ok:
            if self.loop and self.file_path:
                self.capture.set(cv2.CAP_PROP_POS_FRAMES, 0)
            elif not self.file_path:
                self.get_logger().warn("camera read failed", throttle_duration_sec=5.0)
            return
        self._publish(frame, self._stamp(), self.frame_id)

    def on_ros_image(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as error:  # noqa: BLE001 - odd encoding from an external driver
            self.get_logger().warn(f"external image conversion failed: {error}")
            return
        stamp = msg.header.stamp
        if stamp.sec < 1_500_000_000:
            self.get_logger().warn("external image has no Unix timestamp; dropping frame",
                                   throttle_duration_sec=5.0)
            return
        frame_id = self.frame_id or msg.header.frame_id or "camera_optical_frame"
        self._publish(frame, stamp, frame_id)


def main(argv=None):
    rclpy.init(args=argv)
    node = CameraNode()
    try:
        rclpy.spin(node)
    finally:
        if node.capture is not None:
            node.capture.release()
        node.destroy_node()
        rclpy.shutdown()
