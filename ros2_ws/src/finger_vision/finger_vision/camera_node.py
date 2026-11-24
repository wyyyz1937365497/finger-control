"""Camera source: USB/V4L2, Jetson H.264 over GStreamer, a video file, or a
single image bytes topic. Publishes sensor_msgs/Image + CameraInfo with the
capture time in both header.stamp and a Unix log line.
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
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class CameraNode(Node):
    def __init__(self):
        super().__init__("finger_camera")
        self.declare_parameter("source", "usb")          # usb | jetson | jetson-tcp | file | gst
        self.declare_parameter("device", "/dev/video0")
        self.declare_parameter("file", "")
        self.declare_parameter("gst_pipeline", "")
        self.declare_parameter("intrinsics", "")
        self.declare_parameter("frame_id", "camera")
        self.declare_parameter("width", 960)
        self.declare_parameter("height", 720)
        self.declare_parameter("fps", 15.0)
        self.declare_parameter("loop", True)
        p = lambda name: self.get_parameter(name).value
        self.bridge = CvBridge()
        self.capture = self._open(p("source"), p("device"), p("file"), p("gst_pipeline"),
                                  int(p("width")), int(p("height")), float(p("fps")))
        if not self.capture.isOpened():
            raise RuntimeError("camera source did not open")
        self.frame_id = p("frame_id")
        self.loop = bool(p("loop"))
        self.file_path = p("file")
        info = self._camera_info(p("intrinsics"), p("width"), p("height"))
        self.image_pub = self.create_publisher(Image, "/finger/camera/image_raw",
                                               qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, "/finger/camera/camera_info",
                                              qos_profile_sensor_data)
        self.info = info
        self.timer = self.create_timer(1. / max(1e-3, float(p("fps"))), self.tick)
        self.get_logger().info(f"camera up: {p('source')} {p('device') or p('file')}")

    def _open(self, source, device, file, pipeline, width, height, fps):
        if source == "jetson":
            pipeline = pipeline or (
                f"rtspsrc location={device} latency=0 ! rtph264depay ! h264parse ! "
                "avdec_h264 ! videoconvert ! appsink drop=true max-buffers=1")
            return cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        if source == "jetson-tcp":
            # Same tunnel the serial-era viewer used: SSH forwards the Jetson's
            # H.264/Matroska stream to 127.0.0.1:8081.
            host, port = (device.rsplit(":", 1) if ":" in device
                          else ("127.0.0.1", "8081"))
            pipeline = pipeline or (
                f"tcpclientsrc host={host} port={port} ! matroskademux ! h264parse ! "
                "avdec_h264 ! videoconvert ! appsink drop=true max-buffers=1")
            return cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        if source == "gst":
            return cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        if source == "file":
            return cv2.VideoCapture(file)
        return cv2.VideoCapture(device, cv2.CAP_V4L2)

    def _camera_info(self, path, width, height):
        msg = CameraInfo()
        msg.header.frame_id = self.frame_id
        msg.width, msg.height = int(width), int(height)
        if path:
            data = json.loads(Path(path).read_text())
            k = np.asarray(data.get("K", data.get("camera_matrix")), dtype=float).reshape(3, 3)
            d = np.asarray(data.get("distortion", data.get("dist_coeffs", [0, 0, 0, 0, 0])),
                           dtype=float).ravel()
        else:
            f = 0.83 * width
            k = np.array([[f, 0, width / 2.], [0, f, height / 2.], [0, 0, 1.]])
            d = np.zeros(5)
        msg.k = k.ravel().tolist()
        msg.d = d.tolist()
        msg.p = [k[0, 0], 0., k[0, 2], 0., 0., k[1, 1], k[1, 2], 0., 0., 0., 1., 0.]
        msg.distortion_model = "plumb_bob"
        return msg

    def tick(self):
        ok, frame = self.capture.read()
        if not ok:
            if self.loop and self.file_path:
                self.capture.set(cv2.CAP_PROP_POS_FRAMES, 0)
            return
        stamp = self.get_clock().now().to_msg()
        header = stamp
        image = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        image.header.stamp = header
        image.header.frame_id = self.frame_id
        self.image_pub.publish(image)
        info = self.info
        info.header.stamp = header
        self.info_pub.publish(info)


def main(argv=None):
    rclpy.init(args=argv)
    node = CameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.capture.release()
        node.destroy_node()
        rclpy.shutdown()
