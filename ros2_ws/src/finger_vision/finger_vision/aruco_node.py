"""ArUco detection node.

The bench tags are ArUco 4x4_50; ``apriltag_ros`` only speaks AprilTag
families, and the ROS 2 ArUco wrappers publish marker poses without the four
corner pixels that the branch-continuity solver needs. This node is therefore
the one piece that stays local: detect, publish corners, do nothing else.

Topics
  in   /finger/camera/image_raw      sensor_msgs/Image
  in   /finger/camera/camera_info    sensor_msgs/CameraInfo
  out  /finger/tags                  finger_interfaces/TagDetectionArray
  out  /finger/camera/image_marked   sensor_msgs/Image (debug overlay)
"""
from __future__ import annotations

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from finger_interfaces.msg import TagCorners, TagDetectionArray

_DICTIONARIES = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_5X5_50": cv2.aruco.DICT_5X5_50,
    "DICT_6X6_50": cv2.aruco.DICT_6X6_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
}


class ArucoNode(Node):
    def __init__(self):
        super().__init__("aruco_detector")
        self.declare_parameter("dictionary", "DICT_4X4_50")
        self.declare_parameter("max_ids", 8)
        self.declare_parameter("publish_debug", False)
        self.declare_parameter("min_area_px", 40.0)
        self.declare_parameter("refine_subpix", True)
        self.max_ids = int(self.get_parameter("max_ids").value)
        self.min_area = float(self.get_parameter("min_area_px").value)
        self.publish_debug = bool(self.get_parameter("publish_debug").value)
        name = self.get_parameter("dictionary").value
        family = _DICTIONARIES.get(name)
        if family is None:
            raise RuntimeError(f"unknown ArUco dictionary {name!r}")
        self.dictionary = cv2.aruco.getPredefinedDictionary(family)
        self.detector = None
        self.parameters = None
        if hasattr(cv2.aruco, "ArucoDetector"):
            self.parameters = cv2.aruco.DetectorParameters()
            if bool(self.get_parameter("refine_subpix").value):
                self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.parameters.adaptiveThreshWinSizeMin = 5
            self.parameters.adaptiveThreshWinSizeMax = 35
            self.detector = cv2.aruco.ArucoDetector(self.dictionary, self.parameters)
        else:  # OpenCV 4.6 (Ubuntu 24.04)
            self.parameters = cv2.aruco.DetectorParameters_create()
            if bool(self.get_parameter("refine_subpix").value):
                self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.parameters.adaptiveThreshWinSizeMin = 5
            self.parameters.adaptiveThreshWinSizeMax = 35

        self.bridge = CvBridge()
        self.camera_info = None
        self.create_subscription(Image, "/finger/camera/image_raw", self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/finger/camera/camera_info", self.on_info,
                                 qos_profile_sensor_data)
        self.publisher = self.create_publisher(TagDetectionArray, "/finger/tags",
                                               qos_profile_sensor_data)
        self.debug_publisher = None
        if self.publish_debug:
            self.debug_publisher = self.create_publisher(Image, "/finger/camera/image_marked", 2)
        self.frames = 0
        self.get_logger().info(f"aruco detector up ({name})")

    def on_info(self, msg: CameraInfo):
        self.camera_info = msg

    def _detect(self, gray):
        if self.detector is not None:
            return self.detector.detectMarkers(gray)
        return cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.parameters)

    def on_image(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as error:  # noqa: BLE001 - wrong encoding from an odd source
            self.get_logger().warn(f"image conversion failed: {error}")
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self._detect(gray)
        out = TagDetectionArray()
        out.header = msg.header
        out.camera_frame = msg.header.frame_id or "camera"
        if ids is not None:
            for marker_id, quad in zip(ids.ravel(), corners):
                points = np.asarray(quad, dtype=float).reshape(4, 2)
                if cv2.contourArea(points.astype(np.float32)) < self.min_area:
                    continue
                if int(marker_id) >= self.max_ids:
                    continue
                detection = TagCorners()
                detection.header = msg.header
                detection.id = int(marker_id)
                detection.corners_px = points.ravel().tolist()
                out.detections.append(detection)
        self.publisher.publish(out)
        self.frames += 1
        if self.frames % 60 == 1:
            self.get_logger().info(f"frame {self.frames}: {len(out.detections)} tags")
        if self.debug_publisher is not None:
            overlay = frame.copy()
            if out.detections:
                cv2.aruco.drawDetectedMarkers(
                    overlay, [np.asarray(d.corners_px, dtype=float).reshape(1, 4, 2)
                              for d in out.detections],
                    np.asarray([[d.id] for d in out.detections], dtype=np.int32))
            debug = self.bridge.cv2_to_imgmsg(overlay, encoding="bgr8")
            debug.header = msg.header
            self.debug_publisher.publish(debug)


def main(argv=None):
    rclpy.init(args=argv)
    node = ArucoNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
