"""MuJoCo display for the real mechanism.

Subscribes ``/finger/joints`` and drives the CAD model with the estimated
angles. Two modes:

* ``window``  — interactive mujoco viewer (needs a display)
* ``image``   — publishes ``/finger/viz/image`` for Foxglove / remote viewing

Nothing here writes to motors; it is a display only.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import cv2
import mujoco
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState

from .tags import draw_quad, marker_bitmap


def _model_path(stored, manifest_path):
    """Manifest paths are absolute; the repo is mounted at /ws in the container."""
    path = Path(stored)
    if path.exists():
        return path
    return Path(manifest_path).parent / path.name


class JointView(Node):
    def __init__(self):
        super().__init__("mujoco_joint_view")
        here = Path(__file__).resolve()
        root = here.parents[4]
        self.declare_parameter("manifest", str(root / "simulation/models/manifest.json"))
        self.declare_parameter("mode", "window")           # window | image
        self.declare_parameter("show_markers", True)
        self.declare_parameter("width", 960)
        self.declare_parameter("height", 720)
        self.declare_parameter("camera", "phone_oblique")
        p = lambda name: self.get_parameter(name).value
        self.manifest = json.loads(Path(p("manifest")).read_text())
        self.model = mujoco.MjModel.from_xml_path(
            str(_model_path(self.manifest["mjcf_path"], p("manifest"))))
        self.data = mujoco.MjData(self.model)
        self.mode = p("mode")
        self.show_markers = bool(p("show_markers"))
        self.width, self.height = int(p("width")), int(p("height"))
        self.camera_name = p("camera")
        self.qadr = [self.model.joint(f"J{j}").qposadr[0] for j in range(1, 5)]
        self.positions = np.zeros(4)
        self.viewer = None
        self.renderer = None
        self.bridge = CvBridge()
        self.image_pub = None
        if self.mode == "image":
            self.renderer = mujoco.Renderer(self.model, self.height, self.width)
            self.image_pub = self.create_publisher(Image, "/finger/viz/image", 2)
            self.create_timer(1 / 15., self.publish_image)
        else:
            import mujoco.viewer as mujoco_viewer
            self.viewer = mujoco_viewer.launch_passive(self.model, self.data)
        self.create_subscription(JointState, "/finger/joints", self.on_joints, 10)
        self.get_logger().info(f"joint view up ({self.mode})")

    def on_joints(self, msg: JointState):
        index = {name: i for i, name in enumerate(msg.name)}
        for j in range(1, 5):
            i = index.get(f"J{j}")
            if i is not None and np.isfinite(msg.position[i]):
                self.positions[j - 1] = msg.position[i]
        self.data.qpos[self.qadr] = self.positions
        mujoco.mj_forward(self.model, self.data)
        if self.viewer is not None and self.viewer.is_running():
            self.viewer.sync()

    def publish_image(self):
        self.renderer.update_scene(self.data, camera=self.camera_name)
        frame = self.renderer.render().copy()
        header = self.get_clock().now().to_msg()
        image = self.bridge.cv2_to_imgmsg(frame, encoding="rgb8")
        image.header.stamp = header
        image.header.frame_id = "camera"
        self.image_pub.publish(image)


def main(argv=None):
    rclpy.init(args=argv)
    node = JointView()
    try:
        rclpy.spin(node)
    finally:
        if node.viewer is not None:
            node.viewer.close()
        node.destroy_node()
        rclpy.shutdown()
