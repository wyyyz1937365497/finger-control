"""MuJoCo display for the finger, and the applied controller state.

The display model is generated from ``simulation/models/manifest.json`` as a
simplified kinematics-only MJCF: the hinge chain plus box geoms, no CAD mesh
assets.  It never subscribes ground truth.

Modes
  ``window``   interactive mujoco viewer (needs a display)
  ``image``    publish ``/finger/viz/image`` for Foxglove / remote viewing
  ``none`` / ``headless``  no rendering, relay only

Input
  ``/finger/joints``  estimator state
Output
  ``/finger/controller/joints``  the same JointState (header/names preserved)
  published only after its positions have actually been written to qpos.
"""
from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState

from .kinematics import build_model_xml


class JointView(Node):
    def __init__(self):
        super().__init__("mujoco_joint_view")
        here = Path(__file__).resolve()
        root = here.parents[4]
        self.declare_parameter("manifest", str(root / "simulation/models/manifest.json"))
        self.declare_parameter("mode", "window")           # window | image | none
        self.declare_parameter("width", 960)
        self.declare_parameter("height", 720)
        self.declare_parameter("rate_hz", 15.0)
        p = lambda name: self.get_parameter(name).value
        self.manifest = json.loads(Path(p("manifest")).read_text())
        self.width, self.height = int(p("width")), int(p("height"))
        self.model = mujoco.MjModel.from_xml_string(
            build_model_xml(self.manifest, self.width, self.height))
        self.data = mujoco.MjData(self.model)
        self.qadr = [self.model.joint(f"J{j}").qposadr[0] for j in range(1, 5)]
        self.camera_name = self.manifest["camera"]["name"]
        self.mode = str(p("mode"))
        self.viewer = None
        self.renderer = None
        self.bridge = CvBridge()
        self.image_pub = None
        if self.mode == "image":
            try:
                self.renderer = mujoco.Renderer(self.model, self.height, self.width)
            except Exception as error:  # noqa: BLE001 - headless is a valid mode
                self.get_logger().warn(f"offscreen renderer unavailable: {error}; "
                                       "running headless")
                self.mode = "headless"
            if self.renderer is not None:
                self.image_pub = self.create_publisher(Image, "/finger/viz/image", 2)
                self.create_timer(1.0 / max(1.0, float(p("rate_hz"))),
                                  self.publish_image)
        elif self.mode == "window":
            try:
                import mujoco.viewer as mujoco_viewer
                self.viewer = mujoco_viewer.launch_passive(self.model, self.data)
            except Exception as error:  # noqa: BLE001 - no display, keep relaying
                self.get_logger().warn(f"window viewer unavailable: {error}; "
                                       "running headless")
                self.mode = "headless"
        elif self.mode not in ("none", "headless"):
            self.get_logger().warn(f"unknown mode {self.mode!r}; running headless")
            self.mode = "headless"

        self.controller_pub = self.create_publisher(
            JointState, "/finger/controller/joints", 10)
        self.create_subscription(JointState, "/finger/joints", self.on_joints, 10)
        self.get_logger().info(f"joint view up ({self.mode})")

    def on_joints(self, msg: JointState):
        index = {name: i for i, name in enumerate(msg.name)}
        positions = []
        for j in range(1, 5):
            i = index.get(f"J{j}")
            if i is None or i >= len(msg.position):
                self.get_logger().warn(
                    f"ignoring incomplete JointState (missing J{j})",
                    throttle_duration_sec=2.0)
                return
            value = float(msg.position[i])
            if not np.isfinite(value):
                self.get_logger().warn(
                    f"ignoring JointState (non-finite J{j})",
                    throttle_duration_sec=2.0)
                return
            positions.append(value)
        self.data.qpos[self.qadr] = positions
        mujoco.mj_forward(self.model, self.data)
        # Relay only after the state is actually in the model; the estimator's
        # header and names are what the accuracy node brackets against.
        out = JointState()
        out.header = msg.header
        out.name = list(msg.name)
        out.position = list(msg.position)
        out.velocity = list(msg.velocity)
        out.effort = list(msg.effort)
        self.controller_pub.publish(out)
        if self.viewer is not None and self.viewer.is_running():
            self.viewer.sync()

    def publish_image(self):
        if self.renderer is None:
            return
        stamp = self.get_clock().now().to_msg()
        self.renderer.update_scene(self.data, camera=self.camera_name)
        frame = self.renderer.render().copy()
        image = self.bridge.cv2_to_imgmsg(frame, encoding="rgb8")
        image.header.stamp = stamp
        image.header.frame_id = "camera_optical_frame"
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
