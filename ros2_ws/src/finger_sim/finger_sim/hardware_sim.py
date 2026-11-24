"""MuJoCo as the bench: physics, four gyros, and a camera that sees the tags.

This is the *hardware* simulation. It answers the same topics the ESP32 and
the Jetson answer, so apriltag_ros and the joint estimator cannot tell which
side of the wiring they are on.

Topics out
  /finger/imu/link1..4        sensor_msgs/Imu, 100 Hz, calibrated mount frames
  /finger/camera/image_raw    sensor_msgs/Image, rendered tags
  /finger/camera/camera_info  sensor_msgs/CameraInfo
  /finger/sim/ground_truth    sensor_msgs/JointState
Topic in
  /finger/motors/cmd_array    std_msgs/Float64MultiArray, J1..J4 radians
"""
from __future__ import annotations

import json
import math
import threading
import time
from pathlib import Path

import cv2
import mujoco
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import Trigger

from .tags import draw_quad, marker_bitmap

def _model_path(stored, manifest_path):
    """Manifest paths are absolute; the repo is mounted at /ws in the container."""
    path = Path(stored)
    if path.exists():
        return path
    return Path(manifest_path).parent / path.name


GRAVITY = np.array([0., 0., -9.81])


def _quat_to_mat(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _transform(rotation, translation):
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = translation
    return out


class HardwareSim(Node):
    def __init__(self):
        super().__init__("mujoco_hardware_sim")
        here = Path(__file__).resolve()
        root = here.parents[4]
        self.declare_parameter("manifest", str(root / "simulation/models/manifest.json"))
        self.declare_parameter("mjcf", "")
        self.declare_parameter("imu_mount", str(root / "simulation/imu_mount_cad_20261123.json"))
        self.declare_parameter("imu_hz", 100.0)
        self.declare_parameter("camera_hz", 10.0)
        self.declare_parameter("width", 960)
        self.declare_parameter("height", 720)
        # 14 mm tags at half a metre are ~30 px; pulling the virtual camera in
        # gives the detector the corner quality the bench camera has, without
        # the 2 fps cost of a larger offscreen buffer.
        self.declare_parameter("camera_pull", 0.55)
        self.declare_parameter("render3d", True)
        self.declare_parameter("seed", 7)
        self.declare_parameter("tag_family", "36h11")
        self.declare_parameter("mount_error_deg", 2.0)
        self.declare_parameter("gyro_bias_rad_s", 0.01)
        p = lambda name: self.get_parameter(name).value
        self.manifest = json.loads(Path(p("manifest")).read_text())
        self.mount = json.loads(Path(p("imu_mount")).read_text())
        mjcf = p("mjcf") or self.manifest["mjcf_path"]
        self.model = mujoco.MjModel.from_xml_path(str(_model_path(mjcf, p("manifest"))))
        self.data = mujoco.MjData(self.model)
        self.model.opt.timestep = 0.001
        self._set_camera_pull(float(p("camera_pull")))
        self.rng = np.random.default_rng(int(p("seed")))
        self.width, self.height = int(p("width")), int(p("height"))
        self.bridge = CvBridge()

        self.k, self.dist, self.world_from_camera_cv = self._camera()
        self.markers = {int(m["id"]): m for m in self.manifest["markers"]}
        self.body_of = {int(m["id"]): m["body"] for m in self.manifest["markers"]}
        self.dictionary = p("tag_family")

        # The real mounts are hand-measured: give the emulator the same error
        # budget instead of a perfect alignment the estimator will never see.
        mount_sigma = np.radians(float(p("mount_error_deg")))
        self.channels = {}
        self.gyro_bias = {}
        for channel in self.mount["channels"]:
            joint = int(str(channel["joint"])[1:])
            error = cv2.Rodrigues(self.rng.normal(0., mount_sigma, 3))[0]
            self.channels[joint] = (
                channel["channel"],
                np.asarray(channel["R_body_sensor"], dtype=float) @ error,
                np.asarray(channel.get("T_body_sensor_offset_m", [0, 0, 0]), dtype=float))
            self.gyro_bias[joint] = self.rng.normal(0., float(p("gyro_bias_rad_s")), 3)

        self.target = np.zeros(4)
        self.armed = False
        self.last_cmd = -1e9
        self.qpos_index = [self.model.joint(f"J{j}").qposadr[0] for j in range(1, 5)]
        self.dof_index = [self.model.joint(f"J{j}").dofadr[0] for j in range(1, 5)]
        self.body_ids = {j: self.model.body(f"link{j}").id for j in range(1, 5)}
        self.previous_velocity = {j: None for j in range(1, 5)}

        self.create_subscription(Float64MultiArray, "/finger/motors/cmd_array",
                                 self.on_command, 10)
        self.create_subscription(Bool, "/finger/arm", self.on_arm, 1)
        self.create_service(Trigger, "/finger/stop", self.on_stop)
        self.imu_pubs = {j: self.create_publisher(Imu, f"/finger/imu/link{j}",
                                                  qos_profile_sensor_data) for j in range(1, 5)}
        # Reliable: apriltag_ros subscribes reliable and silently drops
        # best-effort publishers.
        self.image_pub = self.create_publisher(Image, "/finger/camera/image_raw", 2)
        self.info_pub = self.create_publisher(CameraInfo, "/finger/camera/camera_info", 2)
        self.truth_pub = self.create_publisher(JointState, "/finger/sim/ground_truth", 10)

        self.renderer = None
        if bool(p("render3d")):
            try:
                global_ = self.model.vis.global_
                global_.offwidth = max(global_.offwidth, self.width)
                global_.offheight = max(global_.offheight, self.height)
                self.renderer = mujoco.Renderer(self.model, self.height, self.width)
                self.get_logger().info("offscreen renderer ready")
            except Exception as error:  # noqa: BLE001 - fall back to flat background
                self.get_logger().warn(f"offscreen renderer unavailable: {error}")

        # Rendering takes ~80 ms per frame under OSMesa; doing it on the
        # executor thread starved the 100 Hz IMU timer. Physics stays on the
        # main thread, rendering reads a private copy of the state.
        self.render_data = mujoco.MjData(self.model)
        self.state_lock = threading.Lock()
        self.render_period = 1. / float(p("camera_hz"))
        self.rendering = threading.Event()
        self.rendering.set()
        self.render_thread = threading.Thread(target=self._render_loop, daemon=True)
        self.create_timer(1. / float(p("imu_hz")), self.imu_tick)
        self.render_thread.start()
        self.create_timer(0.02, self.truth_tick)
        self.get_logger().info("hardware sim up (disarmed; call /finger/arm)")

    # ---------------------------------------------------------------- helpers
    def _set_camera_pull(self, pull):
        name = self.manifest["camera"]["name"]
        camera_id = self.model.camera(name).id
        data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, data)
        if pull >= 1.:
            return
        base = data.body("base").xpos
        tip = data.site(self.manifest["tcp"]["site_name"]).xpos
        target = .5 * (base + tip)
        position = np.array(self.model.cam_pos[camera_id], dtype=float)
        new_position = target + (position - target) * pull
        look = target - new_position
        look /= np.linalg.norm(look)
        z_axis = -look
        up = np.array([0., 0., 1.])
        x_axis = np.cross(up, z_axis)
        if np.linalg.norm(x_axis) < 1e-6:
            x_axis = np.array([1., 0., 0.])
        x_axis /= np.linalg.norm(x_axis)
        y_axis = np.cross(z_axis, x_axis)
        rotation = np.column_stack([x_axis, y_axis, z_axis])
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, rotation.ravel())
        self.model.cam_pos[camera_id] = new_position
        self.model.cam_quat[camera_id] = quat

    def _camera(self):
        """Intrinsics and extrinsics of the camera actually used for rendering."""
        name = self.manifest["camera"]["name"]
        camera_id = self.model.camera(name).id
        data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, data)
        fovy = float(self.model.cam_fovy[camera_id])
        fy = .5 * self.height / np.tan(np.radians(fovy) * .5)
        k = np.array([[fy, 0., self.width / 2.],
                      [0., fy, self.height / 2.],
                      [0., 0., 1.]])
        dist = np.zeros(5)
        # MuJoCo cameras look down -z with +y up; the CV frame is +z forward,
        # +y down.
        flip = np.diag([1., -1., -1.])
        rotation = data.cam_xmat[camera_id].reshape(3, 3) @ flip
        world_from_camera = np.eye(4)
        world_from_camera[:3, :3] = rotation
        world_from_camera[:3, 3] = data.cam_xpos[camera_id]
        return k, dist, world_from_camera

    def _sensor_pose(self, joint):
        body = self.body_ids[joint]
        rotation = self.data.body(body).xmat.reshape(3, 3)
        position = self.data.body(body).xpos
        return _transform(rotation, position)

    # ------------------------------------------------------------------ input
    def on_arm(self, msg: Bool):
        self.armed = bool(msg.data)
        if not self.armed:
            self.target = np.zeros(4)
            self.last_cmd = -1e9
        self.get_logger().info("armed" if self.armed else "disarmed")

    def on_stop(self, request, response):
        self.armed = False
        self.last_cmd = -1e9
        response.success = True
        response.message = "stopped"
        return response

    def on_command(self, msg: Float64MultiArray):
        if not self.armed:
            return
        if len(msg.data) != 4:
            self.get_logger().warn("cmd_array needs exactly 4 values")
            return
        self.target = np.clip(np.asarray(msg.data, dtype=float), -0.6, 0.6)
        self.last_cmd = self.get_clock().now().nanoseconds * 1e-9

    # --------------------------------------------------------------- physics
    def _step(self, steps=10):
        now = self.get_clock().now().nanoseconds * 1e-9
        active = now - self.last_cmd < .5
        with self.state_lock:
            self._step_locked(steps, active)
        return active

    def _step_locked(self, steps, active):
        for _ in range(steps):
            if active:
                for index, j in enumerate(range(1, 5)):
                    address = self.qpos_index[index]
                    velocity = self.data.qvel[self.dof_index[index]]
                    torque = 1.2 * (self.target[index] - self.data.qpos[address]) - 0.05 * velocity
                    self.data.ctrl[index] = float(np.clip(torque, -.03, .03))
            else:
                self.data.ctrl[:] = 0.
            mujoco.mj_step(self.model, self.data)

    def imu_tick(self):
        self._step(int(round(1. / (100. * self.model.opt.timestep))))
        stamp = self.get_clock().now().to_msg()
        for j in range(1, 5):
            channel, rotation_body_sensor, offset = self.channels[j]
            body = self.body_ids[j]
            rotation = self.data.body(body).xmat.reshape(3, 3)
            velocity = self.data.cvel[body]      # [angular(3), linear(3)] world-aligned
            if self.previous_velocity[j] is None:
                acceleration = np.zeros(3)
                self.previous_velocity[j] = velocity[3:].copy()
            else:
                acceleration = (velocity[3:] - self.previous_velocity[j]) / max(
                    1e-6, self.model.opt.timestep * 10)
                self.previous_velocity[j] = velocity[3:].copy()
            to_sensor = rotation_body_sensor.T
            gyro = to_sensor @ rotation.T @ velocity[:3]
            accel = to_sensor @ rotation.T @ (acceleration - GRAVITY)
            # Measured noise levels from the bench calibration.
            gyro = gyro + self.gyro_bias[j] + self.rng.normal(0., .004, 3)
            accel = accel + self.rng.normal(0., .03, 3)
            msg = Imu()
            msg.header.stamp = stamp
            msg.header.frame_id = f"link{j}_imu"
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, gyro)
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = map(float, accel)
            msg.orientation_covariance[0] = -1.
            msg.angular_velocity_covariance[0] = 1.6e-5
            msg.angular_velocity_covariance[4] = 1.6e-5
            msg.angular_velocity_covariance[8] = 1.6e-5
            msg.linear_acceleration_covariance[0] = 9e-4
            msg.linear_acceleration_covariance[4] = 9e-4
            msg.linear_acceleration_covariance[8] = 9e-4
            self.imu_pubs[j].publish(msg)

    def truth_tick(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [f"J{j}" for j in range(1, 5)]
        msg.position = [float(self.data.qpos[a]) for a in self.qpos_index]
        msg.velocity = [float(self.data.qvel[a]) for a in self.dof_index]
        self.truth_pub.publish(msg)

    # ----------------------------------------------------------------- camera
    def _render_loop(self):
        while self.rendering.is_set():
            time.sleep(self.render_period)
            try:
                self.camera_tick()
            except Exception as error:  # noqa: BLE001 - keep the simulator alive
                self.get_logger().warn(f"render failed: {error}")

    def camera_tick(self):
        with self.state_lock:
            self.render_data.qpos[:] = self.data.qpos
            self.render_data.qvel[:] = self.data.qvel
            self.render_data.time = self.data.time
        mujoco.mj_forward(self.model, self.render_data)
        data = self.render_data
        if self.renderer is not None:
            self.renderer.update_scene(data, camera="phone_oblique")
            frame = self.renderer.render().copy()
            if frame.shape[1] != self.width or frame.shape[0] != self.height:
                frame = cv2.resize(frame, (self.width, self.height))
        else:
            frame = np.full((self.height, self.width, 3), 210, np.uint8)
        world_from_camera = self.world_from_camera_cv
        camera_from_world = np.linalg.inv(world_from_camera)
        for marker_id, marker in self.markers.items():
            body = self.body_of[marker_id]
            body_id = self.model.body(body).id
            world_from_body = _transform(data.body(body_id).xmat.reshape(3, 3),
                                         data.body(body_id).xpos)
            world_from_marker = world_from_body @ np.asarray(marker["T_body_marker"], dtype=float)
            rotation = camera_from_world[:3, :3] @ world_from_marker[:3, :3]
            translation = camera_from_world[:3, :3] @ world_from_marker[:3, 3] + camera_from_world[:3, 3]
            rvec = cv2.Rodrigues(rotation)[0]
            points = np.asarray(marker["corners_marker_m"], dtype=float)
            projected, _ = cv2.projectPoints(points, rvec, translation, self.k, self.dist)
            corners = projected.reshape(4, 2)
            side_m = np.linalg.norm(points[1] - points[0])
            pixels = 300 if side_m > .025 else 220
            draw_quad(frame, marker_bitmap(self.dictionary, marker_id, pixels), corners)
        header = self.get_clock().now().to_msg()
        image = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        image.header.stamp = header
        image.header.frame_id = "camera"
        self.image_pub.publish(image)
        info = CameraInfo()
        info.header.stamp = header
        info.header.frame_id = "camera"
        info.width, info.height = self.width, self.height
        info.k = self.k.ravel().tolist()
        info.d = self.dist.ravel().tolist()
        info.p = [self.k[0, 0], 0., self.k[0, 2], 0.,
                  0., self.k[1, 1], self.k[1, 2], 0., 0., 0., 1., 0.]
        info.distortion_model = "plumb_bob"
        self.info_pub.publish(info)


def main(argv=None):
    rclpy.init(args=argv)
    node = HardwareSim()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
