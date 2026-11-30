"""Recover the serial chain directly from calibrated tag corner pixels."""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares


class JointSolver:
    def __init__(self, manifest_path, marker_layout="", max_reprojection_px=2.0):
        manifest = json.loads(Path(manifest_path).read_text())
        joints = manifest["joints"]
        self.names = [joint["name"] for joint in joints]
        bodies = ["base", *(joint["body"] for joint in joints)]
        self.offset = [np.asarray(manifest["bodies"][body]["pos_in_parent_m"])
                       for body in bodies[1:]]
        self.axes = np.array([joint["axis_direction_cad"] for joint in joints])
        self.axes /= np.linalg.norm(self.axes, axis=1)[:, None]
        self.limits = np.asarray([joint["range_rad"] for joint in joints]).T
        self.max_reprojection_px = max_reprojection_px
        layout = json.loads(Path(marker_layout).read_text()) if marker_layout else manifest
        self.markers = {}
        for marker in layout["markers"]:
            tag_id, body = int(marker["id"]), bodies.index(marker["body"])
            mount = np.asarray(marker["T_body_marker"], dtype=float)
            h = float(marker["marker_size_m"]) / 2
            square = np.array([[-h, h, 0.], [h, h, 0.], [h, -h, 0.], [-h, -h, 0.]])
            if (tag_id in self.markers or not np.isfinite(h) or h <= 0
                    or mount.shape != (4, 4) or not np.all(np.isfinite(mount))
                    or not np.allclose(mount[3], [0, 0, 0, 1])
                    or not np.allclose(mount[:3, :3].T @ mount[:3, :3], np.eye(3), atol=1e-5)
                    or np.linalg.det(mount[:3, :3]) < 0.999):
                raise ValueError(f"invalid marker layout for ID {tag_id}")
            self.markers[tag_id] = (body, mount, square, square @ mount[:3, :3].T + mount[:3, 3])
        if not any(body == 0 for body, *_ in self.markers.values()):
            raise ValueError("marker layout needs a fixed base tag")
        self.previous = None

    def _fit(self, ids, pixels, k, initial):
        dofs = len(self.names)
        point_body = np.repeat([self.markers[i][0] for i in ids], 4)
        points = np.concatenate([self.markers[i][3] for i in ids])
        cached = None

        def evaluate(x):
            nonlocal cached
            if cached is not None and np.array_equal(x, cached[0]):
                return cached[1:]
            rotations, origins, axes_base = [np.eye(3)], [np.zeros(3)], []
            for axis, offset, q in zip(self.axes, self.offset, x[6:]):
                parent = rotations[-1]
                axes_base.append(parent @ axis)
                origins.append(origins[-1] + parent @ offset)
                rotations.append(parent @ cv2.Rodrigues(axis * q)[0])
            base_points = np.einsum("nij,nj->ni", np.asarray(rotations)[point_body], points)
            base_points += np.asarray(origins)[point_body]
            image, jac = cv2.projectPoints(base_points, x[:3], x[3:6], k, None)
            camera = cv2.Rodrigues(x[:3])[0]
            d_pixel_d_base = jac[:, 3:6].reshape(-1, 2, 3) @ camera
            d_pixel_d_q = np.zeros((len(points), 2, dofs))
            for j, axis in enumerate(axes_base):
                affected = point_body > j
                d_point = np.cross(axis, base_points[affected] - origins[j + 1])
                d_pixel_d_q[affected, :, j] = np.einsum(
                    "nij,nj->ni", d_pixel_d_base[affected], d_point)
            depth = base_points @ camera[2] + x[5]
            cached = (x.copy(), (image.reshape(-1, 2) - pixels).ravel(),
                      np.column_stack((jac[:, :6], d_pixel_d_q.reshape(-1, dofs))), depth)
            return cached[1:]

        lower = np.r_[np.full(6, -np.inf), self.limits[0]]
        upper = np.r_[np.full(6, np.inf), self.limits[1]]
        # SciPy's robust loss rescales residuals and Jacobians in place.
        fit = least_squares(lambda x: evaluate(x)[0].copy(), initial,
                            jac=lambda x: evaluate(x)[1].copy(), loss="soft_l1",
                            f_scale=1.0, x_scale="jac", bounds=(lower, upper), max_nfev=35)
        error, jac, depth = evaluate(fit.x)
        rmse = np.sqrt(np.mean(np.sum(error.reshape(-1, 4, 2)**2, axis=2), axis=1))
        if (np.any(depth <= 0) or np.any(rmse > self.max_reprojection_px)
                or np.linalg.matrix_rank(jac) < 6 + dofs):
            return None
        # The inverse projection Jacobian exposes poorly observable joints.
        sigma = np.linalg.norm(np.linalg.pinv(jac)[6:], axis=1) * max(0.25, float(rmse.mean()))
        if np.any(sigma > np.radians(3.0)):
            return None
        return fit.cost, fit.x, np.maximum(sigma, np.radians(0.25))

    def observe(self, detections, k):
        """Return CAD angles and their stddev in radians, or None if underconstrained."""
        ids = [i for i in self.markers if i in detections]
        anchors = [i for i in ids if self.markers[i][0] == 0]
        if not anchors or 8 * len(ids) < 6 + len(self.names) or not any(
                self.markers[i][0] == len(self.names) for i in ids):
            return None
        pixels = np.concatenate([detections[i] for i in ids])
        if self.previous is not None:
            best = self._fit(ids, pixels, k, self.previous)
            if best is not None:
                _, self.previous, sigma = best
                return self.previous[6:].copy(), sigma
        anchor = max(anchors, key=lambda i: cv2.contourArea(detections[i].astype(np.float32)))
        _, mount, square, _ = self.markers[anchor]
        ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            square, detections[anchor], k, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        fits = []
        for rvec, tvec in zip(rvecs, tvecs) if ok else ():
            rotation = cv2.Rodrigues(rvec)[0] @ mount[:3, :3].T
            translation = tvec.ravel() - rotation @ mount[:3, 3]
            initial = np.r_[cv2.Rodrigues(rotation)[0].ravel(), translation,
                            self.limits.mean(axis=0)]
            if np.all(np.isfinite(initial)):
                fit = self._fit(ids, pixels, k, initial)
                if fit is not None:
                    fits.append(fit)
        if not fits:
            return None
        _, self.previous, sigma = min(fits, key=lambda fit: fit[0])
        return self.previous[6:].copy(), sigma
