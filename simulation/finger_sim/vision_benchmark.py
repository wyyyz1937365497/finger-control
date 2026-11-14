"""RGB-only articulated-vision comparison; no serial, motor, or physical camera I/O.

prepare: render unmarked, neutral CAD on photographic clutter and generate noisy
manual CAD-landmark camera calibration. score: consume only RGB correspondences,
that calibration, and reference-CAD surfaces; read held-out q only for scoring.
Colored beads are a separate explicitly marker-assisted hardware alternative.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import time
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

from .kinematics import Kinematics

SIM = Path(__file__).resolve().parents[1]
WIDTH, HEIGHT = 480, 360
COLORS = ((240, 35, 35), (35, 240, 35), (35, 70, 245), (235, 35, 220))  # RGB
SOURCES = {name: f"https://raw.githubusercontent.com/opencv/opencv/4.x/samples/data/{name}"
           for name in ("fruits.jpg", "building.jpg", "home.jpg", "box_in_scene.png")}
SCENARIOS = ("plain", "photo_clutter", "moving_clutter", "lighting_blur",
             "partial_occlusion", "blackout_recovery", "fast_clutter")
METHODS = ("klt", "xfeat", "hybrid", "hybrid_stereo", "cad_edge",
           "cad_edge_yolo_mask", "color", "color_stereo", "color_ref", "color_ref_stereo")


def save_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def camera_pose(position):
    position = np.asarray(position, float)
    forward = np.array([0, 0, .115]) - position
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    T = np.eye(4)
    T[:3, :3] = np.column_stack((right, -up, forward))
    T[:3, 3] = position
    return T


def project_world(points, K, Twc):
    camera = (points - Twc[:3, 3]) @ Twc[:3, :3]
    pixels = camera @ K.T
    return pixels[:, :2] / pixels[:, 2:3], camera[:, 2]


class RenderRig:
    def __init__(self, manifest):
        tree = ET.parse(manifest["mjcf_path"])
        self.dot_points = []
        for i, marker in enumerate(manifest["markers"][1:]):
            T = np.array(marker["T_body_marker"])
            point = T[:3, 3] + T[:3, 2] * .003
            self.dot_points.append(point)
            body = tree.find(f".//body[@name='link{i+1}']")
            ET.SubElement(body, "geom", name=f"vision_dot_{i+1}", type="sphere",
                          size="0.003", pos=" ".join(map(str, point)), group="4",
                          contype="0", conaffinity="0",
                          rgba=" ".join(map(str, [*(np.array(COLORS[i]) / 255), 1])))
        # Resolve the existing CAD assets without writing a replacement model.
        for mesh in tree.findall("./asset/mesh"):
            mesh.set("file", str((Path(manifest["mjcf_path"]).parent / mesh.get("file")).resolve()))
        for texture in tree.findall("./asset/texture"):
            texture.set("file", str((Path(manifest["mjcf_path"]).parent / texture.get("file")).resolve()))
        self.model = mujoco.MjModel.from_xml_string(ET.tostring(tree.getroot(), encoding="unicode"))
        self.data = mujoco.MjData(self.model)
        self.camera = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, manifest["camera"]["name"])
        self.addresses = [self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, j["name"])]
                          for j in manifest["joints"]]
        self.labels = np.full(self.model.ngeom, -1, np.int8)
        for gid in range(self.model.ngeom):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
            if name.startswith(("vis_", "vision_dot_")):
                body = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, self.model.geom_bodyid[gid])
                self.labels[gid] = 0 if body == "base" else int(body[4:])
            if name.startswith("vis_"):
                self.model.geom_matid[gid] = -1
                self.model.geom_rgba[gid] = [.58, .60, .63, 1]
        self.options = mujoco.MjvOption()
        self.options.geomgroup[1] = 0  # hide ALL coded tags, tabs, calibration stand
        self.options.geomgroup[3] = 0  # hide collision proxies
        self.options.sitegroup[:] = 0
        self.renderer = mujoco.Renderer(self.model, height=HEIGHT, width=WIDTH)

    def render(self, q, Twc, dots=False, depth=False):
        self.data.qpos[self.addresses] = q
        self.model.cam_pos[self.camera] = Twc[:3, 3]
        Rgl = Twc[:3, :3] @ np.diag([1, -1, -1])
        self.model.cam_quat[self.camera] = Rotation.from_matrix(Rgl).as_quat(scalar_first=True)
        self.options.geomgroup[4] = int(dots)
        mujoco.mj_forward(self.model, self.data)
        self.renderer.update_scene(self.data, camera=self.camera, scene_option=self.options)
        self.renderer.disable_depth_rendering()
        self.renderer.disable_segmentation_rendering()
        rgb = self.renderer.render().copy()
        self.renderer.enable_segmentation_rendering()
        seg = self.renderer.render().copy()
        self.renderer.disable_segmentation_rendering()
        labels = np.full((HEIGHT, WIDTH), -1, np.int8)
        valid = (seg[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM)) & (seg[:, :, 0] >= 0)
        labels[valid] = self.labels[seg[:, :, 0][valid]]
        z = None
        if depth:
            self.renderer.enable_depth_rendering()
            z = self.renderer.render().copy()
            self.renderer.disable_depth_rendering()
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), labels, z

    def base_landmarks(self, K, Twc, labels, depth):
        candidates = []
        for gid in np.flatnonzero(self.labels == 0):
            if self.model.geom_type[gid] != int(mujoco.mjtGeom.mjGEOM_MESH):
                continue
            mid = self.model.geom_dataid[gid]
            adr, count = self.model.mesh_vertadr[mid], self.model.mesh_vertnum[mid]
            points = self.model.mesh_vert[adr:adr+count]
            world = points @ self.data.geom_xmat[gid].reshape(3, 3).T + self.data.geom_xpos[gid]
            candidates.extend(world)
        world = np.asarray(candidates)
        uv, z = project_world(world, K, Twc)
        good = (z > 0) & (uv[:, 0] > 1) & (uv[:, 0] < WIDTH-2) & (uv[:, 1] > 1) & (uv[:, 1] < HEIGHT-2)
        indices = np.flatnonzero(good)
        ij = np.rint(uv[indices]).astype(int)
        visible = ((labels[ij[:,1],ij[:,0]] == 0) &
                   (np.abs(depth[ij[:,1],ij[:,0]] - z[indices]) < .0015))
        world, uv = world[indices[visible]], uv[indices[visible]]
        if len(world) < 16:
            raise RuntimeError("fewer than 16 visible base CAD landmarks for manual calibration")
        # Spatially separated known CAD vertices represent MANUAL reference
        # annotations, not an automatically solved marker-free initialization.
        picked = [int(np.argmin(uv[:, 0] + uv[:, 1]))]
        for _ in range(15):
            distance = np.min(np.linalg.norm(uv[:, None] - uv[picked], axis=2), axis=1)
            picked.append(int(np.argmax(distance)))
        return world[picked], uv[picked]


def load_backgrounds(root, holdout=False):
    folder = root / "backgrounds"
    folder.mkdir(exist_ok=True)
    images, records = [], []
    sources = (SOURCES if not holdout else
               {name: f"https://raw.githubusercontent.com/opencv/opencv/4.x/samples/data/{name}"
                for name in ("stuff.jpg", "rubberwhale1.png")})
    for name, url in sources.items():
        path = folder / name
        if not path.exists():
            with urllib.request.urlopen(url, timeout=30) as response:
                path.write_bytes(response.read())
        image = cv2.imread(str(path))
        if image is None:
            raise RuntimeError(f"background image cannot be decoded: {path}")
        images.append(cv2.resize(image, (WIDTH, HEIGHT)))
        records.append({"url": url, "sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
    return images, records


def scene_image(rgb, labels, background, scenario, index, total, rng, view, reference_tip=None):
    moving = scenario in ("moving_clutter", "fast_clutter", "blackout_recovery")
    bg = np.roll(background, (index * 4 if moving else 0, index * 2 if moving else 0), axis=(0, 1)).copy()
    if scenario == "plain":
        bg[:] = [82, 86, 92]
    if moving:
        for k in range(10):
            x = (k * 53 + index * 7) % WIDTH
            y = (k * 79 + index * 3) % HEIGHT
            cv2.rectangle(bg, (x, y), (x+25, y+40), (110+k*4,)*3, 2)
    if scenario == "same_color_distractors":
        for color, offset in zip(COLORS, ((30, 18), (-25, -18), (22, -20), (10, 0))):
            center = tuple(np.rint(reference_tip + offset).astype(int))
            cv2.circle(bg, center, 3, color[::-1], -1, cv2.LINE_AA)
    mask = labels >= 0
    image = bg.copy()
    image[mask] = rgb[mask]
    if scenario == "same_color_distractors" and view == 0 and total//3 <= index < 2*total//3:
        # Only the distal colored bead is hidden, not the CAD body; the other view remains clear.
        hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
        hidden_bead = (labels == 4) & (hsv[:, :, 1] > 140)
        image[hidden_bead] = [125, 125, 125]
    full = scenario == "blackout_recovery" and total//3 <= index < total//2
    if full:
        image = bg.copy()
        mask[:] = False
    if scenario == "partial_occlusion" and view == 0 and total//3 <= index < 2*total//3:
        ys, xs = np.where(mask)
        if len(xs):
            x0, x1 = int(xs.min())-8, int(xs.max())+8
            y0, y1 = int(ys.min())-4, int(ys.min()+.43*(ys.max()-ys.min()))
            image[max(0,y0):y1, max(0,x0):x1] = bg[max(0,y0):y1, max(0,x0):x1]
            mask[max(0,y0):y1, max(0,x0):x1] = False
    if scenario in ("lighting_blur", "fast_clutter"):
        gain = .55 + .55 * (1 + np.sin(index*.6))
        image = np.clip(image.astype(float)*gain + rng.normal(0, 3, image.shape), 0, 255).astype(np.uint8)
        image = cv2.GaussianBlur(image, (5, 5), 1.2)
    return image, mask, full


def prepare(root, frames, holdout=False, scenarios=SCENARIOS):
    root.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((SIM / "models/manifest.json").read_text())
    kin = Kinematics(manifest)
    seed = 73603 if holdout else 63041
    rng = np.random.default_rng(seed)
    K = np.array(manifest["camera"]["K"], float) * .5
    K[2, 2] = 1
    backgrounds, sources = load_backgrounds(root, holdout)
    rig = RenderRig(manifest)
    positions = ([.32, -.22, .21], [.28, .29, .23])
    cameras, truth_cameras, anchors = {}, {}, {}
    for vi, position in enumerate(positions):
        name = ("oblique", "side")[vi]
        truth_camera = camera_pose(position)
        _, base_labels, base_depth = rig.render(np.zeros(4), truth_camera, depth=True)
        xyz, clicked = rig.base_landmarks(K, truth_camera, base_labels, base_depth)
        clicked = clicked + rng.normal(0, .25, clicked.shape)
        ok, rvec, tvec = cv2.solvePnP(xyz, clicked, K, None, flags=cv2.SOLVEPNP_SQPNP)
        if not ok:
            raise RuntimeError("manual CAD-landmark camera calibration failed")
        rvec, tvec = cv2.solvePnPRefineLM(xyz, clicked, K, None, rvec, tvec)
        Rcw = cv2.Rodrigues(rvec)[0]
        estimated = np.eye(4)
        estimated[:3, :3] = Rcw.T
        estimated[:3, 3] = -Rcw.T @ tvec.ravel()
        fit, _ = cv2.projectPoints(xyz, rvec, tvec, K, None)
        cameras[name] = {"K": K.tolist(), "world_from_camera": estimated.tolist(),
                         "calibration": "16 known CAD base landmarks, manual clicks with 0.25px Gaussian noise",
                         "reprojection_rmse_px": float(np.sqrt(np.mean((fit.reshape(-1,2)-clicked)**2)))}
        truth_cameras[name] = truth_camera.tolist()
        ref_rgb, labels, depth = rig.render(np.zeros(4), estimated, depth=True)
        anchor_path = root / f"anchors-{name}.npz"
        np.savez_compressed(anchor_path, labels=labels, depth=depth, reference_rgb=ref_rgb)
        anchors[name] = str(anchor_path.resolve())
    cases, truth = [], {}
    try:
        for si, scenario in enumerate(scenarios):
            t = np.linspace(0, 2*np.pi, frames)
            trajectory = np.radians(np.column_stack((12*np.sin(t), 8*np.sin(.7*t),
                                                     -14*np.sin(1.3*t), 16*np.sin(.9*t))))
            if scenario == "fast_clutter":
                trajectory = np.radians(np.column_stack((18*np.sign(np.sin(t)), 10*np.sin(2*t),
                                                         16*np.sign(np.sin(1.5*t)), -18*np.sin(2*t))))
                trajectory[0] = 0
            if holdout:
                phase, frequency = rng.uniform(-1, 1, 4), rng.uniform(.8, 1.8, 4)
                amplitude = np.array([14, 8, 15, 16]) * rng.uniform(.75, 1, 4)
                trajectory = np.radians(amplitude * (np.sin(t[:,None]*frequency + phase) - np.sin(phase)))
            truth[scenario] = {"q_rad": trajectory.tolist(), "fully_occluded": [], "masks": {}}
            for vi, view in enumerate(cameras):
                folder = root / scenario / view
                folder.mkdir(parents=True, exist_ok=True)
                Twc = np.array(truth_cameras[view])
                background = backgrounds[(vi + si) % len(backgrounds)]
                tip_pose = kin.body_pose(np.zeros(4), "link4")
                tip_world = np.array(rig.dot_points[3]) @ tip_pose[:3, :3].T + tip_pose[:3, 3]
                reference_tip = project_world(tip_world[None], K, Twc)[0][0]
                reference, ref_labels, _ = rig.render(np.zeros(4), Twc)
                reference, _, _ = scene_image(reference, ref_labels, background, scenario, 0, frames,
                                               rng, vi, reference_tip)
                ref_path = folder / "reference.png"
                cv2.imwrite(str(ref_path), reference)
                anchor = np.load(anchors[view])
                ref_mask = ((anchor['labels'] >= 1)*255).astype(np.uint8)
                ref_mask = cv2.erode(ref_mask, np.ones((3,3), np.uint8))
                mask_path = folder / "reference-mask.png"
                cv2.imwrite(str(mask_path), ref_mask)
                paths, color_paths, truth_masks = [], [], []
                for i, q in enumerate(trajectory):
                    for dots, key in ((False, "rgb"), (True, "color")):
                        rgb, labels, _ = rig.render(q, Twc, dots=dots)
                        image, visible_mask, full = scene_image(rgb, labels, background,
                                                                scenario, i, frames, rng, vi, reference_tip)
                        path = folder / f"{key}-{i:03d}.jpg"
                        cv2.imwrite(str(path), image, [cv2.IMWRITE_JPEG_QUALITY, 92])
                        (color_paths if dots else paths).append(str(path.resolve()))
                        if not dots:
                            gt_path = folder / f"truth-mask-{i:03d}.png"
                            cv2.imwrite(str(gt_path), visible_mask.astype(np.uint8)*255)
                            truth_masks.append(str(gt_path.resolve()))
                    if vi == 0:
                        truth[scenario]["fully_occluded"].append(full)
                truth[scenario]["masks"][view] = truth_masks
                cases.append({"name": scenario, "view": view, "reference": str(ref_path.resolve()),
                              "reference_mask": str(mask_path.resolve()), "frames": paths,
                              "color_frames": color_paths, "anchors": anchors[view]})
                print(f"rendered {scenario}/{view}: {frames} paired unmarked/color-aided frames", flush=True)
    finally:
        rig.renderer.close()
    save_json(root/"dataset.json", {"cases": cases, "cameras": cameras, "dot_points": [p.tolist() for p in rig.dot_points],
                                  "sources": sources, "seed": seed, "holdout": holdout, "size": [WIDTH, HEIGHT],
                                  "assumptions": ["fixed base", "declared zero reference", "known CAD",
                                                  "manual initial camera registration", "no IMU prior in this visual-only comparison"]})
    save_json(root/"truth.json", {"scenarios": truth, "camera_truth": truth_cameras})


class SurfaceProjector:
    def __init__(self, kin, camera, anchor):
        self.kin = kin
        self.K = np.array(camera["K"])
        self.Twc = np.array(camera["world_from_camera"])
        self.labels, self.depth = anchor['labels'], anchor['depth']

    def lift(self, xy):
        xy = np.asarray(xy, float).reshape(-1, 2)
        ij = np.rint(xy).astype(int)
        valid = (ij[:,0]>=0)&(ij[:,0]<WIDTH)&(ij[:,1]>=0)&(ij[:,1]<HEIGHT)
        keep = np.flatnonzero(valid)
        keep = keep[self.labels[ij[keep,1],ij[keep,0]] >= 1]
        uv, pixels = xy[keep], ij[keep]
        bodies = self.labels[pixels[:,1],pixels[:,0]]
        z = self.depth[pixels[:,1],pixels[:,0]]
        rays = np.column_stack(((uv[:,0]-self.K[0,2])/self.K[0,0],
                                (uv[:,1]-self.K[1,2])/self.K[1,1], np.ones(len(uv))))
        world = rays*z[:,None] @ self.Twc[:3,:3].T + self.Twc[:3,3]
        local = np.empty_like(world)
        for body in np.unique(bodies):
            T = self.kin.body_pose(np.zeros(4), f'link{body}')
            selected = bodies == body
            local[selected] = (world[selected]-T[:3,3]) @ T[:3,:3]
        return keep, bodies, local

    def project(self, q, bodies, local):
        world = np.empty_like(local, dtype=float)
        for body in np.unique(bodies):
            T = self.kin.body_pose(q, f'link{body}')
            selected = bodies == body
            world[selected] = local[selected] @ T[:3,:3].T + T[:3,3]
        return project_world(world, self.K, self.Twc)[0]


def fit_points(observations, initial, bounds, identified=False):
    started = time.perf_counter()
    count = sum(len(target) for _, _, _, target in observations)
    if count < 4:
        return {'q_rad': np.asarray(initial).tolist(), 'accepted': False, 'rank': 0,
                'pixel_rmse': None, 'elapsed_ms': (time.perf_counter()-started)*1000}
    def residual(q):
        return np.concatenate([(p.project(q, body, local)-target).ravel()
                               for p, body, local, target in observations])
    candidates = [np.asarray(initial)]
    result = least_squares(residual, candidates[0], bounds=(bounds[:,0], bounds[:,1]),
                           loss='soft_l1', f_scale=2, max_nfev=35, diff_step=1e-4)
    if np.sqrt(np.mean(residual(result.x)**2)) > 3:
        second = least_squares(residual, np.zeros(4), bounds=(bounds[:,0],bounds[:,1]),
                               loss='soft_l1', f_scale=2, max_nfev=35, diff_step=1e-4)
        if np.mean(residual(second.x)**2) < np.mean(residual(result.x)**2):
            result = second
    errors = residual(result.x).reshape(-1, 2)
    # Require a geometric inlier set, not a low robust-loss score on outliers.
    inliers = np.linalg.norm(errors, axis=1) < 3
    rmse = float(np.sqrt(np.mean(errors[inliers]**2))) if inliers.any() else float('inf')
    singular = np.linalg.svd(result.jac[np.repeat(inliers, 2)], compute_uv=False)
    rank = int(np.sum(singular > max(.2, singular[0]*1e-3))) if len(singular) else 0
    accepted = bool(rank == 4 and inliers.sum() >= 4 and inliers.mean() >= .65 and rmse < 2)
    if identified:
        # Unique color IDs cannot be discarded like generic feature mismatches.
        # Reject conflicting views using a declared 1px localization-noise budget.
        limit = chi2.ppf(.99, 2*count - 4)
        accepted = bool(accepted and inliers.all() and np.sum(errors**2) <= limit)
    return {'q_rad': result.x.tolist() if accepted else np.asarray(initial).tolist(),
            'accepted': accepted, 'rank': rank, 'pixel_rmse': rmse if np.isfinite(rmse) else None,
            'elapsed_ms': (time.perf_counter()-started)*1000, 'points': count}


def color_observation(image, projector, points, prior):
    began = time.perf_counter()
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    xy, body, local = [], [], []
    predictions = projector.project(prior, np.arange(1,5), points)
    for i, rgb in enumerate(COLORS):
        hue = int(cv2.cvtColor(np.uint8([[rgb[::-1]]]), cv2.COLOR_BGR2HSV)[0,0,0])
        delta = np.abs(hsv[:,:,0].astype(int)-hue)
        delta = np.minimum(delta,180-delta)
        mask = ((delta < 10)&(hsv[:,:,1]>140)&(hsv[:,:,2]>70)).astype(np.uint8)
        n, _, stats, centers = cv2.connectedComponentsWithStats(mask)
        choices = [k for k in range(1,n) if 5 <= stats[k,cv2.CC_STAT_AREA] <= 200
                   and np.linalg.norm(centers[k]-predictions[i]) < 40]
        if choices:
            best = min(choices, key=lambda k: np.linalg.norm(centers[k]-predictions[i]))
            xy.append(centers[best]); body.append(i+1); local.append(points[i])
    return (projector, np.asarray(body), np.asarray(local).reshape(-1,3), np.asarray(xy).reshape(-1,2)), (time.perf_counter()-began)*1000


def reference_color_points(image, projector, points):
    """Calibrate landmark anchors from the declared q=0 reference, not future q.

    As with natural-feature CAD lifting, the reference pixel is measured and
    only its depth comes from the nominal CAD prediction. This absorbs initial
    camera/centroid registration offsets without reading any scoring truth.
    """
    (_, bodies, local, pixels), _ = color_observation(image, projector, points, np.zeros(4))
    if len(bodies) != 4:
        return None
    calibrated = points.copy()
    for body, point, uv in zip(bodies, local, pixels):
        T = projector.kin.body_pose(np.zeros(4), f"link{body}")
        world = T[:3,:3] @ point + T[:3,3]
        z = ((world-projector.Twc[:3,3]) @ projector.Twc[:3,:3])[2]
        camera = np.array([(uv[0]-projector.K[0,2])/projector.K[0,0],
                           (uv[1]-projector.K[1,2])/projector.K[1,1], 1.]) * z
        measured_world = projector.Twc[:3,:3] @ camera + projector.Twc[:3,3]
        calibrated[body-1] = T[:3,:3].T @ (measured_world-T[:3,3])
    return calibrated


def score(root, features_path, methods=METHODS, tag=""):
    from .vision_edge import CadEdgeTracker
    dataset = json.loads((root/'dataset.json').read_text())
    # Truth is used below only after predictions have been generated.
    manifest = json.loads((SIM/'models/manifest.json').read_text())
    kin = Kinematics(manifest)
    bounds = np.array([j['range_rad'] for j in manifest['joints']])
    feature_data = (json.loads(Path(features_path).read_text()) if features_path is not None
                    else {"results": [], "yolo": []})
    features = {(r['case'],r['view'],r['method']):r['frames'] for r in feature_data['results']}
    yolo = {(r['case'],r['view']):r['frames'] for r in feature_data.get('yolo', [])}
    if feature_data.get('metadata', {}).get('errors'):
        raise RuntimeError(f"feature benchmark skipped inputs: {feature_data['metadata']['errors']}")
    cases = {(c['name'],c['view']): c for c in dataset['cases']}
    projections = {view: SurfaceProjector(kin, camera, np.load(root/f'anchors-{view}.npz'))
                   for view,camera in dataset['cameras'].items()}
    dots = np.array(dataset['dot_points'])
    rows = []
    scenarios = tuple(dict.fromkeys(c['name'] for c in dataset['cases']))
    for scenario in scenarios:
        state = {method: np.zeros(4) for method in methods}
        calibrated = {}
        if any(method.startswith('color_ref') for method in methods):
            for view in projections:
                reference = cv2.imread(cases[scenario,view]['color_frames'][0])
                calibrated[view] = reference_color_points(reference, projections[view], dots)
        primary = projections['oblique']
        anchor = np.load(root/'anchors-oblique.npz')
        edges = cv2.Canny(anchor['reference_rgb'], 45, 110)
        ys, xs = np.where((edges > 0)&(anchor['labels']>=1))
        selected = []
        for body in range(1,5):
            indices = np.flatnonzero(anchor['labels'][ys,xs] == body)
            selected.extend(indices[np.linspace(0,len(indices)-1,min(50,len(indices))).astype(int)] if len(indices) else [])
        _, edge_bodies, edge_points = primary.lift(np.column_stack((xs[selected],ys[selected])))
        edge = CadEdgeTracker(lambda q: primary.project(q, edge_bodies, edge_points), len(edge_points), bounds, np.zeros(4))
        masked_edge = CadEdgeTracker(lambda q: primary.project(q, edge_bodies, edge_points),
                                     len(edge_points), bounds, np.zeros(4))
        frames = len(cases[scenario,'oblique']['frames'])
        for i in range(frames):
            images = ({view: cv2.imread(cases[scenario,view]['frames'][i]) for view in projections}
                      if any(not m.startswith('color') for m in methods) else {})
            for method in (m for m in ('klt','xfeat','hybrid','hybrid_stereo') if m in methods):
                observations, elapsed = [], 0.
                for view in (projections if method.endswith('_stereo') else ['oblique']):
                    base = 'hybrid' if method.endswith('_stereo') else method
                    record = features[scenario,view,base][i]
                    ref = np.asarray(record['reference_xy']).reshape(-1,2)
                    now = np.asarray(record['image_xy']).reshape(-1,2)
                    keep, bodies, local = projections[view].lift(ref)
                    if len(keep):
                        observations.append((projections[view],bodies,local,now[keep]))
                    elapsed += record['elapsed_ms']
                result = fit_points(observations,state[method],bounds)
                result['elapsed_ms'] += elapsed
                if result['accepted']:
                    state[method] = np.array(result['q_rad'])
                rows.append({'scenario':scenario,'index':i,'method':method,**result})
            if 'cad_edge' in methods:
                result = edge.update(images['oblique'])
                rows.append({'scenario':scenario,'index':i,'method':'cad_edge',**result})
            if 'cad_edge_yolo_mask' in methods:
                predicted = yolo[scenario,'oblique'][i]
                masked_image = np.zeros_like(images['oblique'])
                if predicted.get('mask_path'):
                    mask = cv2.imread(predicted['mask_path'], cv2.IMREAD_GRAYSCALE)
                    masked_image[mask > 0] = images['oblique'][mask > 0]
                result = masked_edge.update(masked_image)
                result['elapsed_ms'] += predicted['elapsed_ms']
                rows.append({'scenario':scenario,'index':i,'method':'cad_edge_yolo_mask',**result})
            for method in (m for m in methods if m.startswith('color')):
                observations, elapsed = [], 0.
                for view in (projections if method.endswith('_stereo') else ['oblique']):
                    points = calibrated[view] if method.startswith('color_ref') else dots
                    if points is None:
                        continue
                    image = cv2.imread(cases[scenario,view]['color_frames'][i])
                    observation, milliseconds = color_observation(image,projections[view],points,state[method])
                    observations.append(observation); elapsed += milliseconds
                result = fit_points(observations,state[method],bounds,identified=True)
                result['elapsed_ms'] += elapsed
                if result['accepted']:
                    state[method] = np.array(result['q_rad'])
                rows.append({'scenario':scenario,'index':i,'method':method,**result})
        print('scored',scenario,flush=True)
    suffix = f"-{tag}" if tag else ""
    save_json(root/f'predictions{suffix}.json',rows)
    truth = json.loads((root/'truth.json').read_text())['scenarios']
    summaries = []
    for scenario in (*scenarios,'ALL'):
        for method in sorted({r['method'] for r in rows}):
            selected = [r for r in rows if r['method']==method and (scenario=='ALL' or r['scenario']==scenario)]
            accepted = [r for r in selected if r['accepted']]
            angles, tcp, wrong, hidden_valid = [], [], 0, 0
            for row in accepted:
                q = np.array(row['q_rad']); gt = np.array(truth[row['scenario']]['q_rad'][row['index']])
                error = np.degrees(q-gt)
                angles.extend(error.tolist())
                tcp.append(np.linalg.norm(kin.tcp_pose(q)[:3,3]-kin.tcp_pose(gt)[:3,3])*1000)
                wrong += int(np.max(np.abs(error))>5)
                hidden_valid += int(truth[row['scenario']]['fully_occluded'][row['index']])
            summaries.append({'scenario':scenario,'method':method,'frames':len(selected),
                              'accepted_percent':100*len(accepted)/len(selected),
                              'joint_rmse_deg':float(np.sqrt(np.mean(np.square(angles)))) if angles else None,
                              'tcp_rmse_mm':float(np.sqrt(np.mean(np.square(tcp)))) if tcp else None,
                              'false_accept_frames':wrong,'accepted_while_hidden':hidden_valid,
                              'median_ms':float(np.median([r['elapsed_ms'] for r in selected]))})
    report = {'schema':'finger-markerless-vision-benchmark-1','summary':summaries,
              'calibration':dataset['cameras'],'assumptions':dataset['assumptions'],
              'background_sources':dataset['sources'],'yolo':feature_data.get('yolo',[]),
              'limitations':['Synthetic RGB on photographic composites, not real-camera accuracy.',
                             'Known CAD and manually registered fixed cameras; no automatic camera calibration claim.',
                             'Colored method adds four 6mm beads at declared attachment points; it is NOT markerless.',
                             'Two-view methods require a second calibrated camera; no IMU prior was used.',
                             'Timing excludes rendering/data I/O; feature implementation metadata describes caching.']}
    report['selected_methods'] = list(methods)
    report['reference_color_calibration'] = "Uses only declared q=0 first-frame centroids and nominal CAD depths, never future pose truth."
    report['color_consistency_gate'] = "All identified points must agree; chi-square 99% gate assumes independent 1px coordinate noise. This is a model budget, not measured real-camera confidence."
    report['segmentation'] = []
    for (scenario, view), records in yolo.items():
        ious, hidden_detections = [], 0
        for i, record in enumerate(records):
            gt = cv2.imread(truth[scenario]['masks'][view][i], cv2.IMREAD_GRAYSCALE) > 0
            pred = (cv2.imread(record['mask_path'], cv2.IMREAD_GRAYSCALE) > 0
                    if record.get('mask_path') else np.zeros_like(gt))
            union = np.count_nonzero(gt | pred)
            if gt.any():
                ious.append(float(np.count_nonzero(gt & pred)/union))
            else:
                hidden_detections += int(bool(record['detected']))
        report['segmentation'].append({'scenario':scenario,'view':view,
                                       'mean_iou_visible':float(np.mean(ious)) if ious else None,
                                       'detections_while_fully_hidden':hidden_detections})
    save_json(root/f'report{suffix}.json',report)
    for result in summaries:
        if result['scenario']=='ALL':
            print(json.dumps(result),flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=('prepare','score'))
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--frames',type=int,default=30)
    parser.add_argument('--features',type=Path)
    parser.add_argument('--holdout',action='store_true',help='new backgrounds, new seed and new trajectories')
    parser.add_argument('--scenarios',nargs='+',choices=(*SCENARIOS,'same_color_distractors'),
                        default=list(SCENARIOS),help='render only the selected stress scenarios')
    parser.add_argument('--methods',nargs='+',choices=METHODS,default=list(METHODS))
    parser.add_argument('--tag',default='',help='separate result filename suffix')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    if args.action=='prepare':
        prepare(args.output.resolve(),args.frames,args.holdout,args.scenarios)
    else:
        if args.features is None and any(not m.startswith('color') for m in args.methods):
            parser.error('--features is required for non-color methods')
        score(args.output.resolve(),args.features.resolve() if args.features else None,args.methods,args.tag)


if __name__=='__main__':
    main()
