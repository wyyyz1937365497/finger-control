"""Foreground benchmark: 2-D articulated-finger correspondences without ArUco.

Reads a dataset JSON ({"cases": [{"name", "view", "reference",
"reference_mask", "frames": [image_path, ...]}]}, absolute paths) and, per
frame, reports reference<->image 2-D correspondences from three methods:

  klt    - Shi-Tomasi corners seeded in the reference image, tracked through
           the frame sequence with forward/backward Lucas-Kanade optical flow.
  xfeat  - XFeat (local models/accelerated_features, CPU) matched against the
           cached reference extraction; cosine similarity >= 0.82, reference
           points restricted to reference_mask.
  hybrid - XFeat-seeded correspondences tracked with forward/backward LK and
           refreshed with XFeat every 5 frames or when tracks run low.

YOLOE visual-prompt detection (models/yoloe-26n-seg.pt, prompted once per
case with the reference_mask bounding box, same API as live.py) is evaluated
separately in the "yolo" section: per frame it records detected, the
highest-confidence box_xyxy (or null) and the actual predicted union mask
saved as a PNG next to the output JSON (mask_path, or null). It is a 2-D
detection-availability signal only: it is NOT 3-D pose and never gates the
correspondence methods. YOLOE runs on the requested --device (default
cuda:0 on Windows, cpu elsewhere); a CUDA request without CUDA fails
loudly. Masks are predictions, never oracle/ground truth;
the reference robot mask is only used for reference-side filtering and the
visual prompt, never per frame.

All correspondences are 2-D image observations against the declared q=0 CAD
reference view; reference_xy is always the true reference-image location of
the correspondence, and no affine/rigid-motion filtering is applied (the
fingers articulate, so rigid-model rejection would discard real motion).
Track loss yields empty correspondences with no fabricated fallback. No GUI,
no camera or other hardware I/O; truth files are never read.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "models/accelerated_features"))
os.environ.setdefault("YOLO_CONFIG_DIR", str(ROOT / "models/ultralytics-config"))

import cv2
import numpy as np
import torch

MAX_CORRESPONDENCES = 96
XFEAT_TOP_K = 768
XFEAT_MIN_COSSIM = 0.82
KLT_FB_THRESHOLD_PX = 1.0
KLT_PARAMS = dict(
    winSize=(21, 21),
    maxLevel=3,
    criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01),
)
SHI_TOMASI_QUALITY = 0.01
SHI_TOMASI_MIN_DISTANCE = 5.0
HYBRID_REFRESH_EVERY = 5
HYBRID_MIN_TRACKS = 24
YOLO_IMGSZ = 416
YOLO_CONF = 0.25

METHODS = ("klt", "xfeat", "hybrid")

# YOLOE runs on CUDA on Windows, CPU elsewhere; XFeat stays on CPU.
DEFAULT_DEVICE = "cuda:0" if sys.platform == "win32" else "cpu"


def resolve_device(name: str) -> str:
    """Fail loudly when CUDA is requested but unavailable; never fall back to CPU."""
    if name.startswith("cuda") and not torch.cuda.is_available():
        raise SystemExit(f"error: YOLOE device '{name}' requested but torch.cuda.is_available() "
                         "is False; pass --device cpu or install a CUDA-enabled torch build")
    return name


class CaseError(Exception):
    """Dataset problem for one case; the case is skipped and reported."""


def elapsed_ms(started: float) -> float:
    return (time.perf_counter() - started) * 1000.0


def load_mask(mask_path: Path, size: tuple[int, int]) -> np.ndarray:
    image = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise CaseError(f"unreadable reference_mask: {mask_path}")
    if image.shape[:2] != size:
        image = cv2.resize(image, (size[1], size[0]), interpolation=cv2.INTER_NEAREST)
    return image > 127


def in_mask(mask: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Boolean selection of points (N, 2) that fall inside the mask."""
    height, width = mask.shape
    x = np.clip(np.rint(points[:, 0]).astype(int), 0, width - 1)
    y = np.clip(np.rint(points[:, 1]).astype(int), 0, height - 1)
    return mask[y, x]


def fb_track(prev_gray: np.ndarray, gray: np.ndarray, points: np.ndarray,
             fb_threshold: float = KLT_FB_THRESHOLD_PX):
    """Forward/backward LK. Returns (tracked points, boolean keep mask)."""
    count = len(points)
    if count == 0:
        return points.reshape(0, 2), np.zeros(0, dtype=bool)
    p0 = np.ascontiguousarray(points, dtype=np.float32).reshape(-1, 1, 2)
    forward, status_f, _ = cv2.calcOpticalFlowPyrLK(prev_gray, gray, p0, None, **KLT_PARAMS)
    forward = np.where(np.isfinite(forward), forward, p0)
    backward, status_b, _ = cv2.calcOpticalFlowPyrLK(gray, prev_gray, forward, None, **KLT_PARAMS)
    residual = np.linalg.norm(backward.reshape(-1, 2) - p0.reshape(-1, 2), axis=1)
    keep = (status_f.reshape(-1) == 1) & (status_b.reshape(-1) == 1) & (residual <= fb_threshold)
    return forward.reshape(-1, 2)[keep], keep


def cap_pairs(ref_xy: np.ndarray, cur_xy: np.ndarray, scores: np.ndarray,
              limit: int = MAX_CORRESPONDENCES):
    """Keep the strongest `limit` correspondences, ordered by reference score."""
    if len(ref_xy) > limit:
        order = np.argsort(-scores)[:limit]
        return ref_xy[order], cur_xy[order]
    return ref_xy, cur_xy


def mask_bbox(mask: np.ndarray) -> np.ndarray:
    """Bounding box xyxy of the robot mask, padded to >= 16 px per side
    (live.py rejects smaller prompts)."""
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        raise CaseError("reference_mask is empty; no robot pixels")
    x0, x1 = int(xs.min()), int(xs.max())
    y0, y1 = int(ys.min()), int(ys.max())
    height, width = mask.shape
    if x1 - x0 < 15:
        center, half = (x0 + x1) // 2, 8
        x0, x1 = max(0, center - half), min(width - 1, center + half)
    if y1 - y0 < 15:
        center, half = (y0 + y1) // 2, 8
        y0, y1 = max(0, center - half), min(height - 1, center + half)
    return np.array([[x0, y0, x1 + 1, y1 + 1]], dtype=np.float32)


class XFeatEngine:
    """Shared CPU XFeat wrapper; one instance serves xfeat and hybrid."""

    def __init__(self):
        from modules.xfeat import XFeat
        self.model = XFeat(top_k=XFEAT_TOP_K)

    def extract(self, frame_bgr: np.ndarray):
        started = time.perf_counter()
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        with torch.inference_mode():
            features = self.model.detectAndCompute(rgb)[0]
        return features, elapsed_ms(started)

    def match(self, reference_features: dict, frame_features: dict):
        started = time.perf_counter()
        if (len(reference_features["descriptors"]) == 0
                or len(frame_features["descriptors"]) == 0):
            empty = np.zeros((0, 2), dtype=np.float32)
            return empty, empty.copy(), np.zeros(0), elapsed_ms(started)
        with torch.inference_mode():
            idx_ref, idx_cur = self.model.match(reference_features["descriptors"],
                                                frame_features["descriptors"],
                                                min_cossim=XFEAT_MIN_COSSIM)
        ref_xy = reference_features["keypoints"][idx_ref].cpu().numpy()
        cur_xy = frame_features["keypoints"][idx_cur].cpu().numpy()
        scores = reference_features["scores"][idx_ref].cpu().numpy()
        return ref_xy, cur_xy, scores, elapsed_ms(started)


class YoloEngine:
    """YOLOE visual-prompt detection, prompted once per case (live.py API)."""

    def __init__(self, device: str = DEFAULT_DEVICE):
        from ultralytics import YOLOE
        self.device = resolve_device(device)
        self.model = YOLOE(str(ROOT / "models/yoloe-26n-seg.pt"))

    def set_prompt(self, reference_bgr: np.ndarray, box_xyxy: np.ndarray):
        # Per official YOLOE API, refer_image persists the visual embeddings.
        self.model.predict(reference_bgr, refer_image=reference_bgr,
                           visual_prompts={"bboxes": box_xyxy,
                                           "cls": np.array([0])},
                           imgsz=YOLO_IMGSZ, conf=YOLO_CONF,
                           device=self.device, verbose=False)

    def detect(self, frame_bgr: np.ndarray):
        """Returns (detected, best box_xyxy or None, union mask 0/255 or None,
        elapsed_ms). The union mask is the actual YOLOE prediction, never an
        oracle; the reference mask is only used once per case for the prompt."""
        started = time.perf_counter()
        result = self.model.predict(frame_bgr, imgsz=YOLO_IMGSZ, conf=YOLO_CONF,
                                    device=self.device, verbose=False)[0]
        if self.device.startswith("cuda"):
            torch.cuda.synchronize(self.device)  # CUDA timing needs a sync barrier
        elapsed = elapsed_ms(started)
        boxes = result.boxes
        detected = boxes is not None and len(boxes) > 0
        box_xyxy = None
        if detected:
            best = boxes.xyxy[int(torch.argmax(boxes.conf))].cpu().numpy()
            box_xyxy = [float(value) for value in best]
        mask = None
        if result.masks is not None and len(result.masks):
            data = result.masks.data.cpu().numpy()
            mask = np.any(data > 0.5, axis=0).astype(np.uint8) * 255
            if mask.shape != frame_bgr.shape[:2]:
                mask = cv2.resize(mask, (frame_bgr.shape[1], frame_bgr.shape[0]),
                                  interpolation=cv2.INTER_NEAREST)
        return detected, box_xyxy, mask, elapsed


class CaseContext:
    """Per-case cached reference data, built once (amortized across frames)."""

    def __init__(self, case: dict, xfeat: XFeatEngine | None, yolo: YoloEngine | None):
        self.name = case["name"]
        self.view = case["view"]
        reference_path = Path(case["reference"])
        reference = cv2.imread(str(reference_path), cv2.IMREAD_COLOR)
        if reference is None:
            raise CaseError(f"unreadable reference: {reference_path}")
        self.mask = load_mask(Path(case["reference_mask"]), reference.shape[:2])
        self.reference_gray = cv2.cvtColor(reference, cv2.COLOR_BGR2GRAY)

        corners = cv2.goodFeaturesToTrack(
            self.reference_gray, maxCorners=MAX_CORRESPONDENCES,
            qualityLevel=SHI_TOMASI_QUALITY, minDistance=SHI_TOMASI_MIN_DISTANCE,
            mask=self.mask.astype(np.uint8) * 255)
        self.shi_corners = (np.zeros((0, 2), dtype=np.float32) if corners is None
                            else corners.reshape(-1, 2).astype(np.float32))

        self.ref_features = None
        if xfeat is not None:
            features, _ = xfeat.extract(reference)
            inside = in_mask(self.mask, features["keypoints"].cpu().numpy())
            self.ref_features = {key: value[inside] for key, value in features.items()}

        if yolo is not None:
            yolo.set_prompt(reference, mask_bbox(self.mask))


def run_case(case: dict, xfeat: XFeatEngine | None, yolo: YoloEngine | None,
             save_masks: bool, mask_dir: Path):
    context = CaseContext(case, xfeat, yolo)
    slug = re.sub(r"[^A-Za-z0-9_.-]+", "_", f"{case['name']}_{case['view']}")
    rows = {method: [] for method in METHODS}
    yolo_frames = []

    klt_ref = context.shi_corners
    klt_cur = None
    prev_gray = context.reference_gray

    hy_ref = np.zeros((0, 2), dtype=np.float32)
    hy_cur = hy_ref

    for index, frame_path in enumerate(case["frames"]):
        frame = cv2.imread(str(frame_path), cv2.IMREAD_COLOR)
        if frame is None:
            raise CaseError(f"unreadable frame {index}: {frame_path}")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        frame_features, extract_ms = (None, 0.0)
        if xfeat is not None:
            frame_features, extract_ms = xfeat.extract(frame)

        # --- klt: Shi-Tomasi seeds tracked with forward/backward LK ---
        started = time.perf_counter()
        if klt_cur is None:
            tracked, keep = fb_track(context.reference_gray, gray, klt_ref)
            klt_cur, klt_ref = tracked, klt_ref[keep]
        else:
            tracked, keep = fb_track(prev_gray, gray, klt_cur)
            klt_cur, klt_ref = tracked, klt_ref[keep]
        rows["klt"].append({"index": index,
                            "reference_xy": klt_ref.tolist(),
                            "image_xy": klt_cur.tolist(),
                            "elapsed_ms": round(elapsed_ms(started), 3)})

        # --- xfeat: reference descriptors vs current frame ---
        if xfeat is not None:
            ref_xy, cur_xy, scores, match_ms = xfeat.match(context.ref_features,
                                                           frame_features)
            inside = in_mask(context.mask, ref_xy)
            ref_xy, cur_xy = cap_pairs(ref_xy[inside], cur_xy[inside], scores[inside])
            rows["xfeat"].append({"index": index,
                                  "reference_xy": ref_xy.tolist(),
                                  "image_xy": cur_xy.tolist(),
                                  "elapsed_ms": round(extract_ms + match_ms, 3)})

        # --- hybrid: LK tracking of XFeat correspondences, periodic refresh ---
        started = time.perf_counter()
        hybrid_ms = 0.0
        if xfeat is not None and (index % HYBRID_REFRESH_EVERY == 0
                                  or len(hy_cur) < HYBRID_MIN_TRACKS):
            ref_xy, cur_xy, scores, match_ms = xfeat.match(context.ref_features,
                                                           frame_features)
            inside = in_mask(context.mask, ref_xy)
            hy_ref, hy_cur = cap_pairs(ref_xy[inside], cur_xy[inside], scores[inside])
            hybrid_ms = extract_ms + match_ms
        else:
            tracked, keep = fb_track(prev_gray, gray, hy_cur)
            hy_cur, hy_ref = tracked, hy_ref[keep]
            hybrid_ms = elapsed_ms(started)
        rows["hybrid"].append({"index": index,
                               "reference_xy": hy_ref.tolist(),
                               "image_xy": hy_cur.tolist(),
                               "elapsed_ms": round(hybrid_ms, 3)})

        # --- yolo: independent detection availability, never gating above ---
        if yolo is not None:
            detected, box_xyxy, mask, yolo_ms = yolo.detect(frame)
            mask_path = None
            if save_masks and mask is not None:
                mask_path = mask_dir / f"{slug}_frame{index:04d}_mask.png"
                if cv2.imwrite(str(mask_path), mask):
                    mask_path = str(mask_path)
                else:
                    print(f"[mask write failed] {mask_path}",
                          file=sys.stderr, flush=True)
                    mask_path = None
            yolo_frames.append({"index": index,
                                "detected": bool(detected),
                                "box_xyxy": box_xyxy,
                                "mask_path": mask_path,
                                "elapsed_ms": round(yolo_ms, 3)})

        prev_gray = gray

    return rows, yolo_frames


def build_metadata(dataset_path: Path, threads: int, device: str = DEFAULT_DEVICE) -> dict:
    return {
        "dataset": str(dataset_path),
        "device": device,
        "threads": threads,
        "torch": torch.__version__,
        "opencv": cv2.__version__,
        "numpy": np.__version__,
        "environment_note":
            f"benchmark: torch {torch.__version__} on YOLOE device {device}, "
            f"OpenCV {cv2.__version__}, numpy {np.__version__}; "
            f"torch.set_num_threads({threads}), cv2.setNumThreads({threads}); "
            "XFeat runs on CPU.",
        "constants": {
            "max_correspondences_per_frame": MAX_CORRESPONDENCES,
            "xfeat_min_cossim": XFEAT_MIN_COSSIM,
            "klt_fb_threshold_px": KLT_FB_THRESHOLD_PX,
            "klt_win_size": list(KLT_PARAMS["winSize"]),
            "klt_pyr_levels": KLT_PARAMS["maxLevel"],
            "shi_tomasi_quality": SHI_TOMASI_QUALITY,
            "shi_tomasi_min_distance_px": SHI_TOMASI_MIN_DISTANCE,
            "hybrid_refresh_every_frames": HYBRID_REFRESH_EVERY,
            "hybrid_min_tracks": HYBRID_MIN_TRACKS,
            "yolo_imgsz": YOLO_IMGSZ,
            "yolo_conf": YOLO_CONF,
        },
        "amortization": {
            "reference_setup":
                "Shi-Tomasi seeding, XFeat reference extraction and YOLOE "
                "visual-prompt embedding run once per case and are excluded "
                "from per-frame elapsed_ms.",
            "klt":
                "elapsed_ms covers per-frame forward/backward LK only; no "
                "features are computed, so no amortization applies.",
            "xfeat":
                "elapsed_ms covers the shared per-frame XFeat inference plus "
                "reference-vs-frame matching; this equals the standalone "
                "per-frame cost of the xfeat method.",
            "hybrid":
                "elapsed_ms covers per-frame forward/backward LK; on refresh "
                "frames (every 5th frame or when fewer than 24 tracks remain) "
                "it additionally covers the shared per-frame XFeat inference "
                "and matching, which equals the standalone cost of hybrid.",
            "shared_inference":
                "XFeat current-frame inference is measured once per frame and "
                "reused across the xfeat and hybrid rows; hybrid is charged "
                "for it only on refresh frames. YOLOE detection is timed "
                "separately in the yolo section and never gates the "
                "correspondence methods.",
        },
        "yolo_prompt":
            "visual prompt set once per case from the reference_mask bounding "
            "box; detection is a 2-D availability signal, not 3-D pose. "
            "box_xyxy is the highest-confidence per-frame prediction (or "
            "null); mask_path points to the actual predicted union mask PNG "
            "(0/255, frame resolution) written next to the output JSON. "
            "Prediction masks are never used as oracle filters, and the "
            "reference robot mask is only applied to reference-side points "
            "and the prompt, never per frame.",
        "errors": [],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--device", default=DEFAULT_DEVICE,
                        help="YOLOE torch device (default: cuda:0 on Windows, cpu elsewhere)")
    parser.add_argument("--no-save-masks", action="store_true",
                        help="skip writing predicted YOLOE union-mask PNGs")
    args = parser.parse_args()

    torch.set_num_threads(args.threads)
    cv2.setNumThreads(args.threads)
    args.output.parent.mkdir(parents=True, exist_ok=True)

    cases = json.loads(args.dataset.read_text())["cases"]

    xfeat = yolo = None
    try:
        xfeat = XFeatEngine()
    except Exception as error:  # keep klt usable if the model fails to load
        print(f"[xfeat unavailable] {error}", file=sys.stderr, flush=True)
    try:
        yolo = YoloEngine(device=args.device)
    except Exception as error:  # detection check is optional
        print(f"[yolo unavailable] {error}", file=sys.stderr, flush=True)

    metadata = build_metadata(args.dataset, args.threads, args.device)
    results = []
    yolo_results = []

    for case in cases:
        try:
            rows, yolo_frames = run_case(case, xfeat, yolo,
                                         save_masks=not args.no_save_masks,
                                         mask_dir=args.output.parent)
        except CaseError as error:
            metadata["errors"].append(f"case {case['name']}/{case['view']}: {error}")
            print(f"[case skipped] {case['name']}/{case['view']}: {error}",
                  file=sys.stderr, flush=True)
            continue
        for method in METHODS:
            results.append({"case": case["name"], "view": case["view"],
                            "method": method, "frames": rows[method]})
        if yolo is not None:
            yolo_results.append({"case": case["name"], "view": case["view"],
                                 "frames": yolo_frames})
        print(f"[done] {case['name']}/{case['view']}: "
              f"{len(case['frames'])} frames", flush=True)

    if xfeat is None:
        metadata["errors"].append("xfeat unavailable: xfeat/hybrid rows are absent")
    if yolo is None:
        metadata["errors"].append("yolo unavailable: yolo section is empty")

    args.output.write_text(json.dumps({"results": results, "yolo": yolo_results,
                                       "metadata": metadata}, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
