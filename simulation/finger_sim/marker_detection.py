"""Shared OpenCV ArUco detection, with an opt-in high-recall real-camera mode.

AprilTag is used as a quadrilateral detector, NOT as a replacement dictionary.
Candidates must still decode in the declared ArUco family on original pixels.
No missing ID is inferred from its expected position or from an earlier frame.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class _Candidate:
    marker_id: int
    corners: np.ndarray
    source: str
    bit_errors: int
    border_errors: int
    scale: float


class ArucoDetector:
    def __init__(self, dictionary_name="DICT_4X4_50", *, recall=False, expected_ids=None):
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
        self.expected_ids = None if expected_ids is None else set(map(int, expected_ids))
        self.recall = recall
        self.last_diagnostics = {}
        self._detectors = {}
        for name in ("standard", "wide", "april", "aruco3") if recall else ("standard",):
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = (cv2.aruco.CORNER_REFINE_APRILTAG if name == "april"
                                             else cv2.aruco.CORNER_REFINE_SUBPIX)
            if name in ("april", "aruco3"):
                params.errorCorrectionRate = 1.0  # At most the dictionary's own correction budget.
            if name == "wide":
                params.adaptiveThreshWinSizeMax = 103
                params.adaptiveThreshWinSizeStep = 4
                params.perspectiveRemovePixelPerCell = 8
            if name == "aruco3":
                params.useAruco3Detection = True
            self._detectors[name] = cv2.aruco.ArucoDetector(self.dictionary, params)

    def _decode_original(self, gray, corners, marker_id):
        """Recheck bit evidence without contrast enhancement or an ID whitelist search."""
        size = self.dictionary.markerSize
        cell = 12
        side = (size + 2) * cell
        target = np.array([[0, 0], [side-1, 0], [side-1, side-1], [0, side-1]], np.float32)
        transform = cv2.getPerspectiveTransform(corners.astype(np.float32), target)
        patch = cv2.warpPerspective(gray, transform, (side, side))
        if np.std(patch) < 5:
            return None
        binary = cv2.threshold(patch, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)[1]
        cells = binary.reshape(size+2, cell, size+2, cell).transpose(0, 2, 1, 3)
        bits = (cells[:, :, 2:-2, 2:-2].mean(axis=(2, 3)) > 127).astype(np.uint8)
        border = np.ones_like(bits, dtype=bool)
        border[1:-1, 1:-1] = False
        border_errors = int(bits[border].sum())
        if border_errors > int(.35 * size * size):
            return None
        errors = int(self.dictionary.getDistanceToId(bits[1:-1, 1:-1], marker_id, True))
        if errors > self.dictionary.maxCorrectionBits:
            return None
        return errors, border_errors

    def detect(self, image_bgr):
        self.last_diagnostics = {"unexpected_ids": [], "encoding_rejected": 0,
                                 "ambiguous_ids": [], "selected": {}}
        if not self.recall:
            corners, ids, _ = self._detectors["standard"].detectMarkers(image_bgr)
            return {} if ids is None else {
                int(i): np.asarray(c, dtype=float).reshape(4, 2)
                for c, i in zip(corners, ids.ravel())}

        gray = (cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
                if image_bgr.ndim == 3 else image_bgr)
        images = {1.: gray}
        for scale in (.4, .5, .6, .75):
            images[scale] = cv2.resize(gray, None, fx=scale, fy=scale,
                                      interpolation=cv2.INTER_AREA)
        clahe = cv2.createCLAHE(2., (8, 8)).apply(gray)
        sharpen = cv2.addWeighted(gray, 1.8, cv2.GaussianBlur(gray, (0, 0), 1.1), -.8, 0)
        passes = [("standard", 1., gray, "raw")]
        for name in ("wide", "april", "aruco3"):
            scales = (1., .75, .6, .5, .4) if name == "aruco3" else (1., .75, .5)
            passes.extend((name, s, images[s], "raw") for s in scales)
        for name in ("wide", "aruco3"):
            passes.extend(((name, 1., clahe, "clahe"), (name, 1., sharpen, "sharpen")))

        candidates = []
        unexpected = set()
        for name, scale, image, variant in passes:
            corners, ids, _ = self._detectors[name].detectMarkers(image)
            if ids is None:
                continue
            for c, value in zip(corners, ids.ravel()):
                marker_id = int(value)
                if self.expected_ids is not None and marker_id not in self.expected_ids:
                    unexpected.add(marker_id)
                    continue
                # Rounded resize dimensions need separate x/y scale factors.
                c = np.asarray(c, dtype=float).reshape(4, 2)
                c *= [gray.shape[1] / image.shape[1], gray.shape[0] / image.shape[0]]
                evidence = self._decode_original(gray, c, marker_id)
                if evidence is None:
                    self.last_diagnostics["encoding_rejected"] += 1
                    continue
                candidates.append(_Candidate(marker_id, c, f"{name}/{variant}@{scale}",
                                             evidence[0], evidence[1], scale))

        output = {}
        for marker_id in sorted({c.marker_id for c in candidates}):
            clusters = []
            for candidate in (c for c in candidates if c.marker_id == marker_id):
                for cluster in clusters:
                    first = cluster[0].corners
                    side = np.linalg.norm(first - np.roll(first, -1, axis=0), axis=1).mean()
                    if np.sqrt(np.mean((candidate.corners-first)**2)) < max(3., .15*side):
                        cluster.append(candidate)
                        break
                else:
                    clusters.append([candidate])
            if len(clusters) != 1:
                self.last_diagnostics["ambiguous_ids"].append(marker_id)
                continue  # Same ID in incompatible locations/orientations is not a valid pose measurement.
            cluster = clusters[0]
            best = min(cluster, key=lambda c: (c.bit_errors, not c.source.startswith("standard/"),
                                               -c.scale, c.border_errors))
            output[marker_id] = best.corners
            self.last_diagnostics["selected"][str(marker_id)] = {
                "source": best.source, "bit_errors": best.bit_errors,
                "support": len({c.source for c in cluster})}
        self.last_diagnostics["unexpected_ids"] = sorted(unexpected)
        return output
