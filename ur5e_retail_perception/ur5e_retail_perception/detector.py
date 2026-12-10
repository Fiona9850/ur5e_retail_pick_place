"""Item detection pipeline (no ROS here, so it is easy to test and reuse).

1. Depth image + camera intrinsics  -> 3D point per pixel (camera optical frame)
2. Camera pose (TF)                 -> 3D points in the robot's world frame
3. Shelf geometry (retail_scene.yaml) -> keep only points standing ON a board INSIDE the shelf
4. Connected components             -> one candidate blob per item
5. Features (colour histogram + 3D size) -> trained classifier -> item name + confidence
6. Grasp point = centre of the blob's front face (closest to the robot)
"""
from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np

FEATURE_NAMES = ([f'hue_{i}' for i in range(12)] +
                 ['sat_mean', 'val_mean', 'colour_fraction', 'r', 'g', 'b',
                  'width', 'height', 'depth_seen', 'aspect'])


@dataclass
class Candidate:
    mask: np.ndarray            # bool HxW
    bbox: Tuple[int, int, int, int]   # x, y, w, h in pixels
    grasp_xyz: np.ndarray       # front-face centre, world frame
    size: np.ndarray            # depth_seen, width, height [m]
    features: np.ndarray
    label: str = ''
    confidence: float = 0.0


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def depth_to_world(depth: np.ndarray, K: np.ndarray, R: np.ndarray, t: np.ndarray) -> np.ndarray:
    """HxW depth [m] -> HxWx3 points in the world frame (NaN where invalid)."""
    h, w = depth.shape
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    z = depth.astype(np.float32)
    z[~np.isfinite(z) | (z < 0.1) | (z > 3.5)] = np.nan
    pts_cam = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=-1)
    return pts_cam @ R.T + t


class ShelfVolume:
    """Where items can be: above a board, inside the shelf, in front of the back panel."""

    def __init__(self, scene, clearance: float = 0.006):
        self.x_min = scene.shelf_front_x - 0.03
        self.x_max = scene.shelf_front_x + scene.shelf_depth - 0.008
        self.y_abs = scene.shelf_width / 2.0 - scene.shelf_thickness - 0.005
        tops = scene.board_tops
        t = scene.shelf_thickness
        self.bands = []
        # the last board is the shelf roof: items only stand on the boards below it
        for i in range(len(tops) - 1):
            self.bands.append((tops[i] + clearance, tops[i + 1] - t - 0.005, tops[i]))

    def mask(self, pts: np.ndarray) -> np.ndarray:
        x, y, z = pts[..., 0], pts[..., 1], pts[..., 2]
        with np.errstate(invalid='ignore'):
            m = (x > self.x_min) & (x < self.x_max) & (np.abs(y) < self.y_abs)
            band = np.zeros_like(m)
            for lo, hi, _ in self.bands:
                band |= (z > lo) & (z < hi)
        return m & band


def compute_features(rgb: np.ndarray, mask: np.ndarray, size: np.ndarray) -> np.ndarray:
    pix = rgb[mask].reshape(-1, 1, 3)
    hsv = cv2.cvtColor(pix, cv2.COLOR_RGB2HSV).reshape(-1, 3).astype(np.float32)
    hue, sat, val = hsv[:, 0] * 2.0, hsv[:, 1] / 255.0, hsv[:, 2] / 255.0   # hue in degrees
    coloured = (sat > 0.25) & (val > 0.15)
    hist, _ = np.histogram(hue[coloured], bins=12, range=(0, 360), weights=sat[coloured])
    hist = hist / (hist.sum() + 1e-6)
    mean_rgb = pix.reshape(-1, 3).mean(axis=0) / 255.0
    depth_seen, width, height = size
    return np.concatenate([
        hist, [sat.mean(), val.mean(), coloured.mean()], mean_rgb,
        [width, height, depth_seen, height / max(width, 1e-3)]]).astype(np.float32)


class ItemDetector:
    def __init__(self, scene, min_area_px: int = 120):
        self.volume = ShelfVolume(scene)
        self.min_area = min_area_px
        self.model = None
        self.classes: List[str] = []

    # ---------------------------------------------------------------- model
    def load_model(self, path: str) -> None:
        import joblib
        bundle = joblib.load(path)
        self.model, self.classes = bundle['model'], list(bundle['classes'])

    # ---------------------------------------------------------------- pipeline
    def segment(self, rgb: np.ndarray, depth: np.ndarray, K: np.ndarray,
                R: np.ndarray, t: np.ndarray) -> List[Candidate]:
        pts = depth_to_world(depth, K, R, t)
        mask = self.volume.mask(pts).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        out = []
        for k in range(1, n):
            if stats[k, cv2.CC_STAT_AREA] < self.min_area:
                continue
            m = labels == k
            p = pts[m]
            p = p[np.all(np.isfinite(p), axis=1)]
            if len(p) < self.min_area // 2:
                continue
            lo, hi = np.percentile(p, 2, axis=0), np.percentile(p, 98, axis=0)
            face = p[p[:, 0] < lo[0] + 0.012]
            grasp = np.array([lo[0], np.median(face[:, 1]), (lo[2] + hi[2]) / 2.0])
            size = hi - lo   # depth_seen (x), width (y), height (z)
            bbox = tuple(int(v) for v in stats[k, :4])
            out.append(Candidate(m, bbox, grasp, size, compute_features(rgb, m, size)))
        return out

    def classify(self, cands: List[Candidate]) -> List[Candidate]:
        if self.model is None or not cands:
            return cands
        proba = self.model.predict_proba(np.stack([c.features for c in cands]))
        for c, p in zip(cands, proba):
            i = int(np.argmax(p))
            c.label, c.confidence = self.classes[i], float(p[i])
        return cands

    def detect(self, rgb, depth, K, R, t) -> List[Candidate]:
        return self.classify(self.segment(rgb, depth, K, R, t))


def draw_detections(rgb: np.ndarray, cands: List[Candidate],
                    min_conf: float = 0.0, highlight: Optional[str] = None) -> np.ndarray:
    img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR).copy()
    for c in cands:
        x, y, w, h = c.bbox
        ok = c.confidence >= min_conf
        colour = (0, 220, 0) if ok else (0, 140, 255)
        if highlight and c.label == highlight:
            colour = (255, 0, 255)
        cv2.rectangle(img, (x, y), (x + w, y + h), colour, 2)
        text = f'{c.label or "?"} {c.confidence:.2f}'
        cv2.putText(img, text, (x, max(12, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, colour, 1, cv2.LINE_AA)
        gx, gy, gz = c.grasp_xyz
        cv2.putText(img, f'({gx:.2f},{gy:.2f},{gz:.2f})', (x, y + h + 13),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, colour, 1, cv2.LINE_AA)
    return img
