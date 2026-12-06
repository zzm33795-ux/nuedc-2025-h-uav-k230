#!/usr/bin/env python3
"""Real downward-camera perception module for 2025 NUEDC Problem H (Gazebo K230 camera).

Performs genuine pixel-level computer vision on `/nuedc/k230/image` (640x480 RGB, 80 deg HFOV):
  1. Masked template detection with Lab chromaticity + brightness consistency verification
     for the 5 official wildlife species (elephant, tiger, wolf, monkey, peacock) using
     the cutouts in `sim/scripts/map_art/` — rejects green bushes, dark shadows, and
     frame artifacts while staying robust to realistic GC2093 sensor noise & mild distortion.
  2. Red takeoff circle (`A9B1`) HSV + circularity detector for GPS-free visual landing alignment.
  3. Downward red laser spot detector near the calibrated laser pixel for hit verification.
  4. Low-CPU ROS 2 node (`--ros2`) using Best-Effort KeepLast(1) QoS, central ROI search,
     and wall-clock rate throttling (~4 Hz) so Gazebo + PX4 lockstep stays at RTF ~1.0.
  5. Offline self-test mode (`--selftest-map`, optional `--stress-noise`) verifying precision/recall.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import select
import socket
import struct
import subprocess
import time
from typing import Any, Sequence

import cv2
import numpy as np

CAM_WIDTH = 640
CAM_HEIGHT = 480
CAM_HFOV_RAD = 1.3962634  # 80 deg (matches uav_5inch_k230/model.sdf)
CAM_FX = 390.4213  # Calibrated rectified intrinsics from uav_5inch_k230/model.sdf
CAM_FY = 390.4213
CAM_DIST_COEFFS = (-0.04, 0.01, 0.0, 0.0, 0.0)  # Brown k1, k2 from model.sdf

# Camera & laser geometry in base_link (meters):
#   k230_camera at x=+0.005, y=0; laser at x=-0.020, y=0 -> laser is 0.025m aft (-X_base = +v)
CAM_X_OFFSET_M = 0.005
LASER_X_OFFSET_M = -0.020

SPECIES_LENGTH_M = {
    "elephant": 0.30,
    "tiger": 0.15,
    "wolf": 0.15,
    "monkey": 0.15,
    "peacock": 0.15,
}

SPECIES_BGR = {
    "elephant": (180, 140, 80),
    "tiger": (30, 140, 245),
    "wolf": (190, 190, 190),
    "monkey": (60, 120, 190),
    "peacock": (180, 200, 30),
}


@dataclass(frozen=True)
class AnimalDetection:
    species: str
    variant: str
    score: float
    cx: float
    cy: float
    w: int
    h: int
    du_px: float  # cx - image_center_x
    dv_px: float  # cy - image_center_y
    angle_deg: int


@dataclass(frozen=True)
class VisionFrameResult:
    animals: list[AnimalDetection]
    red_circle: dict[str, float] | None
    laser_spot: dict[str, float] | None
    borders: dict[str, dict[str, float] | None] | None = None


class YOLO26nSubprocessDetector:
    """Persistent RTX-GPU YOLO26n inference client using yolo_infer_worker.py."""

    PROTO_PREFIX = "YOLOJSON:"

    def __init__(
        self,
        model_path: Path,
        python_bin: Path = Path("/home/zzm/.venvs/yolo26/bin/python"),
        conf: float = 0.50,
        imgsz: int = 640,
        device: str = "0",
        startup_timeout_s: float = 35.0,
        infer_timeout_s: float = 2.0,
    ) -> None:
        worker_script = Path(__file__).resolve().parent / "yolo_infer_worker.py"
        if not model_path.exists():
            raise FileNotFoundError(f"YOLO model not found: {model_path}")
        if not python_bin.exists():
            raise FileNotFoundError(f"YOLO python venv not found: {python_bin}")
        self.infer_timeout_s = infer_timeout_s
        self._stderr_file = open("/tmp/nuedc_yolo_worker.log", "wb")
        self.proc = subprocess.Popen(
            [
                str(python_bin),
                str(worker_script),
                "--model",
                str(model_path),
                "--conf",
                str(conf),
                "--imgsz",
                str(imgsz),
                "--device",
                str(device),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=self._stderr_file,
            bufsize=0,
        )
        try:
            info = self._read_proto_json(timeout_s=startup_timeout_s)
            if not info.get("ready"):
                raise RuntimeError(f"Unexpected YOLO26n worker handshake: {info}")
        except Exception:
            self.close()
            raise

    def _read_proto_json(self, timeout_s: float) -> dict[str, Any]:
        assert self.proc.stdout is not None
        fd = self.proc.stdout.fileno()
        deadline = time.monotonic() + timeout_s
        while True:
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise TimeoutError(f"YOLO26n worker timed out after {timeout_s:.1f}s")
            ready, _, _ = select.select([fd], [], [], rem)
            if not ready:
                raise TimeoutError(f"YOLO26n worker timed out after {timeout_s:.1f}s")
            raw_line = self.proc.stdout.readline()
            if not raw_line:
                raise RuntimeError("YOLO26n worker exited unexpectedly (see /tmp/nuedc_yolo_worker.log)")
            line = raw_line.decode("utf-8", errors="ignore").strip()
            if line.startswith(self.PROTO_PREFIX):
                return json.loads(line[len(self.PROTO_PREFIX):])

    def detect(self, frame_bgr: np.ndarray) -> list[AnimalDetection]:
        assert self.proc.stdin is not None
        contiguous = np.ascontiguousarray(frame_bgr, dtype=np.uint8)
        h, w = contiguous.shape[:2]
        raw = contiguous.tobytes()
        self.proc.stdin.write(struct.pack("<III", h, w, len(raw)))
        self.proc.stdin.write(raw)
        self.proc.stdin.flush()
        data = self._read_proto_json(timeout_s=self.infer_timeout_s)
        return [
            AnimalDetection(
                species=str(d["species"]),
                variant=str(d.get("variant", "yolo26n")),
                score=float(d["score"]),
                cx=float(d["cx"]),
                cy=float(d["cy"]),
                w=int(d["w"]),
                h=int(d["h"]),
                du_px=float(d["du_px"]),
                dv_px=float(d["dv_px"]),
                angle_deg=int(d.get("angle_deg", 0)),
            )
            for d in data.get("animals", [])
        ]

    def close(self) -> None:
        if self.proc.poll() is None:
            try:
                if self.proc.stdin:
                    self.proc.stdin.close()
                self.proc.wait(timeout=3.0)
            except Exception:
                self.proc.kill()
                try:
                    self.proc.wait(timeout=2.0)
                except Exception:
                    pass
        try:
            self._stderr_file.close()
        except Exception:
            pass


@dataclass(frozen=True)
class _TemplateEntry:
    species: str
    variant: str
    angle_deg: int
    bgr: np.ndarray
    mask: np.ndarray
    gray_coarse: np.ndarray
    mask_coarse: np.ndarray
    mask_bool: np.ndarray
    mean_l: float
    mean_a: float
    mean_b: float
    std_l: float


def _rotate_rgba(rgba: np.ndarray, angle_deg: int) -> np.ndarray:
    a = angle_deg % 360
    if a == 0:
        return rgba
    if a == 90:
        return cv2.rotate(rgba, cv2.ROTATE_90_CLOCKWISE)
    if a == 180:
        return cv2.rotate(rgba, cv2.ROTATE_180)
    if a == 270:
        return cv2.rotate(rgba, cv2.ROTATE_90_COUNTERCLOCKWISE)
    h, w = rgba.shape[:2]
    mat = cv2.getRotationMatrix2D((w * 0.5, h * 0.5), -a, 1.0)
    return cv2.warpAffine(rgba, mat, (w, h), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0, 0))


def _crop_opaque(rgba: np.ndarray, alpha_thresh: int = 128) -> np.ndarray:
    ys, xs = np.where(rgba[:, :, 3] >= alpha_thresh)
    if len(xs) == 0:
        return rgba
    return rgba[int(ys.min()):int(ys.max()) + 1, int(xs.min()):int(xs.max()) + 1]


class K230VisionDetector:
    """Real-pixel wildlife, takeoff red-circle, and downward red laser-spot detector."""

    def __init__(
        self,
        art_dir: Path,
        altitude_m: float = 1.31,
        angles_deg: Sequence[int] = (0,),
        scales: Sequence[float] = (0.93, 1.01),
        score_threshold: float = 0.75,
        min_ccoeff: float = 0.56,
        min_sqdiff_sim: float = 0.72,
        max_chroma_dist: float = 16.0,
        luma_ratio_bounds: tuple[float, float] = (0.52, 1.65),
        roi_margin_frac: float = 0.16,
        undistort: bool = False,
        yolo_model: Path | None = None,
        yolo_conf: float = 0.45,
        yolo_python: Path = Path("/home/zzm/.venvs/yolo26/bin/python"),
    ) -> None:
        self.art_dir = art_dir
        self.altitude_m = altitude_m
        self.score_threshold = score_threshold
        self.min_ccoeff = min_ccoeff
        self.min_sqdiff_sim = min_sqdiff_sim
        self.max_chroma_dist = max_chroma_dist
        self.luma_ratio_bounds = luma_ratio_bounds
        if not (0.0 <= roi_margin_frac < 0.45):
            raise ValueError(f"roi_margin_frac must be in [0.0, 0.45), got {roi_margin_frac}")
        self.roi_margin_frac = roi_margin_frac
        self.undistort = undistort
        self._map1: np.ndarray | None = None
        self._map2: np.ndarray | None = None
        if self.undistort:
            cam_mtx = np.array(
                [[CAM_FX, 0.0, CAM_WIDTH * 0.5], [0.0, CAM_FY, CAM_HEIGHT * 0.5], [0.0, 0.0, 1.0]],
                dtype=np.float64,
            )
            dist = np.array(CAM_DIST_COEFFS, dtype=np.float64)
            self._map1, self._map2 = cv2.initUndistortRectifyMap(
                cam_mtx, dist, None, cam_mtx, (CAM_WIDTH, CAM_HEIGHT), cv2.CV_16SC2
            )
        self.yolo_detector: YOLO26nSubprocessDetector | None = None
        self.templates: list[_TemplateEntry] = []
        if yolo_model is not None:
            self.yolo_detector = YOLO26nSubprocessDetector(
                model_path=yolo_model,
                python_bin=yolo_python,
                conf=yolo_conf,
            )
        else:
            self._load_templates(angles_deg, scales)

    def close(self) -> None:
        if self.yolo_detector is not None:
            self.yolo_detector.close()

    def rectify(self, frame_bgr: np.ndarray) -> np.ndarray:
        if self.undistort and self._map1 is not None and self._map2 is not None and frame_bgr.shape[:2] == (CAM_HEIGHT, CAM_WIDTH):
            return cv2.remap(frame_bgr, self._map1, self._map2, interpolation=cv2.INTER_LINEAR)
        return frame_bgr

    def _load_templates(self, angles_deg: Sequence[int], scales: Sequence[float]) -> None:
        px_per_m = CAM_FX / max(self.altitude_m, 0.3)
        erode_kernel = np.ones((3, 3), np.uint8)
        for png in sorted(self.art_dir.glob("*.png")):
            stem = png.stem  # e.g. elephant_1
            species = stem.split("_")[0].lower()
            if species not in SPECIES_LENGTH_M:
                continue
            rgba = cv2.imread(str(png), cv2.IMREAD_UNCHANGED)
            if rgba is None or rgba.ndim != 3 or rgba.shape[2] != 4:
                continue
            target_len_px = SPECIES_LENGTH_M[species] * px_per_m

            for s in scales:
                long_side = max(rgba.shape[0], rgba.shape[1])
                scale_f = (target_len_px * s) / max(long_side, 1)
                nw = max(12, int(round(rgba.shape[1] * scale_f)))
                nh = max(12, int(round(rgba.shape[0] * scale_f)))
                resized = _crop_opaque(cv2.resize(rgba, (nw, nh), interpolation=cv2.INTER_AREA))
                for ang in angles_deg:
                    rot = _rotate_rgba(resized, ang)
                    bgr = rot[:, :, :3].copy()
                    raw_mask = (rot[:, :, 3] >= 128).astype(np.uint8) * 255
                    # Erode 1px to exclude anti-aliased cutout edges & warm keyline halo
                    eroded = cv2.erode(raw_mask, erode_kernel, iterations=1)
                    mask = eroded if int(np.count_nonzero(eroded)) >= 30 else raw_mask
                    if int(np.count_nonzero(mask)) < 30:
                        continue
                    mask_bool = mask > 0
                    # Precompute 1/3-scale grayscale coarse templates (~15x faster than 0.5x BGR)
                    cw_t = max(6, int(round(bgr.shape[1] / 3.0)))
                    ch_t = max(6, int(round(bgr.shape[0] / 3.0)))
                    gray_full = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                    gray_coarse = cv2.resize(gray_full, (cw_t, ch_t), interpolation=cv2.INTER_AREA)
                    mask_coarse = (cv2.resize(mask, (cw_t, ch_t), interpolation=cv2.INTER_NEAREST) >= 128).astype(np.uint8) * 255
                    if int(np.count_nonzero(mask_coarse)) < 8:
                        mask_coarse = np.full((ch_t, cw_t), 255, dtype=np.uint8)
                    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
                    l_vals = lab[:, :, 0][mask_bool].astype(np.float32)
                    a_vals = lab[:, :, 1][mask_bool].astype(np.float32)
                    b_vals = lab[:, :, 2][mask_bool].astype(np.float32)
                    self.templates.append(
                        _TemplateEntry(
                            species=species,
                            variant=stem,
                            angle_deg=ang,
                            bgr=bgr,
                            mask=mask,
                            gray_coarse=gray_coarse,
                            mask_coarse=mask_coarse,
                            mask_bool=mask_bool,
                            mean_l=float(np.mean(l_vals)),
                            mean_a=float(np.mean(a_vals)),
                            mean_b=float(np.mean(b_vals)),
                            std_l=float(np.std(l_vals)),
                        )
                    )

    def _passes_color_consistency(self, patch_lab: np.ndarray, tmpl: _TemplateEntry) -> bool:
        """Reject bushes, dark shadows, and frame parts using masked Lab chromaticity & luma."""
        l_vals = patch_lab[:, :, 0][tmpl.mask_bool].astype(np.float32)
        a_vals = patch_lab[:, :, 1][tmpl.mask_bool].astype(np.float32)
        b_vals = patch_lab[:, :, 2][tmpl.mask_bool].astype(np.float32)
        if l_vals.size == 0:
            return False

        mean_l = float(np.mean(l_vals))
        luma_ratio = mean_l / max(tmpl.mean_l, 1.0)
        if not (self.luma_ratio_bounds[0] <= luma_ratio <= self.luma_ratio_bounds[1]):
            return False

        # Reject flat/uniform patches when template has internal texture
        if tmpl.std_l >= 12.0 and float(np.std(l_vals)) < tmpl.std_l * 0.30:
            return False

        da = float(np.mean(a_vals)) - tmpl.mean_a
        db = float(np.mean(b_vals)) - tmpl.mean_b
        chroma_dist = math.hypot(da, db)
        return chroma_dist <= self.max_chroma_dist

    def detect_animals(
        self,
        frame_bgr: np.ndarray,
        roi_margin_frac: float | None = None,
    ) -> list[AnimalDetection]:
        if self.yolo_detector is not None:
            return self.yolo_detector.detect(frame_bgr)
        h_img, w_img = frame_bgr.shape[:2]
        margin = self.roi_margin_frac if roi_margin_frac is None else roi_margin_frac
        if not (0.0 <= margin < 0.45):
            raise ValueError(f"roi_margin_frac must be in [0.0, 0.45), got {margin}")
        x0 = int(w_img * margin)
        y0 = int(h_img * margin)
        x1 = w_img - x0
        y1 = h_img - y0
        if x1 <= x0 + 16 or y1 <= y0 + 16:
            return []
        crop = frame_bgr[y0:y1, x0:x1]
        ch, cw = crop.shape[:2]
        crop_gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
        coarse_w = max(16, int(round(cw / 3.0)))
        coarse_h = max(16, int(round(ch / 3.0)))
        scale_x = cw / float(coarse_w)
        scale_y = ch / float(coarse_h)
        crop_coarse = cv2.resize(crop_gray, (coarse_w, coarse_h), interpolation=cv2.INTER_AREA)
        crop_lab: np.ndarray | None = None

        raw: list[AnimalDetection] = []
        coarse_thresh = max(0.56, self.min_ccoeff - 0.06)
        refine_pad = 5

        for tmpl in self.templates:
            th, tw = tmpl.bgr.shape[:2]
            cth, ctw = tmpl.gray_coarse.shape[:2]
            if th >= ch or tw >= cw or cth >= crop_coarse.shape[0] or ctw >= crop_coarse.shape[1]:
                continue

            # Stage 1: Fast 1/3-scale grayscale coarse masked CCOEFF screening (~18ms total)
            r_coarse = np.nan_to_num(
                cv2.matchTemplate(crop_coarse, tmpl.gray_coarse, cv2.TM_CCOEFF_NORMED, mask=tmpl.mask_coarse),
                nan=-1.0, posinf=-1.0, neginf=-1.0,
            )
            cys, cxs = np.where(r_coarse >= coarse_thresh)
            if len(cxs) == 0:
                continue

            # Deduplicate coarse peaks and refine only small full-res patches around top peaks
            order = np.argsort(r_coarse[cys, cxs])[::-1]
            coarse_peaks: list[tuple[int, int]] = []
            for idx in order[:32]:
                cx_c, cy_c = int(cxs[idx]), int(cys[idx])
                if any(abs(cx_c - tx) < ctw * 0.45 and abs(cy_c - ty) < cth * 0.45 for tx, ty in coarse_peaks):
                    continue
                coarse_peaks.append((cx_c, cy_c))
                if len(coarse_peaks) >= 4:
                    break

            if crop_lab is None:
                crop_lab = cv2.cvtColor(crop, cv2.COLOR_BGR2LAB)

            taken: list[tuple[int, int]] = []
            for cx_c, cy_c in coarse_peaks:
                est_x = int(round(cx_c * scale_x))
                est_y = int(round(cy_c * scale_y))
                rx0 = max(0, est_x - refine_pad)
                ry0 = max(0, est_y - refine_pad)
                rx1 = min(cw, est_x + tw + refine_pad)
                ry1 = min(ch, est_y + th + refine_pad)
                if (rx1 - rx0) < tw or (ry1 - ry0) < th:
                    continue
                sub = crop[ry0:ry1, rx0:rx1]
                r_cc = np.nan_to_num(
                    cv2.matchTemplate(sub, tmpl.bgr, cv2.TM_CCOEFF_NORMED, mask=tmpl.mask),
                    nan=-1.0, posinf=-1.0, neginf=-1.0,
                )
                if float(np.max(r_cc)) < self.min_ccoeff:
                    continue
                r_sq = 1.0 - np.nan_to_num(
                    cv2.matchTemplate(sub, tmpl.bgr, cv2.TM_SQDIFF_NORMED, mask=tmpl.mask),
                    nan=1.0, posinf=1.0, neginf=1.0,
                )
                res = 0.5 * r_cc + 0.5 * r_sq
                # Rank only aligned positions that satisfy all three score gates, then check Lab consistency
                valid_ys, valid_xs = np.where(
                    (res >= self.score_threshold)
                    & (r_cc >= self.min_ccoeff)
                    & (r_sq >= self.min_sqdiff_sim)
                )
                if len(valid_xs) == 0:
                    continue
                v_order = np.argsort(res[valid_ys, valid_xs])[::-1]
                for v_idx in v_order[:12]:
                    lx, ly = int(valid_xs[v_idx]), int(valid_ys[v_idx])
                    px, py = rx0 + lx, ry0 + ly
                    if any(abs(px - tx) < tw * 0.55 and abs(py - ty) < th * 0.55 for tx, ty in taken):
                        continue
                    patch_lab = crop_lab[py:py + th, px:px + tw]
                    if not self._passes_color_consistency(patch_lab, tmpl):
                        continue
                    score = float(res[ly, lx])
                    taken.append((px, py))
                    cx = x0 + px + tw * 0.5
                    cy = y0 + py + th * 0.5
                    raw.append(
                        AnimalDetection(
                            species=tmpl.species,
                            variant=tmpl.variant,
                            score=score,
                            cx=round(cx, 1),
                            cy=round(cy, 1),
                            w=tw,
                            h=th,
                            du_px=round(cx - w_img * 0.5, 1),
                            dv_px=round(cy - h_img * 0.5, 1),
                            angle_deg=tmpl.angle_deg,
                        )
                    )
                    break

        # Class-agnostic NMS across scales/variants/rotations
        raw.sort(key=lambda d: d.score, reverse=True)
        kept: list[AnimalDetection] = []
        for cand in raw:
            overlap = False
            for k in kept:
                min_dist = 0.45 * min(max(cand.w, cand.h), max(k.w, k.h))
                if math.hypot(cand.cx - k.cx, cand.cy - k.cy) < max(24.0, min_dist):
                    overlap = True
                    break
            if not overlap:
                kept.append(cand)
        return kept

    def detect_red_takeoff_circle(self, frame_bgr: np.ndarray) -> dict[str, float] | None:
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        m1 = cv2.inRange(hsv, np.array([0, 110, 80]), np.array([12, 255, 255]))
        m2 = cv2.inRange(hsv, np.array([168, 110, 80]), np.array([180, 255, 255]))
        mask = cv2.bitwise_or(m1, m2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_area = 0.0
        h_img, w_img = frame_bgr.shape[:2]
        for cnt in contours:
            area = float(cv2.contourArea(cnt))
            if area < 1200.0:  # Ignore tiny red laser dot (< 200 px^2)
                continue
            bx, by, bw, bh = cv2.boundingRect(cnt)
            # Reject edge-clipped red circles whose centroid would be biased
            if bx <= 4 or by <= 4 or (bx + bw) >= (w_img - 4) or (by + bh) >= (h_img - 4):
                continue
            perim = float(cv2.arcLength(cnt, True))
            if perim < 1e-3:
                continue
            circ = 4.0 * math.pi * area / (perim * perim)
            if circ < 0.70:
                continue
            (cx, cy), radius = cv2.minEnclosingCircle(cnt)
            if not (20.0 <= radius <= 185.0):
                continue
            if area > best_area:
                best_area = area
                best = {
                    "cx": round(float(cx), 1),
                    "cy": round(float(cy), 1),
                    "radius_px": round(float(radius), 1),
                    "du_px": round(float(cx) - w_img * 0.5, 1),
                    "dv_px": round(float(cy) - h_img * 0.5, 1),
                    "circularity": round(circ, 3),
                }
        return best

    def detect_laser_spot(self, frame_bgr: np.ndarray, max_dist_px: float = 38.0) -> dict[str, float] | None:
        """Detect bright small red laser dot tightly bounded near the calibrated laser pixel."""
        h_img, w_img = frame_bgr.shape[:2]
        # Expected pixel of vertical laser at current nominal altitude (0.025m aft of camera -> +v)
        px_per_m = CAM_FX / max(self.altitude_m, 0.3)
        exp_x = int(round(w_img * 0.5))
        exp_y = int(round(h_img * 0.5 + (CAM_X_OFFSET_M - LASER_X_OFFSET_M) * px_per_m))

        b, g, r = cv2.split(frame_bgr)
        redness = r.astype(np.int16) - np.maximum(g, b).astype(np.int16)
        spot_mask = ((r >= 175) & (redness >= 70)).astype(np.uint8) * 255

        half_win = int(math.ceil(max_dist_px)) + 8
        rx0 = max(0, exp_x - half_win)
        ry0 = max(0, exp_y - half_win)
        rx1 = min(w_img, exp_x + half_win)
        ry1 = min(h_img, exp_y + half_win)
        roi = spot_mask[ry0:ry1, rx0:rx1]
        contours, _ = cv2.findContours(roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_dist = max_dist_px
        for cnt in contours:
            area = float(cv2.contourArea(cnt))
            if 2.0 <= area <= 450.0:
                m = cv2.moments(cnt)
                if m["m00"] > 0:
                    lx = rx0 + m["m10"] / m["m00"]
                    ly = ry0 + m["m01"] / m["m00"]
                    dist = math.hypot(lx - exp_x, ly - exp_y)
                    if dist <= best_dist:
                        best_dist = dist
                        best = {
                            "cx": round(lx, 1),
                            "cy": round(ly, 1),
                            "area_px": round(area, 1),
                            "offset_from_expected_px": round(dist, 1),
                        }
        return best

    def detect_border_lines(self, frame_bgr: np.ndarray) -> dict[str, dict[str, float] | None]:
        """Detect official 1.8cm matte-black North (top) and East (right) border lines for yaw & XY zeroing."""
        h_img, w_img = frame_bgr.shape[:2]
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        bh = cv2.morphologyEx(gray, cv2.MORPH_BLACKHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15)))
        mask = ((bh >= 55) & (gray <= 65)).astype(np.uint8) * 255
        lines = cv2.HoughLinesP(mask, 1, np.pi / 360.0, threshold=80, minLineLength=150, maxLineGap=20)
        out: dict[str, dict[str, float] | None] = {"north_line": None, "east_line": None}
        if lines is None:
            return out

        def _flank_both_bright(x1: int, y1: int, x2: int, y2: int) -> bool:
            """Require BOTH sides of the 1.8cm black line independently bright (reject dark-edge seams)."""
            dx, dy = float(x2 - x1), float(y2 - y1)
            ln = math.hypot(dx, dy)
            if ln < 1e-3:
                return False
            nx, ny = -dy / ln, dx / ln
            pos_vals, neg_vals = [], []
            for t in (0.2, 0.4, 0.6, 0.8):
                mx = x1 + dx * t
                my = y1 + dy * t
                sx1, sy1 = int(round(mx + nx * 13.0)), int(round(my + ny * 13.0))
                sx2, sy2 = int(round(mx - nx * 13.0)), int(round(my - ny * 13.0))
                if 0 <= sx1 < w_img and 0 <= sy1 < h_img:
                    pos_vals.append(float(gray[sy1, sx1]))
                if 0 <= sx2 < w_img and 0 <= sy2 < h_img:
                    neg_vals.append(float(gray[sy2, sx2]))
            return (
                len(pos_vals) >= 3
                and len(neg_vals) >= 3
                and (sum(pos_vals) / len(pos_vals)) >= 80.0
                and (sum(neg_vals) / len(neg_vals)) >= 80.0
            )

        def _refine_line(x1: int, y1: int, x2: int, y2: int) -> tuple[float, float, float, float, int]:
            dx, dy = float(x2 - x1), float(y2 - y1)
            ln = max(math.hypot(dx, dy), 1e-6)
            ux, uy = dx / ln, dy / ln
            nx, ny = -uy, ux
            ys, xs = np.where(mask > 0)
            if len(xs) < 40:
                return ux, uy, float(x1), float(y1), 0
            # Restrict inliers to pixels along the actual segment span (with 20px margin) and ±5px width
            proj = (xs - x1) * ux + (ys - y1) * uy
            dist = np.abs((xs - x1) * nx + (ys - y1) * ny)
            inl = (dist <= 5.0) & (proj >= -20.0) & (proj <= ln + 20.0)
            n_inl = int(np.count_nonzero(inl))
            if n_inl < 40:
                return ux, uy, float(x1), float(y1), n_inl
            pts = np.column_stack([xs[inl], ys[inl]]).astype(np.float32)
            vx, vy, x0, y0 = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01).flatten()
            return float(vx), float(vy), float(x0), float(y0), n_inl

        # Expected border offset at 0.25m from cell center: ~75px at 1.31m; gate to plausible side!
        horiz_cands = []
        vert_cands = []
        for seg in lines[:, 0]:
            x1, y1, x2, y2 = (int(v) for v in seg)
            dx, dy = x2 - x1, y2 - y1
            length = math.hypot(dx, dy)
            if not _flank_both_bright(x1, y1, x2, y2):
                continue
            if dx < 0:
                dx, dy, x1, y1, x2, y2 = -dx, -dy, x2, y2, x1, y1
            ang_h = math.degrees(math.atan2(dy, dx))
            if abs(ang_h) <= 20.0:
                y_mid = y1 + (dy / max(dx, 1e-6)) * (w_img * 0.5 - x1)
                dv_est = y_mid - h_img * 0.5
                # North border lies on the UPPER side of the frame (dv <= +35 px)
                if 20.0 <= y_mid and dv_est <= 35.0:
                    horiz_cands.append((length, x1, y1, x2, y2))
            else:
                vx0, vy0 = (x2 - x1, y2 - y1) if y2 >= y1 else (x1 - x2, y1 - y2)
                ang_v = math.degrees(math.atan2(-vx0, vy0))
                if abs(ang_v) <= 20.0:
                    x_mid = x1 + (vx0 / max(vy0, 1e-6)) * (h_img * 0.5 - y1)
                    du_est = x_mid - w_img * 0.5
                    # East border lies on the RIGHT side of the frame (du >= -35 px)
                    if du_est >= -35.0 and x_mid <= w_img - 12.0:
                        vert_cands.append((length, x1, y1, x2, y2))

        if horiz_cands:
            length, x1, y1, x2, y2 = max(horiz_cands, key=lambda c: c[0])
            vx, vy, x0, y0, n_inl = _refine_line(x1, y1, x2, y2)
            if vx < 0:
                vx, vy = -vx, -vy
            tilt_deg = math.degrees(math.atan2(vy, vx))
            if n_inl >= 80 and abs(tilt_deg) <= 20.0 and abs(vx) > 1e-3:
                y_center = y0 + (vy / vx) * (w_img * 0.5 - x0)
                out["north_line"] = {
                    "len": round(length, 1),
                    "tilt_deg": round(tilt_deg, 2),
                    "dv_px": round(y_center - h_img * 0.5, 1),
                }

        if vert_cands:
            length, x1, y1, x2, y2 = max(vert_cands, key=lambda c: c[0])
            vx, vy, x0, y0, n_inl = _refine_line(x1, y1, x2, y2)
            if vy < 0:
                vx, vy = -vx, -vy
            tilt_deg = math.degrees(math.atan2(-vx, vy))
            if n_inl >= 80 and abs(tilt_deg) <= 20.0 and abs(vy) > 1e-3:
                x_center = x0 + (vx / vy) * (h_img * 0.5 - y0)
                out["east_line"] = {
                    "len": round(length, 1),
                    "tilt_deg": round(tilt_deg, 2),
                    "du_px": round(x_center - w_img * 0.5, 1),
                }

        return out

    def process_frame(self, frame_bgr: np.ndarray, roi_margin_frac: float | None = None) -> VisionFrameResult:
        rect = self.rectify(frame_bgr)
        # Keep border, red-circle, and laser detection resilient even if YOLO inference transiently times out
        try:
            animals = self.detect_animals(rect, roi_margin_frac=roi_margin_frac)
        except Exception:
            animals = []
        red_circle = self.detect_red_takeoff_circle(rect)
        laser_spot = self.detect_laser_spot(rect)
        borders = self.detect_border_lines(rect)
        return VisionFrameResult(animals=animals, red_circle=red_circle, laser_spot=laser_spot, borders=borders)

    def annotate(self, frame_bgr: np.ndarray, result: VisionFrameResult) -> np.ndarray:
        vis = frame_bgr.copy()
        h, w = vis.shape[:2]
        cv2.drawMarker(vis, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 18, 1)
        for d in result.animals:
            col = SPECIES_BGR.get(d.species, (0, 255, 255))
            x0, y0 = int(d.cx - d.w * 0.5), int(d.cy - d.h * 0.5)
            x1, y1 = int(d.cx + d.w * 0.5), int(d.cy + d.h * 0.5)
            cv2.rectangle(vis, (x0, y0), (x1, y1), col, 2)
            cv2.putText(
                vis,
                f"{d.species} {d.score:.2f}",
                (x0, max(16, y0 - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                col,
                2,
            )
        if result.red_circle is not None:
            rc = result.red_circle
            cv2.circle(vis, (int(rc["cx"]), int(rc["cy"])), int(rc["radius_px"]), (0, 255, 0), 2)
            cv2.putText(
                vis,
                "A9B1 RED ZONE",
                (max(4, int(rc["cx"]) - 50), max(18, int(rc["cy"]) - 10)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 255, 0),
                2,
            )
        if result.laser_spot is not None:
            ls = result.laser_spot
            cv2.circle(vis, (int(ls["cx"]), int(ls["cy"])), 8, (0, 0, 255), 2)
            cv2.putText(
                vis,
                "LASER",
                (int(ls["cx"]) + 10, int(ls["cy"]) + 4),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (0, 0, 255),
                1,
            )
        if result.borders:
            nl = result.borders.get("north_line")
            if nl is not None:
                yc = h * 0.5 + float(nl["dv_px"])
                ang = math.radians(float(nl["tilt_deg"]))
                dy = math.tan(ang) * (w * 0.5)
                cv2.line(vis, (0, int(yc - dy)), (w, int(yc + dy)), (255, 255, 0), 2)
                cv2.putText(vis, f"N-LINE {nl['tilt_deg']:+.1f}deg", (8, max(20, int(yc - 8))),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 0), 1)
            el = result.borders.get("east_line")
            if el is not None:
                xc = w * 0.5 + float(el["du_px"])
                ang = math.radians(float(el["tilt_deg"]))
                dx = -math.tan(ang) * (h * 0.5)
                cv2.line(vis, (int(xc - dx), 0), (int(xc + dx), h), (255, 200, 0), 2)
                cv2.putText(vis, f"E-LINE {el['tilt_deg']:+.1f}deg", (max(8, int(xc - 115)), 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 200, 0), 1)
        return vis


def _apply_realistic_camera_degradation(
    frame_bgr: np.ndarray,
    rng: np.random.Generator,
    noise_std_norm: float = 0.015,
    brightness_scale: float = 0.90,
) -> np.ndarray:
    """Apply realistic GC2093 noise, mild brightness shift, and slight radial distortion."""
    h, w = frame_bgr.shape[:2]
    cam_mtx = np.array([[CAM_FX, 0.0, w * 0.5], [0.0, CAM_FY, h * 0.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    dist = np.array([-0.04, 0.01, 0.0, 0.0, 0.0], dtype=np.float64)
    distorted = cv2.undistort(frame_bgr, cam_mtx, dist)
    noisy = distorted.astype(np.float32) * brightness_scale
    noisy += rng.normal(0.0, noise_std_norm * 255.0, size=noisy.shape).astype(np.float32)
    return np.clip(noisy, 0, 255).astype(np.uint8)


def run_selftest_on_map(
    map_png: Path,
    scenario_json: Path,
    art_dir: Path,
    out_dir: Path,
    args_threshold: float = 0.78,
    stress_noise: bool = False,
) -> None:
    """Crop simulated 640x480 camera frames at 1.20m above each animal, empty cells & A9B1."""
    img = cv2.imread(str(map_png))
    if img is None:
        raise FileNotFoundError(f"Could not read map texture: {map_png}")
    meta = json.loads(scenario_json.read_text(encoding="utf-8"))
    detector = K230VisionDetector(
        art_dir=art_dir,
        altitude_m=1.16,
        angles_deg=(0,),
        scales=(0.96, 1.03),
        score_threshold=args_threshold,
        roi_margin_frac=0.16,
    )
    out_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(42)

    map_px_per_m = 400.0
    cam_px_per_m = CAM_FX / 1.16
    half_w_map = int(round((CAM_WIDTH * 0.5 / cam_px_per_m) * map_px_per_m))
    half_h_map = int(round((CAM_HEIGHT * 0.5 / cam_px_per_m) * map_px_per_m))

    def crop_camera_view(x_enu: float, y_enu: float) -> np.ndarray:
        u = int(round((x_enu - (-4.5)) * map_px_per_m))
        v = int(round((3.5 - y_enu) * map_px_per_m))
        padded = cv2.copyMakeBorder(
            img, half_h_map, half_h_map, half_w_map, half_w_map, cv2.BORDER_CONSTANT, value=(210, 210, 210)
        )
        pu, pv = u + half_w_map, v + half_h_map
        roi = padded[pv - half_h_map:pv + half_h_map, pu - half_w_map:pu + half_w_map]
        frame = cv2.resize(roi, (CAM_WIDTH, CAM_HEIGHT), interpolation=cv2.INTER_AREA)
        if stress_noise:
            frame = _apply_realistic_camera_degradation(frame, rng)
        return frame

    # Test A9B1 red takeoff circle
    a9b1_frame = crop_camera_view(0.0, 0.0)
    a9b1_res = detector.process_frame(a9b1_frame)
    print(f"[SELFTEST A9B1] red_circle={a9b1_res.red_circle}")
    cv2.imwrite(str(out_dir / "selftest_A9B1.jpg"), detector.annotate(a9b1_frame, a9b1_res))

    by_cell: dict[str, list[dict[str, Any]]] = {}
    for rec in meta["animals"]:
        by_cell.setdefault(rec["cell"], []).append(rec)

    hits = 0
    false_pos = 0
    total_expected = len(meta["animals"])
    latencies_ms: list[float] = []

    cell_half_px = 0.27 * cam_px_per_m  # 50cm cell half-width (~82px) + 2cm margin
    for cell, recs in sorted(by_cell.items()):
        avg_x = sum(r["center_enu_m"][0] for r in recs) / len(recs)
        avg_y = sum(r["center_enu_m"][1] for r in recs) / len(recs)
        frame = crop_camera_view(avg_x, avg_y)
        t0 = time.perf_counter()
        res = detector.process_frame(frame)
        latencies_ms.append((time.perf_counter() - t0) * 1000.0)
        cell_dets = [d for d in res.animals if abs(d.du_px) <= cell_half_px and abs(d.dv_px) <= cell_half_px]
        expected_sp = sorted(r["species"] for r in recs)
        found_sp = sorted(d.species for d in cell_dets)
        matched = sum(1 for sp in set(expected_sp) for _ in range(min(expected_sp.count(sp), found_sp.count(sp))))
        hits += matched
        false_pos += max(0, len(found_sp) - matched)
        print(f"[SELFTEST {cell}] expected={expected_sp} detected={[(d.species, round(d.score, 2)) for d in cell_dets]}")
        cv2.imwrite(str(out_dir / f"selftest_{cell}.jpg"), detector.annotate(frame, res))

    # Also test 12 empty cells (bushes/rivers/forest) for false positives
    empty_fp = 0
    for col in range(0, 9, 2):
        for row in (0, 3, 6):
            cell_name = f"A{col + 1}B{row + 1}"
            if cell_name in by_cell or cell_name == "A9B1":
                continue
            frame = crop_camera_view((col - 8) * 0.5, row * 0.5)
            t0 = time.perf_counter()
            res = detector.process_frame(frame)
            latencies_ms.append((time.perf_counter() - t0) * 1000.0)
            cell_dets = [d for d in res.animals if abs(d.du_px) <= cell_half_px and abs(d.dv_px) <= cell_half_px]
            if cell_dets:
                empty_fp += len(cell_dets)
                print(f"[SELFTEST EMPTY FP {cell_name}] {[(d.species, round(d.score, 2)) for d in cell_dets]}")

    avg_ms = sum(latencies_ms) / max(len(latencies_ms), 1)
    print(
        f"[SELFTEST SUMMARY] stress_noise={stress_noise} Matched {hits}/{total_expected} animals, "
        f"cell_FP={false_pos}, empty_cell_FP={empty_fp}, avg_latency={avg_ms:.1f}ms/frame"
    )


def run_ros2_node(args: argparse.Namespace) -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from cv_bridge import CvBridge

    rclpy.init()
    bridge = CvBridge()
    angles = tuple(int(a) for a in args.angles)
    scales = tuple(float(s) for s in args.scales)
    detector = K230VisionDetector(
        art_dir=args.art_dir,
        altitude_m=args.alt,
        angles_deg=angles,
        scales=scales,
        score_threshold=args.threshold,
        roi_margin_frac=args.roi_margin,
        undistort=args.undistort,
        yolo_model=args.yolo_model,
        yolo_conf=args.yolo_conf,
        yolo_python=args.yolo_python,
    )
    out_dir: Path | None = args.save_dir
    if out_dir:
        out_dir.mkdir(parents=True, exist_ok=True)

    min_period_s = 1.0 / max(float(args.max_hz), 0.5)

    class K230VisionNode(Node):
        def __init__(self) -> None:
            super().__init__("k230_vision_detector")
            qos_img = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.sub = self.create_subscription(Image, args.image_topic, self._on_image, qos_img)
            self.pub_det = self.create_publisher(String, "/nuedc/vision/detections", 5)
            self.pub_img = self.create_publisher(Image, "/nuedc/k230/annotated", 1)
            self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp_target = ("127.0.0.1", int(args.udp_port))
            self.frame_idx = 0
            self.processed_idx = 0
            self.saved_count = 0
            self.last_proc_ts = -1e9
            self.last_save_ts = -1e9
            self.get_logger().info(
                f"K230 vision subscribed to {args.image_topic} (angles={angles}, scales={scales}, "
                f"roi_margin={args.roi_margin}, max_hz={args.max_hz}), UDP -> 127.0.0.1:{args.udp_port}"
            )

        def _on_image(self, msg: Image) -> None:
            self.frame_idx += 1
            now = time.monotonic()
            if (now - self.last_proc_ts) < min_period_s:
                return
            self.last_proc_ts = now
            self.processed_idx += 1

            frame_bgr = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            res = detector.process_frame(frame_bgr)
            payload = {
                "ts": now,
                "frame": self.frame_idx,
                "animals": [asdict(a) for a in res.animals],
                "red_circle": res.red_circle,
                "laser_spot": res.laser_spot,
                "borders": res.borders,
            }
            raw_json = json.dumps(payload, ensure_ascii=False)
            s = String()
            s.data = raw_json
            self.pub_det.publish(s)
            try:
                self.udp_sock.sendto(raw_json.encode("utf-8"), self.udp_target)
            except OSError:
                pass

            if self.pub_img.get_subscription_count() > 0 or (
                out_dir and (res.animals or res.red_circle) and self.saved_count < 40 and (now - self.last_save_ts) >= 2.0
            ):
                vis = detector.annotate(frame_bgr, res)
                if self.pub_img.get_subscription_count() > 0:
                    out_msg = bridge.cv2_to_imgmsg(vis, encoding="bgr8")
                    out_msg.header = msg.header
                    self.pub_img.publish(out_msg)
                if out_dir and res.animals and self.saved_count < 40 and (now - self.last_save_ts) >= 2.0:
                    self.saved_count += 1
                    self.last_save_ts = now
                    sp_tag = "_".join(sorted({a.species for a in res.animals}))
                    cv2.imwrite(str(out_dir / f"live_{self.saved_count:02d}_{sp_tag}.jpg"), vis)

    node = K230VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        detector.close()
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Real K230 Downward Camera Vision Detector")
    parser.add_argument("--art-dir", type=Path, default=Path("sim/scripts/map_art"))
    parser.add_argument("--alt", type=float, default=1.31, help="Camera height above map mat (m) = climb + rest_z - cam_z")
    parser.add_argument("--threshold", type=float, default=0.75, help="Template match score threshold")
    parser.add_argument("--angles", type=int, nargs="+", default=[0], help="Template rotation angles (deg)")
    parser.add_argument("--scales", type=float, nargs="+", default=[0.93, 1.01], help="Template scale factors")
    parser.add_argument("--roi-margin", type=float, default=0.16, help="Border margin fraction skipped in animal search")
    parser.add_argument("--max-hz", type=float, default=5.0, help="Max live vision processing rate (Hz)")
    parser.add_argument("--undistort", action="store_true", help="Rectify GC2093 Brown radial lens distortion before detection")
    parser.add_argument("--yolo-model", type=Path, default=None, help="Path to trained YOLO26n .pt/.onnx weights")
    parser.add_argument("--yolo-conf", type=float, default=0.50, help="YOLO26n confidence threshold")
    parser.add_argument("--yolo-python", type=Path, default=Path("/home/zzm/.venvs/yolo26/bin/python"), help="Python executable for YOLO26n GPU worker")
    parser.add_argument("--selftest-map", action="store_true", help="Run offline pixel self-test on map_2025_h.png")
    parser.add_argument("--stress-noise", action="store_true", help="Add realistic GC2093 noise + distortion in self-test")
    parser.add_argument("--check-image", type=Path, default=None, help="Run detector on a single image file and print results")
    parser.add_argument("--map-png", type=Path, default=Path("sim/models/nuedc_2025_h_map/materials/textures/map_2025_h.png"))
    parser.add_argument("--scenario", type=Path, default=Path("sim/config/default_scenario.json"))
    parser.add_argument("--ros2", action="store_true", help="Run live ROS 2 node subscribing to /nuedc/k230/image")
    parser.add_argument("--image-topic", default="/nuedc/k230/image")
    parser.add_argument("--udp-port", type=int, default=15555, help="UDP port for streaming JSON detections")
    parser.add_argument("--save-dir", type=Path, default=Path("nuedc_2025_h_ctrl/vision_snapshots"))
    args = parser.parse_args()

    if args.check_image is not None:
        img = cv2.imread(str(args.check_image))
        if img is None:
            raise FileNotFoundError(f"Could not read image: {args.check_image}")
        det = K230VisionDetector(
            art_dir=args.art_dir,
            altitude_m=args.alt,
            angles_deg=args.angles,
            scales=args.scales,
            score_threshold=args.threshold,
            roi_margin_frac=args.roi_margin,
            undistort=args.undistort,
            yolo_model=args.yolo_model,
            yolo_conf=args.yolo_conf,
            yolo_python=args.yolo_python,
        )
        try:
            t0 = time.perf_counter()
            res = det.process_frame(img)
            dt_ms = (time.perf_counter() - t0) * 1000.0
            print(json.dumps({
                "latency_ms": round(dt_ms, 1),
                "animals": [asdict(a) for a in res.animals],
                "red_circle": res.red_circle,
                "laser_spot": res.laser_spot,
                "borders": res.borders,
            }, indent=2))
        finally:
            det.close()
    elif args.selftest_map:
        run_selftest_on_map(
            args.map_png, args.scenario, args.art_dir, args.save_dir, args.threshold, stress_noise=args.stress_noise
        )
    elif args.ros2:
        run_ros2_node(args)
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
