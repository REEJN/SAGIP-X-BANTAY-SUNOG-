"""
BANTAY-SUNOG Synthetic Grainy-Webcam Fire Dataset Generator

Generates realistic synthetic indoor fire-detection datasets tailored to
low-cost, grainy USB webcams (640x360 MJPG, CMOS luminance/chroma grain,
rolling/row banding, ISP oversharpening, low-light gain, and lens softness)
for training the TFLite SSD MobileNet V2 ``fire_detect.tflite`` detector.

Exports in multiple ready-to-train formats:
- Pascal VOC XML (``annotations/pascal_voc/{split}/*.xml``)
- COCO JSON (``annotations/coco_{split}.json``)
- YOLO TXT + ``data.yaml`` (``annotations/yolo/{split}/*.txt``)
- INT8 Calibration Samples (``representative_calibration/``) for TFLite quantization
- ``labels.txt`` matching ``bantay_sunog/models/labels.txt``
- ``preview_grid.jpg`` visual sanity-check montage with bounding boxes
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from bantay_sunog import config


# =============================================================================
# Configuration & Data Models
# =============================================================================

@dataclass
class WebcamNoiseProfile:
    """Parameters modeling a grainy USB webcam's optical and sensor artifacts."""

    name: str = "grainy_usb_webcam"
    luma_noise_std: Tuple[float, float] = (5.0, 14.0)
    chroma_noise_std: Tuple[float, float] = (3.0, 9.0)
    shot_noise_scale: Tuple[float, float] = (0.3, 1.0)
    row_banding_std: Tuple[float, float] = (0.8, 3.0)
    jpeg_quality: Tuple[int, int] = (38, 76)
    sharpen_amount: Tuple[float, float] = (0.15, 0.75)
    blur_sigma: Tuple[float, float] = (0.0, 1.0)
    motion_blur_prob: float = 0.25
    motion_kernel_range: Tuple[int, int] = (3, 7)
    gamma_range: Tuple[float, float] = (0.78, 1.32)
    vignette_strength: Tuple[float, float] = (0.28, 0.58)
    wb_shift_range: Tuple[float, float] = (-12.0, 12.0)
    chroma_subsample_prob: float = 0.65
    # 0.6x optical lens & gray-color webcam characteristics
    barrel_k1: Tuple[float, float] = (0.14, 0.34)
    bg_saturation_scale: Tuple[float, float] = (0.20, 0.58)
    shadow_lift: Tuple[float, float] = (4.0, 16.0)
    contrast_range: Tuple[float, float] = (0.82, 1.24)
    frame_sat_jitter: Tuple[float, float] = (0.55, 1.35)

    @classmethod
    def for_grain_level(cls, level: str, camera_profile: str = "gray_06x") -> "WebcamNoiseProfile":
        """Create a preset profile for 'low', 'medium', 'high', or 'mixed' grain."""
        level = level.lower().strip()
        cam = camera_profile.lower().strip()
        if cam == "standard":
            optics = dict(
                vignette_strength=(0.05, 0.28),
                barrel_k1=(0.0, 0.0),
                bg_saturation_scale=(0.75, 1.05),
                shadow_lift=(0.0, 4.0),
                contrast_range=(0.95, 1.08),
                frame_sat_jitter=(0.90, 1.10),
            )
        elif cam == "gray_06x":
            optics = dict(
                vignette_strength=(0.35, 0.65),
                barrel_k1=(0.15, 0.36),
                bg_saturation_scale=(0.18, 0.55),
                shadow_lift=(4.0, 18.0),
                contrast_range=(0.82, 1.28),
                frame_sat_jitter=(0.55, 1.40),
            )
        else:
            raise ValueError(f"Unsupported camera_profile: {camera_profile!r}")

        if level == "low":
            return cls(
                name=f"low_grain_{cam}",
                luma_noise_std=(2.0, 5.5),
                chroma_noise_std=(1.0, 3.5),
                shot_noise_scale=(0.15, 0.45),
                row_banding_std=(0.2, 1.0),
                jpeg_quality=(65, 88),
                sharpen_amount=(0.05, 0.35),
                blur_sigma=(0.0, 0.6),
                motion_blur_prob=0.12,
                **optics,
            )
        if level == "medium":
            return cls(
                name=f"medium_grain_{cam}",
                luma_noise_std=(5.0, 11.0),
                chroma_noise_std=(2.5, 7.0),
                shot_noise_scale=(0.35, 0.85),
                row_banding_std=(0.6, 2.2),
                jpeg_quality=(48, 76),
                sharpen_amount=(0.2, 0.6),
                blur_sigma=(0.0, 0.9),
                motion_blur_prob=0.22,
                **optics,
            )
        if level == "high":
            return cls(
                name=f"high_grain_{cam}",
                luma_noise_std=(10.0, 22.0),
                chroma_noise_std=(5.5, 13.0),
                shot_noise_scale=(0.65, 1.4),
                row_banding_std=(1.5, 4.5),
                jpeg_quality=(32, 62),
                sharpen_amount=(0.35, 0.95),
                blur_sigma=(0.2, 1.25),
                motion_blur_prob=0.35,
                **optics,
            )
        if level == "mixed":
            return cls(
                name=f"mixed_grain_{cam}",
                luma_noise_std=(3.5, 18.0),
                chroma_noise_std=(2.0, 11.0),
                shot_noise_scale=(0.25, 1.2),
                row_banding_std=(0.4, 3.5),
                jpeg_quality=(35, 82),
                sharpen_amount=(0.15, 0.85),
                blur_sigma=(0.0, 1.15),
                motion_blur_prob=0.25,
                **optics,
            )
        raise ValueError(f"Unsupported grain level: {level!r}")


@dataclass
class FlameInstance:
    """Ground-truth bounding box and metadata for a synthesized flame."""

    xmin: int
    ymin: int
    xmax: int
    ymax: int
    style: str
    class_name: str = "fire"

    @property
    def width(self) -> int:
        return max(0, self.xmax - self.xmin)

    @property
    def height(self) -> int:
        return max(0, self.ymax - self.ymin)


@dataclass
class DatasetConfig:
    """Configuration for synthetic fire-detection dataset generation."""

    output_dir: str = os.path.join(
        os.path.dirname(os.path.dirname(__file__)), "datasets", "fire_synthetic"
    )
    width: int = config.CAMERA_WIDTH
    height: int = config.CAMERA_HEIGHT
    model_input_width: int = config.MODEL_INPUT_WIDTH
    model_input_height: int = config.MODEL_INPUT_HEIGHT
    num_train: int = 420
    num_val: int = 90
    num_test: int = 90
    num_calibration: int = 100
    negative_ratio: float = 0.25
    max_flames_per_image: int = 3
    grain_level: str = "mixed"
    camera_profile: str = "gray_06x"
    seed: int = 42
    bg_dir: Optional[str] = None
    real_bg_prob: float = 0.45
    calibrate_from: Optional[str] = None
    save_preview_grid: bool = True
    labels: List[str] = field(default_factory=lambda: ["fire"])


# =============================================================================
# Webcam Profile Estimation
# =============================================================================

def estimate_webcam_profile(image_path: str) -> WebcamNoiseProfile:
    """
    Estimate grain and exposure characteristics from a real webcam frame.

    Measures high-frequency residual noise across smooth patches and derives
    a calibrated ``WebcamNoiseProfile`` suitable for matching that webcam.
    """
    img = cv2.imread(image_path, cv2.IMREAD_COLOR)
    if img is None:
        raise FileNotFoundError(f"Could not read reference webcam image: {image_path}")

    img_f = img.astype(np.float32)
    ycrcb = cv2.cvtColor(img, cv2.COLOR_BGR2YCrCb).astype(np.float32)

    # Identify the smoothest 30% of image blocks using local Sobel gradient energy
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
    grad_mag = cv2.GaussianBlur(np.hypot(gx, gy), (15, 15), 4.0)
    smooth_thresh = float(np.percentile(grad_mag, 35))
    smooth_mask = grad_mag <= max(smooth_thresh, 1.0)

    # High-pass residual isolates sensor grain + compression blocks
    y_blur = cv2.GaussianBlur(ycrcb[:, :, 0], (5, 5), 1.1)
    y_resid = ycrcb[:, :, 0] - y_blur
    luma_std = float(np.std(y_resid[smooth_mask])) if np.any(smooth_mask) else float(np.std(y_resid))

    cr_resid = ycrcb[:, :, 1] - cv2.GaussianBlur(ycrcb[:, :, 1], (5, 5), 1.1)
    cb_resid = ycrcb[:, :, 2] - cv2.GaussianBlur(ycrcb[:, :, 2], (5, 5), 1.1)
    chroma_std = 0.5 * (
        float(np.std(cr_resid[smooth_mask])) + float(np.std(cb_resid[smooth_mask]))
    )

    # Clamp into realistic ranges and build widened augmentation bounds around it
    luma_est = max(2.5, min(20.0, luma_std * 1.15))
    chroma_est = max(1.5, min(12.0, chroma_std * 1.4))

    # Row-wise mean deviation estimates horizontal CMOS banding
    row_means = np.mean(y_resid, axis=1)
    row_band = max(0.4, min(4.0, float(np.std(row_means)) * 1.5))

    # Estimate brightness bias relative to mid-gray
    mean_b, mean_g, mean_r = [float(np.mean(img_f[:, :, c])) for c in range(3)]
    mean_luma = (mean_b + mean_g + mean_r) / 3.0
    wb_b = max(-15.0, min(15.0, mean_b - mean_luma))
    wb_r = max(-15.0, min(15.0, mean_r - mean_luma))
    wb_span = max(8.0, abs(wb_b) + 6.0, abs(wb_r) + 6.0)

    return WebcamNoiseProfile(
        name=f"calibrated_{Path(image_path).stem}",
        luma_noise_std=(round(max(2.5, luma_est * 0.85), 2), round(max(12.0, luma_est * 2.5), 2)),
        chroma_noise_std=(round(max(2.0, chroma_est * 0.85), 2), round(max(7.5, chroma_est * 2.4), 2)),
        shot_noise_scale=(0.35, 1.15),
        row_banding_std=(round(row_band * 0.5, 2), round(max(2.5, row_band * 1.8), 2)),
        jpeg_quality=(36, 76),
        sharpen_amount=(0.2, 0.78),
        blur_sigma=(0.0, 1.05),
        motion_blur_prob=0.25,
        gamma_range=(0.74, 1.32),
        vignette_strength=(0.35, 0.64),
        wb_shift_range=(-round(wb_span, 1), round(wb_span, 1)),
        barrel_k1=(0.15, 0.36),
        bg_saturation_scale=(0.18, 0.55),
        shadow_lift=(4.0, 18.0),
        contrast_range=(0.82, 1.28),
        frame_sat_jitter=(0.55, 1.40),
    )


# =============================================================================
# Fast Procedural Noise Helpers
# =============================================================================

def _fbm_noise(
    height: int,
    width: int,
    rng: np.random.Generator,
    octaves: Sequence[int] = (4, 8, 16, 32),
    weights: Sequence[float] = (0.48, 0.28, 0.16, 0.08),
) -> np.ndarray:
    """Generate smooth multi-octave 2D value noise normalized to [0.0, 1.0]."""
    acc = np.zeros((height, width), dtype=np.float32)
    total_w = 0.0
    for grid_sz, w in zip(octaves, weights):
        gh = max(2, min(height, grid_sz))
        gw = max(2, min(width, grid_sz))
        grid = rng.random((gh, gw), dtype=np.float32)
        up = cv2.resize(grid, (width, height), interpolation=cv2.INTER_CUBIC)
        acc += up * w
        total_w += w
    if total_w > 0:
        acc /= total_w
    acc_min = float(acc.min())
    acc_max = float(acc.max())
    if acc_max > acc_min + 1e-6:
        acc = (acc - acc_min) / (acc_max - acc_min)
    return np.clip(acc, 0.0, 1.0)


# =============================================================================
# Procedural Indoor Backgrounds & Hard Negatives
# =============================================================================

def _sample_indoor_bgr(
    rng: np.random.Generator,
    low: int,
    high: int,
    chroma_jitter: int = 18,
) -> np.ndarray:
    """Sample a natural neutral/warm/cool indoor surface color (avoids neon hues)."""
    base = int(rng.integers(low, high))
    tint = rng.integers(-chroma_jitter, chroma_jitter + 1, size=3)
    # Slight warm interior bias occasionally
    if rng.random() < 0.5:
        tint[2] += int(rng.integers(0, 10))
        tint[1] += int(rng.integers(0, 6))
    return np.clip(base + tint, 15, 240).astype(np.float32)


def _draw_wood_paneling(canvas: np.ndarray, x0: int, y0: int, x1: int, y1: int, rng: np.random.Generator) -> None:
    """Fill region with subtle vertical wood-grain paneling common in indoor rooms."""
    h, w = y1 - y0, x1 - x0
    if h <= 0 or w <= 0:
        return
    base_val = int(rng.integers(120, 185))
    base_bgr = np.array([
        base_val - rng.integers(5, 22),
        base_val - rng.integers(0, 10),
        base_val + rng.integers(2, 16),
    ], dtype=np.float32)
    streak = _fbm_noise(max(4, h // 4), w, rng, octaves=(4, 12, 36), weights=(0.5, 0.3, 0.2))
    streak = cv2.resize(streak, (w, h), interpolation=cv2.INTER_LINEAR)
    panel = np.empty((h, w, 3), dtype=np.float32)
    panel[:] = base_bgr
    panel += (streak[:, :, None] - 0.5) * 24.0

    # Vertical plank seams
    seam_step = int(rng.integers(55, 130))
    for sx in range(int(rng.integers(10, seam_step)), w, seam_step):
        panel[:, max(0, sx - 1):min(w, sx + 1)] *= 0.80
    canvas[y0:y1, x0:x1] = np.clip(panel, 0, 255).astype(np.uint8)


def _draw_curtain(canvas: np.ndarray, x0: int, y0: int, x1: int, y1: int, rng: np.random.Generator) -> None:
    """Draw pleated indoor curtain with optional subtle floral/striped texture."""
    h, w = y1 - y0, x1 - x0
    if h <= 0 or w <= 0:
        return
    xs = np.linspace(0, rng.uniform(4.0, 10.0) * math.pi, w, dtype=np.float32)
    folds = 0.5 + 0.5 * np.sin(xs + rng.uniform(0, 2 * math.pi))
    folds = 0.72 + 0.28 * folds[None, :, None]
    base_color = _sample_indoor_bgr(rng, 155, 220, chroma_jitter=16)
    curtain = np.broadcast_to(base_color, (h, w, 3)).copy() * folds

    # Optional muted spots/floral accents (never bright red/orange)
    if rng.random() < 0.65:
        spot_col = tuple(int(c) for c in [
            rng.integers(90, 160),
            rng.integers(70, 135),
            rng.integers(90, 155),
        ])
        for _ in range(int(rng.integers(6, 18))):
            cx = int(rng.integers(8, max(9, w - 8)))
            cy = int(rng.integers(8, max(9, h - 8)))
            rad = int(rng.integers(5, 16))
            cv2.circle(curtain, (cx, cy), rad, spot_col, -1, lineType=cv2.LINE_AA)
        curtain = cv2.GaussianBlur(curtain, (5, 5), 1.2)

    canvas[y0:y1, x0:x1] = np.clip(curtain, 0, 255).astype(np.uint8)


def _draw_hard_negative_distractor(
    canvas: np.ndarray,
    rng: np.random.Generator,
    avoid_boxes: Optional[Sequence[Tuple[int, int, int, int]]] = None,
) -> None:
    """
    Draw non-fire warm/bright indoor distractors that often trigger HSV false alarms:
    - orange/red cloth or towel
    - orange plastic pipe / cone / bucket
    - warm ceiling bulb / lamp glare (smooth radial bloom without flame tongues)
    - cardboard box / warm wooden cabinet
    """
    h, w = canvas.shape[:2]
    kind = str(rng.choice([
        "cloth", "pipe", "bulb_glare", "bucket_or_box", "lamp_shade",
        "blown_ceiling_glare", "warm_curtain_sunlight", "skin_or_arm_patch",
    ]))

    for _ in range(6):
        cx = int(rng.integers(int(w * 0.08), int(w * 0.92)))
        cy = int(rng.integers(int(h * 0.12), int(h * 0.90)))
        if avoid_boxes is None:
            break
        too_close = any(
            (bx0 - 30 <= cx <= bx1 + 30) and (by0 - 30 <= cy <= by1 + 30)
            for (bx0, by0, bx1, by1) in avoid_boxes
        )
        if not too_close:
            break

    if kind == "cloth":
        dw = int(rng.integers(24, 70))
        dh = int(rng.integers(40, 120))
        pts = np.array([
            [cx - dw // 2, cy - dh // 2],
            [cx + dw // 2, cy - dh // 2 + int(rng.integers(-8, 9))],
            [cx + dw // 2 + int(rng.integers(-10, 12)), cy + dh // 2],
            [cx - dw // 2 + int(rng.integers(-12, 10)), cy + dh // 2],
        ], dtype=np.int32)
        # Orange/red cloth BGR
        col = (
            int(rng.integers(20, 65)),
            int(rng.integers(60, 130)),
            int(rng.integers(155, 225)),
        )
        cv2.fillPoly(canvas, [pts], col, lineType=cv2.LINE_AA)
        # Fabric shadow crease
        cv2.line(canvas, (cx, cy - dh // 3), (cx + 4, cy + dh // 3), (col[0] // 2, col[1] // 2, col[2] // 2), 3)

    elif kind == "pipe":
        length = int(rng.integers(60, 160))
        thickness = int(rng.integers(8, 20))
        angle = float(rng.uniform(-0.25, 0.25))
        dx = int(math.cos(angle) * length * 0.5)
        dy = int(math.sin(angle) * length * 0.5)
        col = (
            int(rng.integers(25, 70)),
            int(rng.integers(95, 145)),
            int(rng.integers(180, 235)),
        )
        cv2.line(canvas, (cx - dx, cy - dy), (cx + dx, cy + dy), col, thickness, lineType=cv2.LINE_AA)

    elif kind == "bulb_glare":
        cy_top = int(rng.integers(15, max(20, int(h * 0.38))))
        rad = int(rng.integers(14, 38))
        y_grid, x_grid = np.ogrid[:h, :w]
        dist = np.hypot(x_grid - cx, y_grid - cy_top).astype(np.float32)
        halo = np.exp(-(dist ** 2) / (2.0 * (rad * 0.9) ** 2))
        core = np.exp(-(dist ** 2) / (2.0 * (rad * 0.24) ** 2))
        glow = np.zeros_like(canvas, dtype=np.float32)
        # Warm tungsten or cool LED white-yellow glare
        if rng.random() < 0.6:
            tint = np.array([155.0, 210.0, 250.0], dtype=np.float32)
        else:
            tint = np.array([235.0, 240.0, 248.0], dtype=np.float32)
        glow += halo[:, :, None] * tint * 0.55 + core[:, :, None] * 240.0
        canvas[:] = np.clip(canvas.astype(np.float32) + glow, 0, 255).astype(np.uint8)

    elif kind == "bucket_or_box":
        bw = int(rng.integers(40, 110))
        bh = int(rng.integers(35, 95))
        x0 = max(0, cx - bw // 2)
        y0 = max(0, cy - bh // 2)
        x1 = min(w, x0 + bw)
        y1 = min(h, y0 + bh)
        if rng.random() < 0.5:
            # Cardboard brown
            col = (int(rng.integers(75, 115)), int(rng.integers(110, 155)), int(rng.integers(145, 195)))
        else:
            # Red/orange plastic bin
            col = (int(rng.integers(25, 65)), int(rng.integers(50, 120)), int(rng.integers(165, 225)))
        cv2.rectangle(canvas, (x0, y0), (x1, y1), col, -1)
        cv2.rectangle(canvas, (x0, y0), (x1, y1), (col[0] // 2, col[1] // 2, col[2] // 2), 2)

    elif kind == "blown_ceiling_glare":
        # Wide blown-out white ceiling light / bright window patch (like indoor wide-angle auto-exposure)
        cx_g = int(rng.integers(int(w * 0.20), int(w * 0.85)))
        cy_g = int(rng.integers(8, max(20, int(h * 0.28))))
        rx = int(rng.integers(40, 120))
        ry = int(rng.integers(24, 65))
        y_grid, x_grid = np.ogrid[:h, :w]
        d2 = ((x_grid - cx_g) / max(1.0, rx)) ** 2 + ((y_grid - cy_g) / max(1.0, ry)) ** 2
        glare = np.exp(-d2 * 1.4)[:, :, None] * np.array([210.0, 222.0, 232.0], dtype=np.float32)
        canvas[:] = np.clip(canvas.astype(np.float32) + glare, 0, 255).astype(np.uint8)

    elif kind == "warm_curtain_sunlight":
        # Sunlit warm-yellow / tan curtain near top corner (classic HSV false-positive trap)
        on_right = bool(rng.random() < 0.6)
        x0 = int(w * rng.uniform(0.72, 0.88)) if on_right else 0
        x1 = w if on_right else int(w * rng.uniform(0.12, 0.28))
        y1 = int(h * rng.uniform(0.28, 0.55))
        cw = max(8, x1 - x0)
        xs = np.linspace(0, rng.uniform(3.0, 7.0) * math.pi, cw, dtype=np.float32)
        folds = 0.72 + 0.28 * (0.5 + 0.5 * np.sin(xs))[None, :, None]
        warm_col = np.array([
            rng.integers(105, 165),
            rng.integers(165, 225),
            rng.integers(205, 250),
        ], dtype=np.float32)
        patch = np.broadcast_to(warm_col, (y1, cw, 3)).copy() * folds
        canvas[0:y1, x0:x1] = np.clip(patch, 0, 255).astype(np.uint8)

    elif kind == "skin_or_arm_patch":
        # Smooth warm skin-tone shape in foreground/midground (prevents face/arm false triggers)
        rw = int(rng.integers(32, 85))
        rh = int(rng.integers(45, 110))
        angle = int(rng.integers(-25, 26))
        col = (int(rng.integers(75, 120)), int(rng.integers(100, 148)), int(rng.integers(135, 190)))
        cv2.ellipse(canvas, (cx, cy), (rw // 2, rh // 2), angle, 0, 360, col, -1, lineType=cv2.LINE_AA)

    else:  # lamp_shade
        lw = int(rng.integers(28, 60))
        lh = int(rng.integers(24, 48))
        pts = np.array([
            [cx - lw // 3, cy - lh // 2],
            [cx + lw // 3, cy - lh // 2],
            [cx + lw // 2, cy + lh // 2],
            [cx - lw // 2, cy + lh // 2],
        ], dtype=np.int32)
        cv2.fillPoly(canvas, [pts], (95, 185, 245), lineType=cv2.LINE_AA)


def generate_indoor_background(
    width: int,
    height: int,
    rng: np.random.Generator,
    include_distractors: bool = True,
) -> np.ndarray:
    """Generate a synthetic indoor room background from low robot perspective."""
    canvas = np.zeros((height, width, 3), dtype=np.uint8)

    horizon_y = int(height * rng.uniform(0.46, 0.72))

    # Wall base with smooth illumination gradient (natural indoor tones)
    wall_bgr = _sample_indoor_bgr(rng, 75, 195, chroma_jitter=16)
    wall_noise = _fbm_noise(horizon_y, width, rng, octaves=(2, 4, 8), weights=(0.6, 0.3, 0.1))
    wall = np.empty((horizon_y, width, 3), dtype=np.float32)
    wall[:] = wall_bgr
    wall *= 0.78 + 0.36 * wall_noise[:, :, None]
    canvas[:horizon_y] = np.clip(wall, 0, 255).astype(np.uint8)

    # Wall architectural features (paneling, curtains, doorways, cabinets)
    if rng.random() < 0.45:
        split_x = int(width * rng.uniform(0.35, 0.75))
        _draw_wood_paneling(canvas, split_x, 0, width, horizon_y, rng)
    if rng.random() < 0.40:
        cx0 = int(width * rng.uniform(0.05, 0.35))
        cx1 = min(width, cx0 + int(width * rng.uniform(0.20, 0.38)))
        _draw_curtain(canvas, cx0, 0, cx1, int(horizon_y * rng.uniform(0.85, 1.0)), rng)
    if rng.random() < 0.35:
        # Doorframe / dark corridor opening
        dx0 = int(width * rng.uniform(0.15, 0.65))
        dx1 = min(width, dx0 + int(width * rng.uniform(0.14, 0.25)))
        dy0 = int(height * rng.uniform(0.04, 0.18))
        door_col = tuple(int(c) for c in rng.integers(25, 65, size=3))
        cv2.rectangle(canvas, (dx0, dy0), (dx1, horizon_y), door_col, -1)
        cv2.rectangle(canvas, (dx0, dy0), (dx1, horizon_y), (40, 40, 40), 2)
    if rng.random() < 0.35:
        # Dark drawer/cabinet on left or right
        on_right = bool(rng.random() < 0.5)
        bx0 = int(width * rng.uniform(0.68, 0.85)) if on_right else 0
        bx1 = width if on_right else int(width * rng.uniform(0.14, 0.30))
        by0 = int(height * rng.uniform(0.18, 0.45))
        cab_col = tuple(int(c) for c in rng.integers(38, 82, size=3))
        cv2.rectangle(canvas, (bx0, by0), (bx1, min(height, horizon_y + 40)), cab_col, -1)
        for sy in range(by0 + 35, min(height, horizon_y + 35), 42):
            cv2.line(canvas, (bx0, sy), (bx1, sy), (25, 25, 25), 2)

    # Baseboard line
    cv2.line(canvas, (0, horizon_y), (width, horizon_y), (45, 45, 45), int(rng.integers(2, 5)))

    # Floor region with perspective gradient + tile/plank grid
    fh = height - horizon_y
    floor_bgr = _sample_indoor_bgr(rng, 55, 145, chroma_jitter=14)
    floor_tex = _fbm_noise(fh, width, rng, octaves=(3, 8, 20), weights=(0.55, 0.30, 0.15))
    y_prog = np.linspace(0.75, 1.15, fh, dtype=np.float32)[:, None, None]
    floor = np.empty((fh, width, 3), dtype=np.float32)
    floor[:] = floor_bgr
    floor *= y_prog * (0.82 + 0.30 * floor_tex[:, :, None])
    canvas[horizon_y:] = np.clip(floor, 0, 255).astype(np.uint8)

    # Perspective tile / plank lines (drawn strictly on floor region)
    if rng.random() < 0.7:
        floor_roi = canvas[horizon_y:]
        grout = tuple(int(max(10, c * 0.65)) for c in floor_bgr)
        vanish_x = int(width * rng.uniform(0.30, 0.70))
        vanish_y_rel = -int(height * rng.uniform(0.15, 0.45))
        for gx in range(-width, width * 2, int(rng.integers(65, 120))):
            cv2.line(floor_roi, (vanish_x, vanish_y_rel), (gx, fh), grout, 1, lineType=cv2.LINE_AA)
        ty = 12
        step = 14
        while ty < fh:
            cv2.line(floor_roi, (0, ty), (width, ty), grout, 1)
            ty += step
            step = int(step * 1.35) + 2

    # Overall indoor dimness variation (dim rooms produce the grainiest webcam frames)
    ambient_scale = float(rng.uniform(0.55, 1.05))
    if ambient_scale < 0.99:
        canvas = np.clip(canvas.astype(np.float32) * ambient_scale, 0, 255).astype(np.uint8)

    # Add hard-negative warm distractors
    if include_distractors:
        n_dist = int(rng.integers(1, 4))
        for _ in range(n_dist):
            _draw_hard_negative_distractor(canvas, rng)

    return canvas


def load_background_pool(bg_dir: Optional[str]) -> List[Path]:
    """Discover usable image files in ``bg_dir``."""
    if not bg_dir or not os.path.isdir(bg_dir):
        return []
    exts = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
    paths = [
        p for p in sorted(Path(bg_dir).iterdir())
        if p.is_file() and p.suffix.lower() in exts
    ]
    return paths


def sample_real_background(
    bg_paths: Sequence[Path],
    width: int,
    height: int,
    rng: np.random.Generator,
) -> Optional[np.ndarray]:
    """Load and augment a real background image to ``(height, width)``."""
    if not bg_paths:
        return None
    chosen = bg_paths[int(rng.integers(0, len(bg_paths)))]
    img = cv2.imread(str(chosen), cv2.IMREAD_COLOR)
    if img is None:
        return None

    ih, iw = img.shape[:2]
    # Random crop & scale augmentation so every background looks distinct
    scale = float(rng.uniform(0.65, 1.0))
    ch = max(32, int(ih * scale))
    cw = max(32, int(iw * scale))
    y0 = int(rng.integers(0, max(1, ih - ch + 1)))
    x0 = int(rng.integers(0, max(1, iw - cw + 1)))
    crop = img[y0:y0 + ch, x0:x0 + cw]
    resized = cv2.resize(crop, (width, height), interpolation=cv2.INTER_LINEAR)
    if rng.random() < 0.5:
        resized = cv2.flip(resized, 1)
    brightness = float(rng.uniform(0.70, 1.15))
    return np.clip(resized.astype(np.float32) * brightness, 0, 255).astype(np.uint8)


# =============================================================================
# Physically-Inspired Multi-Style Flame Synthesis
# =============================================================================

def _temperature_to_bgr(temp: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """
    Map normalized flame intensity/temperature ``temp`` in [0, 1] to BGR colors
    matching blackbody combustion: deep crimson -> orange -> bright yellow -> white-hot core.
    """
    h, w = temp.shape
    bgr = np.zeros((h, w, 3), dtype=np.float32)

    # Slight hue jitter across flames (cooler alcohol/candle vs hotter butane/wood)
    blue_core = float(rng.uniform(165.0, 240.0))
    red_gain = float(rng.uniform(0.92, 1.0))

    # Channel curves (piecewise smooth blackbody ramp)
    r = np.clip(temp * 2.4, 0.0, 1.0) * 255.0 * red_gain
    g = np.clip((temp - 0.16) * 1.55, 0.0, 1.0) ** 1.15 * 248.0
    b = np.clip((temp - 0.62) * 2.65, 0.0, 1.0) ** 1.25 * blue_core

    bgr[:, :, 0] = b
    bgr[:, :, 1] = g
    bgr[:, :, 2] = r
    return bgr


def _synthesize_flame_rgba(
    patch_w: int,
    patch_h: int,
    style: str,
    rng: np.random.Generator,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Synthesize a turbulent flame patch.

    Returns:
        flame_bgr: (patch_h, patch_w, 3) float32 BGR flame emission
        alpha: (patch_h, patch_w) float32 opacity in [0, 1]
        core_mask: (patch_h, patch_w) bool mask defining tight ground-truth bbox
    """
    yy, xx = np.mgrid[0:patch_h, 0:patch_w].astype(np.float32)
    # Normalize coordinates: x in [-1, 1], y in [0 (top), 1 (bottom)]
    nx = (xx - (patch_w - 1) * 0.5) / max(1.0, patch_w * 0.5)
    ny = yy / max(1.0, patch_h - 1.0)

    # Turbulent FBM distortion to break symmetry and create licking tongues
    turb_x = _fbm_noise(patch_h, patch_w, rng, octaves=(4, 8, 16, 28), weights=(0.45, 0.30, 0.15, 0.10))
    turb_y = _fbm_noise(patch_h, patch_w, rng, octaves=(4, 10, 20), weights=(0.50, 0.30, 0.20))

    # Horizontal sway increases toward the flame tip
    sway = float(rng.uniform(-0.22, 0.22)) * (1.0 - ny)
    disp_x = (turb_x - 0.5) * (0.55 + 0.65 * (1.0 - ny))
    disp_y = (turb_y - 0.5) * 0.32

    if style == "candle_small":
        # Teardrop flame with single/double gentle peak
        sin_ny = np.maximum(0.0, np.sin(np.clip(ny, 0.0, 1.0) * math.pi))
        width_profile = 0.28 + 0.45 * (sin_ny ** 0.75)
        dx = (nx - sway + disp_x * 0.45) / np.maximum(0.08, width_profile)
        dy = (ny - 0.60 + disp_y * 0.35) / 0.46
        radial = np.sqrt(dx ** 2 + dy ** 2)
    elif style == "spread_blaze":
        # Wide multi-peak roaring fire base
        n_peaks = int(rng.integers(3, 6))
        peak_xs = np.linspace(-0.55, 0.55, n_peaks) + rng.uniform(-0.1, 0.1, size=n_peaks)
        peak_hs = rng.uniform(0.65, 1.0, size=n_peaks)
        envelope = np.zeros_like(nx)
        for px, ph in zip(peak_xs, peak_hs):
            w_p = float(rng.uniform(0.24, 0.42))
            width_prof = w_p * (0.4 + 0.9 * (np.clip(ny, 0.0, 1.0) ** 0.6))
            dx = (nx - px - sway * 0.6 + disp_x * 0.7) / np.maximum(0.08, width_prof)
            dy = (ny - (1.0 - 0.38 * ph) + disp_y * 0.55) / (0.48 * ph)
            dist = np.sqrt(dx ** 2 + dy ** 2)
            envelope = np.maximum(envelope, np.clip(1.0 - dist, 0.0, 1.0))
        radial = 1.0 - envelope
    else:
        # Medium trash/pan/tabletop fire (2-3 licking tongues)
        n_peaks = int(rng.integers(2, 4))
        peak_xs = np.linspace(-0.28, 0.28, n_peaks) + rng.uniform(-0.08, 0.08, size=n_peaks)
        envelope = np.zeros_like(nx)
        sin_ny = np.maximum(0.0, np.sin(np.clip(ny, 0.0, 1.0) * math.pi))
        for px in peak_xs:
            width_prof = 0.26 + 0.48 * (sin_ny ** 0.7)
            dx = (nx - px - sway + disp_x * 0.65) / np.maximum(0.08, width_prof)
            dy = (ny - 0.62 + disp_y * 0.45) / 0.46
            dist = np.sqrt(dx ** 2 + dy ** 2)
            envelope = np.maximum(envelope, np.clip(1.0 - dist, 0.0, 1.0))
        radial = 1.0 - envelope

    # Combine radial shape with vertical turbulence to form jagged flame tips
    raw_temp = np.clip(1.0 - radial, 0.0, 1.0)
    # Taper bottom slightly so fire sits naturally on a base/surface
    base_fade = np.clip((1.04 - ny) / 0.14, 0.0, 1.0)
    temp = raw_temp * (0.72 + 0.38 * turb_y) * base_fade
    temp = np.clip(temp * float(rng.uniform(1.05, 1.32)), 0.0, 1.0)

    # Smooth edges slightly so there are no unnatural pixel-stepped masks
    temp = cv2.GaussianBlur(temp, (3, 3), 0.7)

    # Boost incandescent core near lower-middle of flame
    core_y = 0.66 if style != "spread_blaze" else 0.72
    core_dist = np.hypot((nx - sway * 0.4) * 1.3, (ny - core_y) * 1.8)
    core_boost = np.exp(-(core_dist ** 2) / 0.18) * (temp > 0.25)
    temp = np.clip(temp + 0.35 * core_boost, 0.0, 1.0)

    flame_bgr = _temperature_to_bgr(temp, rng)
    alpha = np.clip((temp - 0.08) / 0.55, 0.0, 1.0) ** 0.85
    core_mask = temp >= 0.22

    return flame_bgr, alpha, core_mask


def _composite_flame_into_scene(
    scene: np.ndarray,
    cx: int,
    bottom_y: int,
    target_w: int,
    target_h: int,
    style: str,
    rng: np.random.Generator,
    id_map: Optional[np.ndarray] = None,
    inst_id: int = 1,
) -> Optional[FlameInstance]:
    """
    Composite smoke, ambient glow, optional printed-target card, flame body,
    and optional foreground occlusion into ``scene`` in-place.
    """
    img_h, img_w = scene.shape[:2]
    patch_w = max(16, int(target_w))
    patch_h = max(20, int(target_h))

    # Optional printed/screen target backing (important for indoor test setups)
    if style == "printed_target":
        card_pad_x = max(6, int(patch_w * 0.22))
        card_pad_y = max(6, int(patch_h * 0.18))
        x0 = max(0, cx - patch_w // 2 - card_pad_x)
        y0 = max(0, bottom_y - patch_h - card_pad_y)
        x1 = min(img_w, cx + patch_w // 2 + card_pad_x)
        y1 = min(img_h, bottom_y + card_pad_y // 2)
        if x1 - x0 > 12 and y1 - y0 > 12:
            # Matte paper or tablet screen background
            if rng.random() < 0.5:
                bg_card = (int(rng.integers(205, 240)), int(rng.integers(205, 240)), int(rng.integers(205, 240)))
            else:
                bg_card = (int(rng.integers(22, 48)), int(rng.integers(22, 48)), int(rng.integers(24, 52)))
            cv2.rectangle(scene, (x0, y0), (x1, y1), bg_card, -1)
            cv2.rectangle(scene, (x0, y0), (x1, y1), (40, 40, 40), 2)

    flame_bgr, alpha, core_mask = _synthesize_flame_rgba(patch_w, patch_h, style, rng)
    if not np.any(core_mask):
        return None

    # Compute placement coordinates
    px0 = cx - patch_w // 2
    py0 = bottom_y - patch_h
    px1 = px0 + patch_w
    py1 = py0 + patch_h

    # Intersection with image canvas
    ix0 = max(0, px0)
    iy0 = max(0, py0)
    ix1 = min(img_w, px1)
    iy1 = min(img_h, py1)
    if ix1 - ix0 < 8 or iy1 - iy0 < 10:
        return None

    # 1. Subtle rising smoke plume above medium/large flames (not on printed targets)
    if style != "printed_target" and patch_h >= 45 and rng.random() < 0.70:
        smoke_h = int(patch_h * rng.uniform(0.6, 1.3))
        smoke_w = int(patch_w * rng.uniform(0.9, 1.4))
        sx0 = max(0, cx - smoke_w // 2)
        sx1 = min(img_w, cx + smoke_w // 2)
        sy0 = max(0, py0 - smoke_h + int(patch_h * 0.25))
        sy1 = min(img_h, py0 + int(patch_h * 0.35))
        sh, sw = sy1 - sy0, sx1 - sx0
        if sh > 8 and sw > 8:
            smoke_noise = _fbm_noise(sh, sw, rng, octaves=(4, 8, 16), weights=(0.5, 0.3, 0.2))
            s_yy, s_xx = np.mgrid[0:sh, 0:sw].astype(np.float32)
            s_nx = (s_xx - sw * 0.5) / max(1.0, sw * 0.5)
            s_ny = s_yy / max(1.0, sh - 1.0)
            s_env = np.exp(-(s_nx ** 2) / 0.45) * np.sin(np.clip(s_ny, 0, 1) * math.pi)
            s_alpha = np.clip(s_env * smoke_noise * rng.uniform(0.18, 0.42), 0.0, 0.5)
            smoke_col = np.array([45.0, 45.0, 48.0], dtype=np.float32)
            roi = scene[sy0:sy1, sx0:sx1].astype(np.float32)
            scene[sy0:sy1, sx0:sx1] = np.clip(
                roi * (1.0 - s_alpha[:, :, None]) + smoke_col * s_alpha[:, :, None],
                0,
                255,
            ).astype(np.uint8)

    # 2. Warm radial glow / CMOS sensor halation around the flame
    if style != "printed_target":
        glow_rx = int(patch_w * rng.uniform(1.1, 2.0))
        glow_ry = int(patch_h * rng.uniform(0.9, 1.6))
        gx0 = max(0, cx - glow_rx)
        gx1 = min(img_w, cx + glow_rx)
        gy0 = max(0, bottom_y - patch_h // 2 - glow_ry)
        gy1 = min(img_h, bottom_y - patch_h // 2 + glow_ry)
        if gx1 > gx0 and gy1 > gy0:
            gy_g, gx_g = np.mgrid[gy0:gy1, gx0:gx1].astype(np.float32)
            g_dist = ((gx_g - cx) / max(1.0, glow_rx)) ** 2 + (
                (gy_g - (bottom_y - patch_h * 0.45)) / max(1.0, glow_ry)
            ) ** 2
            glow_field = np.exp(-g_dist * 3.2)[:, :, None] * float(rng.uniform(0.18, 0.45))
            glow_tint = np.array([25.0, 95.0, 215.0], dtype=np.float32)
            roi_g = scene[gy0:gy1, gx0:gx1].astype(np.float32)
            scene[gy0:gy1, gx0:gx1] = np.clip(roi_g + glow_field * glow_tint, 0, 255).astype(np.uint8)

    # 3. Alpha-composite + soft additive bloom for the flame patch itself
    fx0, fy0 = ix0 - px0, iy0 - py0
    fx1, fy1 = ix1 - px0, iy1 - py0

    sub_bgr = flame_bgr[fy0:fy1, fx0:fx1]
    sub_alpha = alpha[fy0:fy1, fx0:fx1][:, :, None]
    sub_core = core_mask[fy0:fy1, fx0:fx1]

    if not np.any(sub_core):
        return None

    roi = scene[iy0:iy1, ix0:ix1].astype(np.float32)
    blended = roi * (1.0 - sub_alpha * 0.88) + sub_bgr * (0.25 + 0.75 * sub_alpha)
    scene[iy0:iy1, ix0:ix1] = np.clip(blended, 0, 255).astype(np.uint8)

    # 4. Optional partial occlusion (foreground furniture/box edge covering bottom/side)
    visible_core = sub_core.copy()
    if style != "printed_target" and patch_h >= 36 and rng.random() < 0.22:
        occ_col = tuple(int(c) for c in rng.integers(25, 85, size=3))
        if rng.random() < 0.5:
            # Bottom occlusion (e.g., behind a curb/tray)
            occ_h = max(4, int((iy1 - iy0) * rng.uniform(0.15, 0.32)))
            oy0 = iy1 - occ_h
            cv2.rectangle(scene, (max(0, ix0 - 20), oy0), (min(img_w, ix1 + 20), iy1 + 10), occ_col, -1)
            visible_core[iy1 - iy0 - occ_h:, :] = False
        else:
            # Side occlusion (e.g., table leg)
            occ_w = max(4, int((ix1 - ix0) * rng.uniform(0.15, 0.30)))
            from_left = bool(rng.random() < 0.5)
            if from_left:
                cv2.rectangle(scene, (ix0 - 6, max(0, iy0 - 15)), (ix0 + occ_w, min(img_h, iy1 + 15)), occ_col, -1)
                visible_core[:, :occ_w] = False
            else:
                cv2.rectangle(scene, (ix1 - occ_w, max(0, iy0 - 15)), (ix1 + 6, min(img_h, iy1 + 15)), occ_col, -1)
                visible_core[:, (ix1 - ix0) - occ_w:] = False

    ys, xs = np.where(visible_core)
    if len(xs) < 12:
        return None

    xmin = int(ix0 + xs.min())
    ymin = int(iy0 + ys.min())
    xmax = int(ix0 + xs.max()) + 1
    ymax = int(iy0 + ys.max()) + 1

    # Enforce minimum visible box dimensions for SSD MobileNet anchors
    if (xmax - xmin) < 8 or (ymax - ymin) < 10:
        return None

    if id_map is not None:
        id_map[iy0:iy1, ix0:ix1][visible_core] = inst_id

    return FlameInstance(xmin=xmin, ymin=ymin, xmax=xmax, ymax=ymax, style=style)


def _scale_saturation(img_f32: np.ndarray, sat_scale: float) -> np.ndarray:
    """Scale color saturation in BGR float32 space around Rec.601 luminance."""
    if abs(sat_scale - 1.0) < 0.02:
        return img_f32
    luma = (
        0.114 * img_f32[:, :, 0]
        + 0.587 * img_f32[:, :, 1]
        + 0.299 * img_f32[:, :, 2]
    )[:, :, None]
    return np.clip(luma + (img_f32 - luma) * sat_scale, 0.0, 255.0)


def _apply_barrel_distortion(
    scene: np.ndarray,
    id_map: np.ndarray,
    styles_by_id: Dict[int, str],
    k1: float,
) -> Tuple[np.ndarray, List[FlameInstance]]:
    """
    Simulate a 0.6x wide-angle optical lens radial barrel warp and extract
    exact warped ground-truth bounding boxes from ``id_map``.
    """
    h, w = scene.shape[:2]
    if k1 > 0.01:
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        cx, cy = (w - 1) * 0.5, (h - 1) * 0.5
        nx = (xx - cx) / max(1.0, cx)
        ny = (yy - cy) / max(1.0, cy)
        r2 = nx ** 2 + ny ** 2
        # Normalize by corner factor (1 + 2*k1) so frame corners remain valid with zero black borders
        scale = (1.0 + k1 * r2) / (1.0 + 2.0 * k1)
        map_x = (nx * scale) * cx + cx
        map_y = (ny * scale) * cy + cy
        warped_scene = cv2.remap(scene, map_x, map_y, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT_101)
        warped_ids = cv2.remap(id_map, map_x, map_y, interpolation=cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    else:
        warped_scene = scene
        warped_ids = id_map

    warped_instances: List[FlameInstance] = []
    for inst_id, style in styles_by_id.items():
        ys, xs = np.where(warped_ids == inst_id)
        if len(xs) < 10:
            continue
        xmin = int(xs.min())
        ymin = int(ys.min())
        xmax = int(xs.max()) + 1
        ymax = int(ys.max()) + 1
        if (xmax - xmin) >= 8 and (ymax - ymin) >= 10:
            warped_instances.append(FlameInstance(xmin=xmin, ymin=ymin, xmax=xmax, ymax=ymax, style=style))

    return warped_scene, warped_instances


# =============================================================================
# Grainy USB Webcam Degradation Pipeline
# =============================================================================

def apply_webcam_degradation(
    frame: np.ndarray,
    profile: WebcamNoiseProfile,
    rng: np.random.Generator,
) -> np.ndarray:
    """
    Apply realistic cheap-USB-webcam degradations to a clean BGR frame:
    - Optical softness / slight defocus
    - Optional robot motion blur
    - Exposure gamma, shadow lift, contrast, saturation jitter & white balance
    - Shot + luminance-correlated read grain + chroma speckle blotches
    - Subtle CMOS horizontal row banding
    - Cheap ISP unsharp-mask ringing (amplifies grain!)
    - Heavy 0.6x wide-angle radial lens vignette
    - MJPG JPEG compression + 4:2:0 chroma subsampling artifacts
    """
    img = frame.astype(np.float32)
    h, w = img.shape[:2]

    # 1. Optical lens softness
    blur_sigma = float(rng.uniform(*profile.blur_sigma))
    if blur_sigma > 0.2:
        ksize = int(max(3, (round(blur_sigma * 3) | 1)))
        img = cv2.GaussianBlur(img, (ksize, ksize), blur_sigma)

    # 2. Motion blur (robot driving / vibration)
    if rng.random() < profile.motion_blur_prob:
        mk = int(rng.integers(profile.motion_kernel_range[0], profile.motion_kernel_range[1] + 1))
        mk = mk | 1
        kernel = np.zeros((mk, mk), dtype=np.float32)
        if rng.random() < 0.7:
            kernel[mk // 2, :] = 1.0 / mk
        else:
            np.fill_diagonal(kernel, 1.0 / mk)
        img = cv2.filter2D(img, -1, kernel)

    # 3. Auto-exposure gamma, low-contrast shadow lift, saturation jitter & white balance
    gamma = float(rng.uniform(*profile.gamma_range))
    if abs(gamma - 1.0) > 0.03:
        norm = np.clip(img / 255.0, 0.0, 1.0)
        img = (norm ** gamma) * 255.0

    contrast = float(rng.uniform(*profile.contrast_range))
    lift = float(rng.uniform(*profile.shadow_lift))
    if abs(contrast - 1.0) > 0.02 or lift > 0.5:
        img = (img - 127.5) * contrast + 127.5 + lift

    sat_j = float(rng.uniform(*profile.frame_sat_jitter))
    img = _scale_saturation(img, sat_j)

    wb_b = float(rng.uniform(*profile.wb_shift_range))
    wb_g = float(rng.uniform(profile.wb_shift_range[0] * 0.5, profile.wb_shift_range[1] * 0.5))
    wb_r = float(rng.uniform(*profile.wb_shift_range))
    img[:, :, 0] += wb_b
    img[:, :, 1] += wb_g
    img[:, :, 2] += wb_r
    img = np.clip(img, 0.0, 255.0)

    # 4. Sensor grain: Poisson-like shot noise + luminance-correlated read noise
    luma_std = float(rng.uniform(*profile.luma_noise_std))
    shot_scale = float(rng.uniform(*profile.shot_noise_scale))
    y_est = np.mean(img, axis=2) / 255.0
    pixel_sigma = luma_std * (0.65 + shot_scale * np.sqrt(np.clip(y_est, 0.02, 1.0)))
    luma_grain = rng.normal(0.0, 1.0, size=(h, w)).astype(np.float32) * pixel_sigma
    img += luma_grain[:, :, None]

    # 5. Subtle CMOS horizontal row banding
    band_std = float(rng.uniform(*profile.row_banding_std))
    if band_std > 0.1:
        row_noise = rng.normal(0.0, band_std, size=(h, 1, 1)).astype(np.float32)
        img += row_noise

    # 6. Color / chroma speckle blotches (classic low-light USB webcam grain)
    chroma_std = float(rng.uniform(*profile.chroma_noise_std))
    if chroma_std > 0.2:
        img_u8 = np.clip(img, 0, 255).astype(np.uint8)
        ycrcb = cv2.cvtColor(img_u8, cv2.COLOR_BGR2YCrCb).astype(np.float32)
        fine_cr = rng.normal(0.0, chroma_std * 0.65, size=(h, w)).astype(np.float32)
        fine_cb = rng.normal(0.0, chroma_std * 0.65, size=(h, w)).astype(np.float32)
        coarse_cr = cv2.resize(
            rng.normal(0.0, chroma_std * 0.85, size=(max(4, h // 2), max(4, w // 2))).astype(np.float32),
            (w, h),
            interpolation=cv2.INTER_LINEAR,
        )
        coarse_cb = cv2.resize(
            rng.normal(0.0, chroma_std * 0.85, size=(max(4, h // 2), max(4, w // 2))).astype(np.float32),
            (w, h),
            interpolation=cv2.INTER_LINEAR,
        )
        ycrcb[:, :, 1] = np.clip(ycrcb[:, :, 1] + fine_cr + coarse_cr, 0.0, 255.0)
        ycrcb[:, :, 2] = np.clip(ycrcb[:, :, 2] + fine_cb + coarse_cb, 0.0, 255.0)

        if rng.random() < profile.chroma_subsample_prob:
            for ch in (1, 2):
                sub = cv2.resize(ycrcb[:, :, ch], (max(4, w // 2), max(4, h // 2)), interpolation=cv2.INTER_AREA)
                ycrcb[:, :, ch] = cv2.resize(sub, (w, h), interpolation=cv2.INTER_LINEAR)

        img = cv2.cvtColor(ycrcb.astype(np.uint8), cv2.COLOR_YCrCb2BGR).astype(np.float32)

    # 7. Cheap webcam ISP oversharpening (unsharp mask accentuates grain)
    sharpen = float(rng.uniform(*profile.sharpen_amount))
    if sharpen > 0.05:
        blurred = cv2.GaussianBlur(img, (3, 3), 0.9)
        img = img + sharpen * (img - blurred)

    # 8. Radial lens vignette (strong on 0.6x wide-angle optical attachments)
    vig = float(rng.uniform(*profile.vignette_strength))
    if vig > 0.02:
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        nx = (xx - w * 0.5) / max(1.0, w * 0.5)
        ny = (yy - h * 0.5) / max(1.0, h * 0.5)
        r2 = nx ** 2 + ny ** 2
        mask = np.clip(1.0 - vig * 0.55 * r2, 0.35, 1.0)
        img *= mask[:, :, None]

    out = np.clip(img, 0.0, 255.0).astype(np.uint8)

    # 9. MJPG JPEG compression artifact pass
    jpeg_q = int(rng.integers(profile.jpeg_quality[0], profile.jpeg_quality[1] + 1))
    ok, encoded = cv2.imencode(".jpg", out, [int(cv2.IMWRITE_JPEG_QUALITY), jpeg_q])
    if ok:
        decoded = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
        if decoded is not None:
            return decoded
    return out


# =============================================================================
# Single-Sample Generation
# =============================================================================

def generate_synthetic_sample(
    width: int = config.CAMERA_WIDTH,
    height: int = config.CAMERA_HEIGHT,
    profile: Optional[WebcamNoiseProfile] = None,
    rng: Optional[np.random.Generator] = None,
    is_negative: bool = False,
    max_flames: int = 3,
    bg_paths: Optional[Sequence[Path]] = None,
    real_bg_prob: float = 0.45,
) -> Tuple[np.ndarray, List[FlameInstance]]:
    """
    Generate one synthetic grainy-webcam image and its fire bounding boxes.

    Returns:
        (bgr_image, list_of_FlameInstance)
    """
    if rng is None:
        rng = np.random.default_rng()
    if profile is None:
        profile = WebcamNoiseProfile.for_grain_level("mixed")

    used_real_bg = False
    scene = None
    if bg_paths and rng.random() < real_bg_prob:
        scene = sample_real_background(bg_paths, width, height, rng)
        used_real_bg = scene is not None
    if scene is None:
        scene = generate_indoor_background(width, height, rng, include_distractors=True)
        # Apply gray-like indoor webcam desaturation to procedural backgrounds before flame compositing
        bg_sat = float(rng.uniform(*profile.bg_saturation_scale))
        if abs(bg_sat - 1.0) > 0.02:
            scene = _scale_saturation(scene.astype(np.float32), bg_sat).astype(np.uint8)

    id_map = np.zeros((height, width), dtype=np.uint8)
    styles_by_id: Dict[int, str] = {}
    instances: List[FlameInstance] = []
    if not is_negative:
        n_flames = 1 if rng.random() < 0.72 else int(rng.integers(2, max(2, max_flames) + 1))
        styles = ("candle_small", "pan_or_trash_fire", "spread_blaze", "printed_target")
        style_weights = (0.46, 0.30, 0.14, 0.10)

        for _ in range(n_flames):
            style = str(rng.choice(styles, p=style_weights))
            if style == "candle_small":
                fw = int(rng.integers(14, max(20, int(width * 0.075))))
                fh = int(fw * rng.uniform(1.35, 2.25))
            elif style == "spread_blaze":
                fw = int(rng.integers(int(width * 0.15), max(int(width * 0.18), int(width * 0.36))))
                fh = int(fw * rng.uniform(0.65, 1.15))
            elif style == "printed_target":
                fw = int(rng.integers(int(width * 0.08), max(int(width * 0.11), int(width * 0.20))))
                fh = int(fw * rng.uniform(1.0, 1.5))
            else:  # pan_or_trash_fire
                fw = int(rng.integers(int(width * 0.06), max(int(width * 0.09), int(width * 0.18))))
                fh = int(fw * rng.uniform(1.0, 1.65))

            margin_x = max(12, fw // 2 + 8)
            cx = int(rng.integers(margin_x, max(margin_x + 1, width - margin_x)))
            bottom_y = int(rng.integers(max(fh + 10, int(height * 0.35)), height - 8))

            overlaps = any(
                abs(cx - (inst.xmin + inst.xmax) * 0.5) < max(fw, inst.width) * 0.55
                and abs(bottom_y - inst.ymax) < max(fh, inst.height) * 0.55
                for inst in instances
            )
            if overlaps:
                continue

            next_id = len(styles_by_id) + 1
            inst = _composite_flame_into_scene(
                scene, cx, bottom_y, fw, fh, style, rng, id_map=id_map, inst_id=next_id
            )
            if inst is not None:
                styles_by_id[next_id] = style
                instances.append(inst)

        if not instances:
            fw = max(28, int(width * 0.10))
            fh = max(40, int(height * 0.20))
            inst = _composite_flame_into_scene(
                scene, width // 2, int(height * 0.72), fw, fh, "candle_small", rng,
                id_map=id_map, inst_id=1,
            )
            if inst is not None:
                styles_by_id[1] = "candle_small"
                instances.append(inst)

    # Apply 0.6x optical lens barrel distortion (lighter on real backgrounds already shot with 0.6x lens)
    k1 = float(rng.uniform(*profile.barrel_k1))
    if used_real_bg:
        k1 *= 0.25
    if k1 > 0.01:
        scene, instances = _apply_barrel_distortion(scene, id_map, styles_by_id, k1)

    degraded = apply_webcam_degradation(scene, profile, rng)
    return degraded, instances


# =============================================================================
# Annotation Exporters (Pascal VOC, COCO JSON, YOLO, Representative INT8)
# =============================================================================

def _write_pascal_voc_xml(
    xml_path: Path,
    filename: str,
    width: int,
    height: int,
    instances: Sequence[FlameInstance],
) -> None:
    """Write a Pascal VOC XML annotation file."""
    ann = ET.Element("annotation")
    ET.SubElement(ann, "folder").text = "images"
    ET.SubElement(ann, "filename").text = filename
    size = ET.SubElement(ann, "size")
    ET.SubElement(size, "width").text = str(width)
    ET.SubElement(size, "height").text = str(height)
    ET.SubElement(size, "depth").text = "3"
    ET.SubElement(ann, "segmented").text = "0"

    for inst in instances:
        obj = ET.SubElement(ann, "object")
        ET.SubElement(obj, "name").text = inst.class_name
        ET.SubElement(obj, "pose").text = "Unspecified"
        ET.SubElement(obj, "truncated").text = "0"
        ET.SubElement(obj, "difficult").text = "0"
        bnd = ET.SubElement(obj, "bndbox")
        ET.SubElement(bnd, "xmin").text = str(inst.xmin)
        ET.SubElement(bnd, "ymin").text = str(inst.ymin)
        ET.SubElement(bnd, "xmax").text = str(inst.xmax)
        ET.SubElement(bnd, "ymax").text = str(inst.ymax)

    tree = ET.ElementTree(ann)
    ET.indent(tree, space="  ")
    tree.write(str(xml_path), encoding="utf-8", xml_declaration=True)


def _write_yolo_txt(
    txt_path: Path,
    width: int,
    height: int,
    instances: Sequence[FlameInstance],
    class_to_id: Dict[str, int],
) -> None:
    """Write a YOLO normalized label file (empty file for negative images)."""
    lines: List[str] = []
    for inst in instances:
        cls_id = class_to_id.get(inst.class_name, 0)
        cx = ((inst.xmin + inst.xmax) * 0.5) / width
        cy = ((inst.ymin + inst.ymax) * 0.5) / height
        bw = (inst.xmax - inst.xmin) / width
        bh = (inst.ymax - inst.ymin) / height
        lines.append(f"{cls_id} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}")
    txt_path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")


def _build_preview_grid(
    samples: Sequence[Tuple[np.ndarray, Sequence[FlameInstance], str]],
    cell_w: int = 320,
    cell_h: int = 180,
    cols: int = 4,
) -> np.ndarray:
    """Render a visual montage grid with ground-truth boxes drawn."""
    if not samples:
        return np.zeros((cell_h, cell_w, 3), dtype=np.uint8)
    rows = math.ceil(len(samples) / cols)
    grid = np.zeros((rows * cell_h, cols * cell_w, 3), dtype=np.uint8)

    for idx, (img, boxes, tag) in enumerate(samples):
        r, c = divmod(idx, cols)
        h, w = img.shape[:2]
        thumb = cv2.resize(img, (cell_w, cell_h), interpolation=cv2.INTER_AREA)
        sx, sy = cell_w / float(w), cell_h / float(h)
        for inst in boxes:
            x0, y0 = int(inst.xmin * sx), int(inst.ymin * sy)
            x1, y1 = int(inst.xmax * sx), int(inst.ymax * sy)
            cv2.rectangle(thumb, (x0, y0), (x1, y1), (0, 255, 0), 2)
            cv2.putText(
                thumb, inst.class_name, (x0, max(12, y0 - 4)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 0), 1, cv2.LINE_AA,
            )
        label_txt = tag if boxes else f"{tag} [NEG]"
        cv2.putText(
            thumb, label_txt, (6, 16),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA,
        )
        grid[r * cell_h:(r + 1) * cell_h, c * cell_w:(c + 1) * cell_w] = thumb

    return grid


# =============================================================================
# Full Dataset Generation Pipeline
# =============================================================================

def generate_dataset(cfg: DatasetConfig) -> Dict[str, object]:
    """
    Generate the complete multi-split synthetic grainy-webcam fire dataset.

    Returns a summary manifest dictionary.
    """
    rng = np.random.default_rng(cfg.seed)
    random.seed(cfg.seed)

    if cfg.calibrate_from:
        profile = estimate_webcam_profile(cfg.calibrate_from)
    else:
        profile = WebcamNoiseProfile.for_grain_level(cfg.grain_level, camera_profile=cfg.camera_profile)

    bg_paths = load_background_pool(cfg.bg_dir)
    root = Path(cfg.output_dir)
    root.mkdir(parents=True, exist_ok=True)

    # Write labels.txt matching bantay_sunog/models/labels.txt
    labels_path = root / "labels.txt"
    labels_path.write_text("\n".join(cfg.labels) + "\n", encoding="utf-8")
    class_to_id = {name: idx for idx, name in enumerate(cfg.labels)}

    splits = {
        "train": cfg.num_train,
        "val": cfg.num_val,
        "test": cfg.num_test,
    }

    manifest_splits: Dict[str, dict] = {}
    preview_samples: List[Tuple[np.ndarray, List[FlameInstance], str]] = []
    calib_candidates: List[np.ndarray] = []

    ann_root = root / "annotations"
    ann_root.mkdir(parents=True, exist_ok=True)

    for split_name, count in splits.items():
        img_dir = root / "images" / split_name
        voc_dir = ann_root / "pascal_voc" / split_name
        yolo_dir = ann_root / "yolo" / split_name
        img_dir.mkdir(parents=True, exist_ok=True)
        voc_dir.mkdir(parents=True, exist_ok=True)
        yolo_dir.mkdir(parents=True, exist_ok=True)

        coco_images = []
        coco_annotations = []
        ann_id = 1
        pos_count = 0
        neg_count = 0
        box_count = 0
        style_counts: Dict[str, int] = {}

        for i in range(count):
            is_neg = bool(rng.random() < cfg.negative_ratio)
            img, instances = generate_synthetic_sample(
                width=cfg.width,
                height=cfg.height,
                profile=profile,
                rng=rng,
                is_negative=is_neg,
                max_flames=cfg.max_flames_per_image,
                bg_paths=bg_paths,
                real_bg_prob=cfg.real_bg_prob,
            )

            stem = f"{split_name}_{i:05d}"
            filename = f"{stem}.jpg"
            img_path = img_dir / filename
            cv2.imwrite(str(img_path), img, [int(cv2.IMWRITE_JPEG_QUALITY), 95])

            _write_pascal_voc_xml(voc_dir / f"{stem}.xml", filename, cfg.width, cfg.height, instances)
            _write_yolo_txt(yolo_dir / f"{stem}.txt", cfg.width, cfg.height, instances, class_to_id)

            image_id = i + 1
            coco_images.append({
                "id": image_id,
                "file_name": f"{split_name}/{filename}",
                "width": cfg.width,
                "height": cfg.height,
            })

            if instances:
                pos_count += 1
            else:
                neg_count += 1

            for inst in instances:
                bw = inst.width
                bh = inst.height
                coco_annotations.append({
                    "id": ann_id,
                    "image_id": image_id,
                    "category_id": class_to_id.get(inst.class_name, 0) + 1,
                    "bbox": [inst.xmin, inst.ymin, bw, bh],
                    "area": bw * bh,
                    "iscrowd": 0,
                })
                ann_id += 1
                box_count += 1
                style_counts[inst.style] = style_counts.get(inst.style, 0) + 1

            if split_name == "train" and len(calib_candidates) < cfg.num_calibration:
                calib_candidates.append(img)

            if len(preview_samples) < 16 and (split_name == "train") and (i % max(1, count // 16) == 0):
                preview_samples.append((img, instances, stem))

        coco_payload = {
            "info": {"description": "BANTAY-SUNOG Synthetic Grainy-Webcam Fire Dataset", "version": "1.0"},
            "categories": [
                {"id": idx + 1, "name": name, "supercategory": "hazard"}
                for idx, name in enumerate(cfg.labels)
            ],
            "images": coco_images,
            "annotations": coco_annotations,
        }
        (ann_root / f"coco_{split_name}.json").write_text(
            json.dumps(coco_payload, indent=2), encoding="utf-8"
        )

        manifest_splits[split_name] = {
            "images": count,
            "positive_images": pos_count,
            "negative_images": neg_count,
            "total_boxes": box_count,
            "style_counts": style_counts,
        }

    # Write YOLO data.yaml
    yolo_yaml = (
        f"path: {root.resolve()}\n"
        f"train: images/train\n"
        f"val: images/val\n"
        f"test: images/test\n"
        f"nc: {len(cfg.labels)}\n"
        f"names: {cfg.labels}\n"
    )
    (ann_root / "yolo" / "data.yaml").write_text(yolo_yaml, encoding="utf-8")

    # Export INT8 representative calibration dataset (300x300 RGB matching fire_detector.py)
    calib_dir = root / "representative_calibration"
    calib_dir.mkdir(parents=True, exist_ok=True)
    for idx, c_img in enumerate(calib_candidates[:cfg.num_calibration]):
        rgb = cv2.cvtColor(c_img, cv2.COLOR_BGR2RGB)
        resized = cv2.resize(rgb, (cfg.model_input_width, cfg.model_input_height))
        cv2.imwrite(
            str(calib_dir / f"calib_{idx:04d}.jpg"),
            cv2.cvtColor(resized, cv2.COLOR_RGB2BGR),
            [int(cv2.IMWRITE_JPEG_QUALITY), 95],
        )

    if cfg.save_preview_grid and preview_samples:
        grid = _build_preview_grid(preview_samples)
        cv2.imwrite(str(root / "preview_grid.jpg"), grid, [int(cv2.IMWRITE_JPEG_QUALITY), 92])

    manifest = {
        "generator": "bantay_sunog.training.synthetic_fire_dataset",
        "image_size": [cfg.width, cfg.height],
        "model_input_size": [cfg.model_input_width, cfg.model_input_height],
        "labels": cfg.labels,
        "noise_profile": asdict(profile),
        "negative_ratio": cfg.negative_ratio,
        "seed": cfg.seed,
        "calibration_samples": min(len(calib_candidates), cfg.num_calibration),
        "splits": manifest_splits,
    }
    (root / "dataset_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return manifest


# =============================================================================
# CLI Entrypoint
# =============================================================================

def _parse_args(argv: Optional[Sequence[str]] = None) -> DatasetConfig:
    parser = argparse.ArgumentParser(
        description="Generate synthetic grainy-webcam fire detection dataset for BANTAY-SUNOG (TFLite)."
    )
    parser.add_argument("--output-dir", default=DatasetConfig.output_dir, help="Output dataset directory.")
    parser.add_argument("--width", type=int, default=config.CAMERA_WIDTH, help="Image width (default: 640).")
    parser.add_argument("--height", type=int, default=config.CAMERA_HEIGHT, help="Image height (default: 360).")
    parser.add_argument("--num-train", type=int, default=420, help="Number of training images.")
    parser.add_argument("--num-val", type=int, default=90, help="Number of validation images.")
    parser.add_argument("--num-test", type=int, default=90, help="Number of test images.")
    parser.add_argument("--num-calibration", type=int, default=100, help="INT8 representative calibration images.")
    parser.add_argument("--negative-ratio", type=float, default=0.25, help="Fraction of fire-free hard-negative images.")
    parser.add_argument(
        "--grain-level",
        choices=("low", "medium", "high", "mixed"),
        default="mixed",
        help="Synthetic webcam grain intensity preset (ignored if --calibrate-from is set).",
    )
    parser.add_argument(
        "--camera-profile",
        choices=("gray_06x", "standard"),
        default="gray_06x",
        help="Camera optics/color profile ('gray_06x' matches desaturated 0.6x wide-angle webcam).",
    )
    parser.add_argument(
        "--calibrate-from",
        default=None,
        help="Optional real webcam image (e.g. real_camera_sample.jpg) to calibrate grain/exposure.",
    )
    parser.add_argument(
        "--bg-dir",
        default=None,
        help="Optional directory of real empty-room webcam photos to mix into backgrounds.",
    )
    parser.add_argument("--seed", type=int, default=42, help="Random seed.")
    args = parser.parse_args(argv)

    return DatasetConfig(
        output_dir=args.output_dir,
        width=args.width,
        height=args.height,
        num_train=args.num_train,
        num_val=args.num_val,
        num_test=args.num_test,
        num_calibration=args.num_calibration,
        negative_ratio=args.negative_ratio,
        grain_level=args.grain_level,
        camera_profile=args.camera_profile,
        calibrate_from=args.calibrate_from,
        bg_dir=args.bg_dir,
        seed=args.seed,
    )


def main(argv: Optional[Sequence[str]] = None) -> None:
    cfg = _parse_args(argv)
    manifest = generate_dataset(cfg)
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
