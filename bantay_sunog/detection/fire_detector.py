"""
BANTAY-SUNOG Fire Detector

Core detection engine supporting three backends:

1. **TFLite** – SSD MobileNet-style object detection.
2. **HSV fallback** – Experimental OpenCV colour-space flame detection.
3. **Simulation** – Synthetic detections for testing.

Each backend produces ``Detection`` objects with bounding-box, confidence,
and normalised target coordinates.
"""

import logging
import random
import time
from dataclasses import dataclass, field
from typing import List

import cv2
import numpy as np

from bantay_sunog import config
from bantay_sunog.monitoring.logger import log_vision, log_error


# =========================================================================
# Detection dataclass
# =========================================================================

@dataclass
class Detection:
    """A single fire detection result."""

    class_name: str
    confidence: float

    # Bounding box (pixel coordinates in the original frame)
    x: int
    y: int
    width: int
    height: int

    # Frame dimensions
    frame_width: int
    frame_height: int

    # Derived fields (computed in __post_init__)
    center_x: float = field(init=False)
    center_y: float = field(init=False)
    normalized_x: float = field(init=False)
    normalized_y: float = field(init=False)

    def __post_init__(self):
        self.center_x = self.x + (self.width / 2.0)
        self.center_y = self.y + (self.height / 2.0)

        # Normalise to 0.0 – 1.0
        if self.frame_width > 0:
            self.normalized_x = max(0.0, min(1.0, self.center_x / self.frame_width))
        else:
            self.normalized_x = 0.5

        if self.frame_height > 0:
            self.normalized_y = max(0.0, min(1.0, self.center_y / self.frame_height))
        else:
            self.normalized_y = 0.5


# =========================================================================
# Fire Detector
# =========================================================================

class FireDetector:
    """
    Fire-detection engine.

    Instantiate with the ``model_info`` dict returned by
    :func:`bantay_sunog.detection.model_loader.load_model`.
    """

    def __init__(self, model_info: dict) -> None:
        self._backend: str = model_info["backend"]
        self._interpreter = model_info.get("interpreter")
        self._input_details = model_info.get("input_details")
        self._output_details = model_info.get("output_details")
        self._input_shape = model_info.get("input_shape")  # (H, W)
        self._is_quantized: bool = model_info.get("is_quantized", False)
        self._labels: list = model_info.get("labels", ["fire"])
        self._ssd_output_map: tuple | None = None

        # HSV fallback state (optional motion gating; disabled by default so stationary test/printed fires stay locked)
        self._bg_subtractor = None
        if self._backend == "hsv_fallback" and getattr(config, "HSV_REQUIRE_MOTION", False):
            self._bg_subtractor = cv2.createBackgroundSubtractorMOG2(
                history=config.HSV_BG_HISTORY,
                varThreshold=25,
                detectShadows=False,
            )

        log_vision(f"FireDetector initialised (backend={self._backend})")

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def detect(self, frame: np.ndarray) -> List[Detection]:
        """
        Run fire detection on a BGR frame.

        Returns a list of ``Detection`` objects (may be empty).
        """
        if self._backend == "tflite":
            return self._detect_tflite(frame)
        elif self._backend == "hsv_fallback":
            return self._detect_hsv(frame)
        elif self._backend == "simulation":
            return self._detect_simulation(frame)
        else:
            log_error(f"Unknown backend: {self._backend}")
            return []

    # ------------------------------------------------------------------
    # TFLite detection
    # ------------------------------------------------------------------

    def _detect_tflite(self, frame: np.ndarray) -> List[Detection]:
        """Run SSD-style TFLite inference."""
        if self._interpreter is None:
            return []

        frame_h, frame_w = frame.shape[:2]
        input_h, input_w = self._input_shape

        # Prepare input tensor
        img_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        img_resized = cv2.resize(img_rgb, (input_w, input_h))
        input_data = np.expand_dims(img_resized, axis=0)

        input_dtype = self._input_details[0]["dtype"]
        if input_dtype == np.float32:
            input_data = (np.float32(input_data) - 127.5) / 127.5
        elif input_dtype == np.uint8:
            input_data = input_data.astype(np.uint8)
        elif input_dtype == np.int8:
            input_data = (input_data.astype(np.int32) - 128).astype(np.int8)

        # Invoke
        self._interpreter.set_tensor(self._input_details[0]["index"], input_data)
        self._interpreter.invoke()

        # Parse outputs (SSD format, supporting standard [0,1,2,3] or Keras-reordered tensors)
        boxes_i, classes_i, scores_i, num_i = self._resolve_ssd_outputs()
        boxes = self._interpreter.get_tensor(self._output_details[boxes_i]["index"])[0]
        classes = self._interpreter.get_tensor(self._output_details[classes_i]["index"])[0]
        scores = self._interpreter.get_tensor(self._output_details[scores_i]["index"])[0]
        num_det = int(round(float(np.asarray(self._interpreter.get_tensor(self._output_details[num_i]["index"])).ravel()[0])))

        detections: List[Detection] = []
        for i in range(min(num_det, len(scores))):
            score = float(scores[i])
            if score < config.CONFIDENCE_THRESHOLD:
                continue

            # SSD boxes are [ymin, xmin, ymax, xmax] normalised to 0–1
            ymin = max(0.0, float(boxes[i][0]))
            xmin = max(0.0, float(boxes[i][1]))
            ymax = min(1.0, float(boxes[i][2]))
            xmax = min(1.0, float(boxes[i][3]))

            # Convert to pixel coordinates
            px = int(xmin * frame_w)
            py = int(ymin * frame_h)
            pw = int((xmax - xmin) * frame_w)
            ph = int((ymax - ymin) * frame_h)

            # Determine class name
            cls_idx = int(classes[i])
            cls_name = self._labels[cls_idx] if cls_idx < len(self._labels) else "fire"

            detections.append(Detection(
                class_name=cls_name,
                confidence=round(score, 4),
                x=px, y=py, width=pw, height=ph,
                frame_width=frame_w, frame_height=frame_h,
            ))

        return detections

    def _resolve_ssd_outputs(self) -> tuple[int, int, int, int]:
        """Resolve (boxes, classes, scores, num_det) indices in output_details."""
        if self._ssd_output_map is not None:
            return self._ssd_output_map

        details = self._output_details or []
        if len(details) >= 4:
            s0 = tuple(int(d) for d in details[0]["shape"])
            s3 = tuple(int(d) for d in details[3]["shape"])
            if len(s0) == 3 and s0[-1] == 4 and int(np.prod(s3)) == 1:
                self._ssd_output_map = (0, 1, 2, 3)
                return self._ssd_output_map

        boxes_i = next(
            (i for i, d in enumerate(details) if len(d["shape"]) == 3 and int(d["shape"][-1]) == 4),
            0,
        )
        num_i = next(
            (i for i, d in enumerate(details) if int(np.prod(d["shape"])) == 1),
            3,
        )
        vec_indices = [i for i in range(len(details)) if i not in (boxes_i, num_i)]
        if len(vec_indices) < 2:
            self._ssd_output_map = (0, 1, 2, 3)
            return self._ssd_output_map

        a, b = vec_indices[0], vec_indices[1]
        name_a = str(details[a].get("name", "")).lower()
        name_b = str(details[b].get("name", "")).lower()

        if "score" in name_a or "conf" in name_a or "class" in name_b:
            self._ssd_output_map = (boxes_i, b, a, num_i)
            return self._ssd_output_map
        if "score" in name_b or "conf" in name_b or "class" in name_a:
            self._ssd_output_map = (boxes_i, a, b, num_i)
            return self._ssd_output_map

        # Unnamed tensors (e.g. StatefulPartitionedCall): distinguish when detections exist
        num_det = int(np.asarray(self._interpreter.get_tensor(details[num_i]["index"])).ravel()[0])
        if num_det > 0:
            arr_a = np.asarray(self._interpreter.get_tensor(details[a]["index"])).ravel()
            arr_b = np.asarray(self._interpreter.get_tensor(details[b]["index"])).ravel()
            a_frac = bool(np.any((arr_a > 0.0) & (arr_a < 1.0)))
            b_frac = bool(np.any((arr_b > 0.0) & (arr_b < 1.0)))
            if a_frac and not b_frac:
                self._ssd_output_map = (boxes_i, b, a, num_i)
                return self._ssd_output_map
            if b_frac and not a_frac:
                self._ssd_output_map = (boxes_i, a, b, num_i)
                return self._ssd_output_map
            if np.max(np.abs(arr_a)) > 0.0 and np.max(np.abs(arr_b)) == 0.0:
                self._ssd_output_map = (boxes_i, b, a, num_i)
                return self._ssd_output_map
            if np.max(np.abs(arr_b)) > 0.0 and np.max(np.abs(arr_a)) == 0.0:
                self._ssd_output_map = (boxes_i, a, b, num_i)
                return self._ssd_output_map
            # Fallback if num_det > 0 and both are non-zero: do not cache yet unless clear
            return (boxes_i, a, b, num_i)

        # Defer caching on empty frames so the first positive frame disambiguates cleanly
        return (boxes_i, a, b, num_i)

    # ------------------------------------------------------------------
    # HSV fallback (EXPERIMENTAL)
    # ------------------------------------------------------------------

    def _detect_hsv(self, frame: np.ndarray) -> List[Detection]:
        """
        Multi-stage fire detection combining narrow HSV flame segmentation,
        RGB dominance verification (R > G > B), incandescent core thresholding (V >= 235),
        and aspect ratio validation. Rejects skin tones and static ambient warm objects.
        """
        frame_h, frame_w = frame.shape[:2]

        # 1. Convert to HSV
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # 2. Dual-band fire colour masking (vivid flames + bright incandescent cores)
        mask1 = cv2.inRange(hsv, np.array(config.HSV_FIRE_LOWER_1, dtype=np.uint8), np.array(config.HSV_FIRE_UPPER_1, dtype=np.uint8))
        mask2 = cv2.inRange(hsv, np.array(config.HSV_FIRE_LOWER_2, dtype=np.uint8), np.array(config.HSV_FIRE_UPPER_2, dtype=np.uint8))
        core1 = cv2.inRange(hsv, np.array(config.HSV_CORE_LOWER_1, dtype=np.uint8), np.array(config.HSV_CORE_UPPER_1, dtype=np.uint8))
        core2 = cv2.inRange(hsv, np.array(config.HSV_CORE_LOWER_2, dtype=np.uint8), np.array(config.HSV_CORE_UPPER_2, dtype=np.uint8))
        hsv_color_mask = mask1 | mask2 | core1 | core2

        # 3. Dual-band optical rule: Bright incandescent core OR Warm orange/red flame
        b = frame[:, :, 0].astype(np.int16)
        g = frame[:, :, 1].astype(np.int16)
        r = frame[:, :, 2].astype(np.int16)

        is_bright_core = (r >= 200) & (r >= (b + 10)) & (g >= b) & ((r + g) >= (2 * b + 16))
        is_warm_flame = (
            (r >= config.FIRE_RGB_R_MIN)
            & (r > (g + config.FIRE_RGB_DIFF_MIN))
            & (g >= (b + 8))
            & ((r - b) >= config.FIRE_RGB_RB_DIFF_MIN)
        )
        rgb_rule = is_bright_core | is_warm_flame
        rgb_mask = rgb_rule.astype(np.uint8) * 255

        # Combined color mask: Both HSV and RGB conditions must be satisfied
        color_mask = cv2.bitwise_and(hsv_color_mask, rgb_mask)

        # 4. Optional motion / flicker filtering via background subtraction
        if self._bg_subtractor is not None:
            fg_mask = self._bg_subtractor.apply(frame)
            combined_mask = cv2.bitwise_and(color_mask, fg_mask)
        else:
            combined_mask = color_mask

        # 5. Morphological cleanup
        kernel_size = config.HSV_MORPH_KERNEL_SIZE
        kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (kernel_size, kernel_size)
        )
        cleaned = cv2.morphologyEx(combined_mask, cv2.MORPH_OPEN, kernel)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_DILATE, kernel)

        # 6. Find contours
        contours, _ = cv2.findContours(
            cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        detections: List[Detection] = []

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < config.HSV_MIN_CONTOUR_AREA:
                continue

            bx, by, bw, bh = cv2.boundingRect(cnt)

            # Aspect ratio filter (flames are typically vertical or compact)
            if bh == 0:
                continue
            aspect = float(bw) / float(bh)
            if aspect < config.HSV_ASPECT_RATIO_MIN or aspect > config.HSV_ASPECT_RATIO_MAX:
                continue

            # 7. Incandescent Core & Warm Chromaticity Validation
            roi_hsv = hsv[by:by + bh, bx:bx + bw]
            roi_bgr = frame[by:by + bh, bx:bx + bw]
            if roi_hsv.size == 0:
                continue

            val_channel = roi_hsv[:, :, 2]
            core_pixels = np.count_nonzero(val_channel >= config.FIRE_CORE_VAL_MIN)
            core_ratio = float(core_pixels) / float(bw * bh)
            rb_gap = float(np.percentile(roi_bgr[:, :, 2].astype(np.int16) - roi_bgr[:, :, 0].astype(np.int16), 85))

            # Reject flat low-contrast warm surfaces lacking either a bright core or strong warm contrast
            if core_ratio < config.FIRE_CORE_RATIO_MIN and rb_gap < 70.0:
                continue

            # 8. Confidence scoring based on core intensity, warm separation & saturation
            mean_sat = float(np.mean(roi_hsv[:, :, 1])) / 255.0
            mean_val = float(np.mean(val_channel)) / 255.0
            core_score = min(0.35, core_ratio * 4.0)
            warm_score = min(0.25, max(0.0, (rb_gap - 30.0) / 140.0))

            confidence = min(0.96, 0.45 + core_score + warm_score + (mean_sat * 0.15) + (mean_val * 0.10))

            if confidence < config.CONFIDENCE_THRESHOLD:
                continue

            detections.append(Detection(
                class_name="fire",
                confidence=round(confidence, 4),
                x=bx, y=by, width=bw, height=bh,
                frame_width=frame_w, frame_height=frame_h,
            ))

        return detections

    # ------------------------------------------------------------------
    # Simulation
    # ------------------------------------------------------------------

    def _detect_simulation(self, frame: np.ndarray) -> List[Detection]:
        """Generate synthetic fire detections for testing."""
        frame_h, frame_w = frame.shape[:2]

        if random.random() > config.SIMULATION_FIRE_PROBABILITY:
            return []

        # Random bounding box
        bw = random.randint(60, min(200, frame_w // 3))
        bh = random.randint(80, min(250, frame_h // 3))
        bx = random.randint(0, max(0, frame_w - bw))
        by = random.randint(0, max(0, frame_h - bh))
        conf = round(random.uniform(
            config.SIMULATION_CONFIDENCE_MIN,
            config.SIMULATION_CONFIDENCE_MAX,
        ), 4)

        return [Detection(
            class_name="fire",
            confidence=conf,
            x=bx, y=by, width=bw, height=bh,
            frame_width=frame_w, frame_height=frame_h,
        )]
