"""
BANTAY-SUNOG Real Webcam Capture, Assisted Candle Labeler & Dataset Mixer

Workflow for combining real 0.6x webcam candle/room data with matching
gray-cast 0.6x synthetic data for TFLite SSD-MobileNetV2 training:

1. Capture real empty-room / person / ceiling-light negatives (no fire):
       python3 -m bantay_sunog.training.collect_and_mix_dataset capture-negatives --count 80

2. Capture real candle frames at varied distances & angles:
       python3 -m bantay_sunog.training.collect_and_mix_dataset capture-candle --count 150

3. Review & confirm assisted candle bounding boxes:
       python3 -m bantay_sunog.training.collect_and_mix_dataset label-candle

4. Build unified real + 0.6x gray synthetic dataset (COCO + VOC + YOLO + INT8 calib):
       python3 -m bantay_sunog.training.collect_and_mix_dataset build-mixed --zip
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import time
import urllib.request
import zipfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from bantay_sunog import config
from bantay_sunog.training.synthetic_fire_dataset import (
    DatasetConfig,
    FlameInstance,
    _build_preview_grid,
    _write_pascal_voc_xml,
    _write_yolo_txt,
    generate_dataset,
)

DEFAULT_REAL_DIR = os.path.join(
    os.path.dirname(os.path.dirname(__file__)), "datasets", "real_captures"
)
DEFAULT_MIXED_DIR = os.path.join(
    os.path.dirname(os.path.dirname(__file__)), "datasets", "fire_mixed"
)
DEFAULT_PI_URL = "http://10.42.0.1:5000/snapshot_clean"


# =============================================================================
# Frame Acquisition (Pi HTTP Snapshot or Local USB Webcam)
# =============================================================================

class FrameSource:
    """Fetches BGR frames either from the Pi bridge HTTP snapshot or local V4L2 camera."""

    def __init__(self, source: str = "pi", pi_url: str = DEFAULT_PI_URL, device: int = 0) -> None:
        self.source = source
        self.pi_url = pi_url
        self.device = device
        self._cap: Optional[cv2.VideoCapture] = None

    def open(self) -> None:
        if self.source == "local":
            cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap = cv2.VideoCapture(self.device)
            if not cap.isOpened():
                raise RuntimeError(f"Unable to open local camera device {self.device}")
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAMERA_WIDTH)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAMERA_HEIGHT)
            self._cap = cap

    def read(self) -> Optional[np.ndarray]:
        if self.source == "local":
            if self._cap is None:
                return None
            ok, frame = self._cap.read()
            return frame if ok and frame is not None else None

        urls = [self.pi_url]
        if self.pi_url.endswith("/snapshot_clean"):
            urls.append(self.pi_url.replace("/snapshot_clean", "/snapshot"))

        for url in urls:
            try:
                with urllib.request.urlopen(url, timeout=3.0) as resp:
                    if resp.status != 200:
                        continue
                    data = resp.read()
                arr = np.frombuffer(data, dtype=np.uint8)
                img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if img is not None:
                    return img
            except Exception:
                continue
        return None

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None


def _has_display() -> bool:
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        return False
    try:
        info = cv2.getBuildInformation()
        for line in info.splitlines():
            if line.strip().startswith("GUI:"):
                return "NONE" not in line.upper()
    except Exception:
        pass
    return False


# =============================================================================
# Assisted Candle Flame Box Proposal
# =============================================================================

def propose_candle_boxes(frame: np.ndarray, max_boxes: int = 1) -> List[FlameInstance]:
    """
    Propose tight bounding box(es) around real candle flames in a webcam frame.

    Isolates white-hot/bright-yellow incandescent flame peaks surrounded by a warm
    radial orange corona, preventing boxes from merging onto lit arms, cups, or
    cool daylight windows.
    """
    h, w = frame.shape[:2]
    b = frame[:, :, 0].astype(np.float32)
    g = frame[:, :, 1].astype(np.float32)
    r = frame[:, :, 2].astype(np.float32)

    hot = ((r >= 242) & (g >= 225) & (b >= 150) & (r >= b - 3)).astype(np.uint8) * 255
    contours, _ = cv2.findContours(hot, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    scored: List[Tuple[float, FlameInstance]] = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < 30 or area > 25000:
            continue
        x, y, bw, bh = cv2.boundingRect(cnt)
        if bw < 6 or bh < 6 or bw > 240 or bh > 240:
            continue
        aspect = bw / float(bh)
        if aspect < 0.22 or aspect > 2.2:
            continue
        solidity = area / max(1.0, cv2.contourArea(cv2.convexHull(cnt)))
        if solidity < 0.35:
            continue

        pad = max(14, int(max(bw, bh) * 0.55))
        x0, y0 = max(0, x - pad), max(0, y - pad)
        x1, y1 = min(w, x + bw + pad), min(h, y + bh + pad)
        ring = np.ones((y1 - y0, x1 - x0), dtype=bool)
        ring[(y - y0):(y + bh - y0), (x - x0):(x + bw - x0)] = False
        if not np.any(ring):
            continue

        rb_ring = (r[y0:y1, x0:x1] - b[y0:y1, x0:x1])[ring]
        warm_frac = float(np.mean(rb_ring >= 22.0))
        rb_p85 = float(np.percentile(rb_ring, 85))
        if warm_frac < 0.05 or rb_p85 < 25.0:
            continue

        roi_r, roi_g, roi_b = r[y:y + bh, x:x + bw], g[y:y + bh, x:x + bw], b[y:y + bh, x:x + bw]
        if float(np.mean(roi_b - roi_r)) > 1.5:
            continue

        core_intensity = float(np.percentile(roi_r + roi_g + roi_b, 80)) / 3.0
        if core_intensity < 238.0:
            continue

        peak_bonus = max(0.3, (core_intensity - 235.0) / 15.0)
        area_bonus = min(140.0, area ** 0.65)
        score = peak_bonus * area_bonus * (warm_frac * 2.0 + rb_p85 / 80.0) * (0.4 + 0.6 * solidity)
        if y < int(h * 0.08) and bh > bw * 2.2:
            score *= 0.15

        px = max(5, int(bw * 0.25))
        py_top = max(7, int(bh * 0.38))
        py_bot = max(4, int(bh * 0.18))
        scored.append((
            score,
            FlameInstance(
                xmin=max(0, x - px),
                ymin=max(0, y - py_top),
                xmax=min(w, x + bw + px),
                ymax=min(h, y + bh + py_bot),
                style="real_candle",
            ),
        ))

    scored.sort(key=lambda item: item[0], reverse=True)
    return [inst for _, inst in scored[:max_boxes]]


# =============================================================================
# Capture Commands
# =============================================================================

def capture_frames(
    mode: str,
    out_dir: str,
    count: int = 100,
    interval: float = 0.35,
    min_diff: float = 1.8,
    source: str = "pi",
    pi_url: str = DEFAULT_PI_URL,
    device: int = 0,
    headless: bool = False,
) -> List[Path]:
    """Capture frames from Pi or local webcam into ``out_dir``."""
    target_dir = Path(out_dir)
    target_dir.mkdir(parents=True, exist_ok=True)
    prefix = "neg" if mode == "negative" else "candle"

    existing = sorted(target_dir.glob(f"{prefix}_*.jpg"))
    next_idx = len(existing)
    if existing:
        try:
            next_idx = max(int(p.stem.split("_")[-1]) for p in existing) + 1
        except ValueError:
            pass

    cam = FrameSource(source=source, pi_url=pi_url, device=device)
    cam.open()
    use_gui = (not headless) and _has_display()
    win_name = f"BANTAY-SUNOG Capture ({mode})"

    saved: List[Path] = []
    prev_small: Optional[np.ndarray] = None
    last_save = 0.0

    print(f"Capturing up to {count} '{mode}' frames from {source} -> {target_dir}")
    if use_gui:
        print("Controls: [SPACE] force-save frame | [Q/ESC] stop early")

    try:
        while len(saved) < count:
            frame = cam.read()
            if frame is None:
                time.sleep(0.1)
                continue

            now = time.time()
            small = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (80, 45)).astype(np.float32)
            diff = float(np.mean(np.abs(small - prev_small))) if prev_small is not None else 999.0

            force_save = False
            if use_gui:
                vis = frame.copy()
                if mode == "candle":
                    for inst in propose_candle_boxes(frame):
                        cv2.rectangle(vis, (inst.xmin, inst.ymin), (inst.xmax, inst.ymax), (0, 255, 0), 2)
                cv2.putText(
                    vis,
                    f"{mode.upper()}: {len(saved)}/{count} (diff={diff:.1f}) [SPACE=snap, Q=quit]",
                    (10, 24),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (0, 255, 255),
                    2,
                )
                cv2.imshow(win_name, vis)
                key = cv2.waitKey(30) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord(" "):
                    force_save = True

            if force_save or ((now - last_save) >= interval and diff >= min_diff):
                out_path = target_dir / f"{prefix}_{next_idx:05d}.jpg"
                cv2.imwrite(str(out_path), frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
                saved.append(out_path)
                next_idx += 1
                prev_small = small
                last_save = now
                if not use_gui and len(saved) % 10 == 0:
                    print(f"  Saved {len(saved)}/{count} frames...")
    finally:
        cam.close()
        if use_gui:
            cv2.destroyAllWindows()

    print(f"Done. Saved {len(saved)} new frames in {target_dir}.")
    return saved


# =============================================================================
# Assisted Interactive / Auto Labeling
# =============================================================================

def label_candle_frames(
    real_dir: str = DEFAULT_REAL_DIR,
    auto_accept: bool = False,
) -> Dict[str, List[dict]]:
    """
    Review captured candle frames and store verified boxes in ``real_annotations.json``.
    Also registers all images under ``negatives/`` with empty ``[]`` boxes.
    """
    root = Path(real_dir)
    candle_dir = root / "candle_raw"
    neg_dir = root / "negatives"
    ann_file = root / "real_annotations.json"

    annotations: Dict[str, List[dict]] = {}
    if ann_file.is_file():
        annotations = json.loads(ann_file.read_text(encoding="utf-8"))

    # Sync negative captures automatically
    if neg_dir.is_dir():
        for p in sorted(neg_dir.glob("*.jpg")):
            annotations[f"negatives/{p.name}"] = []

    candle_paths = sorted(candle_dir.glob("*.jpg")) if candle_dir.is_dir() else []
    pending = [p for p in candle_paths if f"candle_raw/{p.name}" not in annotations]

    if not pending:
        print(f"All {len(candle_paths)} candle frames already labeled in {ann_file}.")
        ann_file.write_text(json.dumps(annotations, indent=2), encoding="utf-8")
        return annotations

    if auto_accept or not _has_display():
        if not auto_accept:
            print("No GUI display detected; auto-proposing boxes (run with DISPLAY to review visually).")
        for p in pending:
            frame = cv2.imread(str(p))
            if frame is None:
                continue
            boxes = propose_candle_boxes(frame)
            annotations[f"candle_raw/{p.name}"] = [
                {"xmin": b.xmin, "ymin": b.ymin, "xmax": b.xmax, "ymax": b.ymax, "class_name": "fire"}
                for b in boxes
            ]
        ann_file.write_text(json.dumps(annotations, indent=2), encoding="utf-8")
        print(f"Saved {len(annotations)} real frame records to {ann_file}.")
        return annotations

    # Interactive OpenCV reviewer with mouse drag
    win = "BANTAY-SUNOG Candle Box Reviewer"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    state = {"drag": False, "x0": 0, "y0": 0, "x1": 0, "y1": 0, "boxes": [], "append": False}

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            state["drag"] = True
            state["x0"], state["y0"] = x, y
            state["x1"], state["y1"] = x, y
        elif event == cv2.EVENT_MOUSEMOVE and state["drag"]:
            state["x1"], state["y1"] = x, y
        elif event == cv2.EVENT_LBUTTONUP and state["drag"]:
            state["drag"] = False
            x0, x1 = sorted((max(0, state["x0"]), max(0, x)))
            y0, y1 = sorted((max(0, state["y0"]), max(0, y)))
            if (x1 - x0) >= 6 and (y1 - y0) >= 6:
                inst = FlameInstance(xmin=x0, ymin=y0, xmax=x1, ymax=y1, style="real_candle")
                if state["append"]:
                    state["boxes"].append(inst)
                    state["append"] = False
                else:
                    state["boxes"] = [inst]

    cv2.setMouseCallback(win, on_mouse)

    idx = 0
    while 0 <= idx < len(pending):
        p = pending[idx]
        frame = cv2.imread(str(p))
        if frame is None:
            idx += 1
            continue
        key_name = f"candle_raw/{p.name}"
        state["boxes"] = propose_candle_boxes(frame)
        state["append"] = False

        while True:
            vis = frame.copy()
            for b in state["boxes"]:
                cv2.rectangle(vis, (b.xmin, b.ymin), (b.xmax, b.ymax), (0, 255, 0), 2)
                cv2.putText(vis, "fire", (b.xmin, max(12, b.ymin - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            if state["drag"]:
                cv2.rectangle(vis, (state["x0"], state["y0"]), (state["x1"], state["y1"]), (0, 255, 255), 2)
            cv2.putText(
                vis,
                f"[{idx + 1}/{len(pending)}] SPACE=accept | Drag=redraw | N=no-fire | D=skip | B=back | Q=save&quit",
                (8, 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.46,
                (255, 255, 255),
                1,
            )
            cv2.imshow(win, vis)
            k = cv2.waitKey(25) & 0xFF
            if k in (ord(" "), 13):  # Space / Enter
                annotations[key_name] = [
                    {"xmin": b.xmin, "ymin": b.ymin, "xmax": b.xmax, "ymax": b.ymax, "class_name": "fire"}
                    for b in state["boxes"]
                ]
                idx += 1
                break
            if k == ord("n"):
                annotations[key_name] = []
                idx += 1
                break
            if k == ord("a"):
                state["append"] = True
            if k == ord("d"):
                idx += 1
                break
            if k == ord("b"):
                idx = max(0, idx - 1)
                break
            if k in (ord("q"), 27):
                idx = len(pending)
                break

    cv2.destroyAllWindows()
    ann_file.write_text(json.dumps(annotations, indent=2), encoding="utf-8")
    print(f"Saved {len(annotations)} real frame records to {ann_file}.")
    return annotations


# =============================================================================
# Unified Real + 0.6x Gray Synthetic Dataset Mixer
# =============================================================================

def build_mixed_dataset(
    real_dir: str = DEFAULT_REAL_DIR,
    output_dir: str = DEFAULT_MIXED_DIR,
    num_synth_train: int = 1200,
    num_synth_val: int = 180,
    num_synth_test: int = 180,
    num_calibration: int = 150,
    negative_ratio: float = 0.25,
    calibrate_from: Optional[str] = None,
    seed: int = 42,
    create_zip: bool = True,
) -> Dict[str, object]:
    """
    Generate a 0.6x gray-webcam synthetic dataset (using real negatives as ``bg_dir``
    when available) and merge all labeled real candle + negative frames into one
    unified COCO + Pascal VOC + YOLO + INT8 calibration dataset.
    """
    real_root = Path(real_dir)
    out_root = Path(output_dir)
    if out_root.exists():
        shutil.rmtree(out_root)

    # Ensure negative directory frames are registered in real_annotations.json
    neg_dir = real_root / "negatives"
    ann_file = real_root / "real_annotations.json"
    real_anns: Dict[str, List[dict]] = {}
    if ann_file.is_file():
        real_anns = json.loads(ann_file.read_text(encoding="utf-8"))
    if neg_dir.is_dir():
        for p in sorted(neg_dir.glob("*.jpg")):
            real_anns.setdefault(f"negatives/{p.name}", [])

    bg_dir = str(neg_dir) if (neg_dir.is_dir() and any(neg_dir.glob("*.jpg"))) else None

    synth_cfg = DatasetConfig(
        output_dir=str(out_root),
        num_train=num_synth_train,
        num_val=num_synth_val,
        num_test=num_synth_test,
        num_calibration=num_calibration,
        negative_ratio=negative_ratio,
        grain_level="mixed",
        camera_profile="gray_06x",
        bg_dir=bg_dir,
        real_bg_prob=0.45 if bg_dir else 0.0,
        calibrate_from=calibrate_from,
        seed=seed,
        save_preview_grid=False,
    )
    manifest = generate_dataset(synth_cfg)

    # Split real frames deterministically (stratified by positive vs negative)
    rng = np.random.default_rng(seed)
    pos_items: List[Tuple[Path, List[FlameInstance]]] = []
    neg_items: List[Tuple[Path, List[FlameInstance]]] = []

    for rel_key, raw_boxes in sorted(real_anns.items()):
        img_path = real_root / rel_key
        if not img_path.is_file():
            continue
        boxes = [
            FlameInstance(
                xmin=int(b["xmin"]),
                ymin=int(b["ymin"]),
                xmax=int(b["xmax"]),
                ymax=int(b["ymax"]),
                style="real_candle",
                class_name=b.get("class_name", "fire"),
            )
            for b in raw_boxes
        ]
        if boxes:
            pos_items.append((img_path, boxes))
        else:
            neg_items.append((img_path, []))

    def _split_list(items: List[Tuple[Path, List[FlameInstance]]]) -> Dict[str, List[Tuple[Path, List[FlameInstance]]]]:
        idx = np.arange(len(items))
        rng.shuffle(idx)
        shuffled = [items[i] for i in idx]
        n = len(shuffled)
        n_val = max(1, int(round(n * 0.15))) if n >= 5 else 0
        n_test = max(1, int(round(n * 0.15))) if n >= 6 else 0
        n_train = max(0, n - n_val - n_test)
        return {
            "train": shuffled[:n_train],
            "val": shuffled[n_train:n_train + n_val],
            "test": shuffled[n_train + n_val:],
        }

    pos_splits = _split_list(pos_items)
    neg_splits = _split_list(neg_items)

    ann_root = out_root / "annotations"
    calib_dir = out_root / "representative_calibration"
    class_to_id = {"fire": 0}
    real_preview_samples: List[Tuple[np.ndarray, List[FlameInstance], str]] = []
    real_calib_idx = num_calibration

    for split_name in ("train", "val", "test"):
        merged_real = pos_splits[split_name] + neg_splits[split_name]
        if not merged_real:
            continue

        coco_path = ann_root / f"coco_{split_name}.json"
        coco = json.loads(coco_path.read_text(encoding="utf-8"))
        next_img_id = (max((im["id"] for im in coco["images"]), default=0)) + 1
        next_ann_id = (max((a["id"] for a in coco["annotations"]), default=0)) + 1

        img_dir = out_root / "images" / split_name
        voc_dir = ann_root / "pascal_voc" / split_name
        yolo_dir = ann_root / "yolo" / split_name

        r_pos = 0
        r_neg = 0
        r_boxes = 0

        for idx, (src_path, boxes) in enumerate(merged_real):
            img = cv2.imread(str(src_path))
            if img is None:
                continue
            if img.shape[1] != config.CAMERA_WIDTH or img.shape[0] != config.CAMERA_HEIGHT:
                sx = config.CAMERA_WIDTH / float(img.shape[1])
                sy = config.CAMERA_HEIGHT / float(img.shape[0])
                img = cv2.resize(img, (config.CAMERA_WIDTH, config.CAMERA_HEIGHT))
                boxes = [
                    FlameInstance(
                        xmin=int(b.xmin * sx),
                        ymin=int(b.ymin * sy),
                        xmax=int(b.xmax * sx),
                        ymax=int(b.ymax * sy),
                        style=b.style,
                        class_name=b.class_name,
                    )
                    for b in boxes
                ]

            stem = f"{split_name}_real_{idx:05d}"
            filename = f"{stem}.jpg"
            cv2.imwrite(str(img_dir / filename), img, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
            _write_pascal_voc_xml(voc_dir / f"{stem}.xml", filename, config.CAMERA_WIDTH, config.CAMERA_HEIGHT, boxes)
            _write_yolo_txt(yolo_dir / f"{stem}.txt", config.CAMERA_WIDTH, config.CAMERA_HEIGHT, boxes, class_to_id)

            coco["images"].append({
                "id": next_img_id,
                "file_name": f"{split_name}/{filename}",
                "width": config.CAMERA_WIDTH,
                "height": config.CAMERA_HEIGHT,
            })
            if boxes:
                r_pos += 1
            else:
                r_neg += 1

            for b in boxes:
                coco["annotations"].append({
                    "id": next_ann_id,
                    "image_id": next_img_id,
                    "category_id": 1,
                    "bbox": [b.xmin, b.ymin, b.width, b.height],
                    "area": b.width * b.height,
                    "iscrowd": 0,
                })
                next_ann_id += 1
                r_boxes += 1
            next_img_id += 1

            if split_name == "train" and real_calib_idx < (num_calibration + 50):
                rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                res = cv2.resize(rgb, (config.MODEL_INPUT_WIDTH, config.MODEL_INPUT_HEIGHT))
                cv2.imwrite(str(calib_dir / f"calib_{real_calib_idx:04d}.jpg"), cv2.cvtColor(res, cv2.COLOR_RGB2BGR))
                real_calib_idx += 1

            if split_name == "train" and len(real_preview_samples) < 8:
                real_preview_samples.append((img, boxes, stem))

        coco_path.write_text(json.dumps(coco, indent=2), encoding="utf-8")
        split_stats = manifest["splits"][split_name]
        split_stats["images"] += r_pos + r_neg
        split_stats["positive_images"] += r_pos
        split_stats["negative_images"] += r_neg
        split_stats["total_boxes"] += r_boxes
        split_stats["real_images"] = r_pos + r_neg

    # Build combined preview_grid.jpg (synthetic + real samples side by side)
    synth_preview = []
    train_coco = json.loads((ann_root / "coco_train.json").read_text(encoding="utf-8"))
    anns_by_id: Dict[int, List[FlameInstance]] = {im["id"]: [] for im in train_coco["images"]}
    for a in train_coco["annotations"]:
        x, y, bw, bh = a["bbox"]
        anns_by_id[a["image_id"]].append(FlameInstance(x, y, x + bw, y + bh, "mixed"))
    synth_imgs = [im for im in train_coco["images"] if "_real_" not in im["file_name"]]
    for im in synth_imgs[::max(1, len(synth_imgs) // 8)][:8]:
        mat = cv2.imread(str(out_root / "images" / im["file_name"]))
        if mat is not None:
            synth_preview.append((mat, anns_by_id[im["id"]], Path(im["file_name"]).stem))
    combined_preview = real_preview_samples[:8] + synth_preview[:8]
    if combined_preview:
        cv2.imwrite(str(out_root / "preview_grid.jpg"), _build_preview_grid(combined_preview))

    manifest["real_positive_images"] = len(pos_items)
    manifest["real_negative_images"] = len(neg_items)
    manifest["calibration_samples"] = len(list(calib_dir.glob("calib_*.jpg")))
    (out_root / "dataset_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    if create_zip:
        zip_path = out_root.parent / f"{out_root.name}.zip"
        with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
            for f in sorted(out_root.rglob("*")):
                if f.is_file():
                    zf.write(f, arcname=f"{out_root.name}/{f.relative_to(out_root)}")
        manifest["zip_path"] = str(zip_path)

    return manifest


# =============================================================================
# CLI Entrypoint
# =============================================================================

def main(argv: Optional[Sequence[str]] = None) -> None:
    parser = argparse.ArgumentParser(description="Capture real 0.6x webcam candle data and mix with synthetic data.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    for cmd_name, default_count in (("capture-negatives", 80), ("capture-candle", 150)):
        p = sub.add_parser(cmd_name)
        p.add_argument("--real-dir", default=DEFAULT_REAL_DIR)
        p.add_argument("--count", type=int, default=default_count)
        p.add_argument("--interval", type=float, default=0.35)
        p.add_argument("--min-diff", type=float, default=1.8)
        p.add_argument("--source", choices=("pi", "local"), default="pi")
        p.add_argument("--pi-url", default=DEFAULT_PI_URL)
        p.add_argument("--device", type=int, default=0)
        p.add_argument("--headless", action="store_true")

    p_lbl = sub.add_parser("label-candle")
    p_lbl.add_argument("--real-dir", default=DEFAULT_REAL_DIR)
    p_lbl.add_argument("--auto-accept", action="store_true")

    p_mix = sub.add_parser("build-mixed")
    p_mix.add_argument("--real-dir", default=DEFAULT_REAL_DIR)
    p_mix.add_argument("--output-dir", default=DEFAULT_MIXED_DIR)
    p_mix.add_argument("--num-synth-train", type=int, default=1200)
    p_mix.add_argument("--num-synth-val", type=int, default=180)
    p_mix.add_argument("--num-synth-test", type=int, default=180)
    p_mix.add_argument("--num-calibration", type=int, default=150)
    p_mix.add_argument("--calibrate-from", default=None)
    p_mix.add_argument("--seed", type=int, default=42)
    p_mix.add_argument("--zip", action="store_true")

    args = parser.parse_args(argv)

    if args.cmd == "capture-negatives":
        capture_frames(
            mode="negative",
            out_dir=os.path.join(args.real_dir, "negatives"),
            count=args.count,
            interval=args.interval,
            min_diff=args.min_diff,
            source=args.source,
            pi_url=args.pi_url,
            device=args.device,
            headless=args.headless,
        )
    elif args.cmd == "capture-candle":
        capture_frames(
            mode="candle",
            out_dir=os.path.join(args.real_dir, "candle_raw"),
            count=args.count,
            interval=args.interval,
            min_diff=args.min_diff,
            source=args.source,
            pi_url=args.pi_url,
            device=args.device,
            headless=args.headless,
        )
    elif args.cmd == "label-candle":
        label_candle_frames(real_dir=args.real_dir, auto_accept=args.auto_accept)
    elif args.cmd == "build-mixed":
        manifest = build_mixed_dataset(
            real_dir=args.real_dir,
            output_dir=args.output_dir,
            num_synth_train=args.num_synth_train,
            num_synth_val=args.num_synth_val,
            num_synth_test=args.num_synth_test,
            num_calibration=args.num_calibration,
            calibrate_from=args.calibrate_from,
            seed=args.seed,
            create_zip=args.zip,
        )
        print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
