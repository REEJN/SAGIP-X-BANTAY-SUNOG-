"""
BANTAY-SUNOG Raspberry Pi 3B Telemetry, Camera & UART Bridge Service
=====================================================================
Runs on Raspberry Pi 3B (192.168.137.200).
- Opens hardware UART /dev/serial0 (connected to ESP32 RX/TX pins) at 115200 baud
- Gathers real Pi system metrics (CPU, thermal sensor temp, RAM)
- Serves a lightweight TCP stream server on port 8888 for the laptop dashboard
- Acquires real-time frames from physical USB webcam (/dev/video0) at 640x360
- Runs Vision AI / HSV flame detector with bounding box targeting
- Serves high-speed MJPEG video stream on port 5000 (/video_feed)
- Enables bidirectional communication: ESP32 <-> Pi <-> Wi-Fi <-> Laptop Dashboard
"""

import asyncio
from collections import deque
import json
import logging
import os
import sys
import threading
import time
from typing import Optional, Set, Tuple

# Suppress flask / werkzeug verbose request logs
logging.getLogger("werkzeug").setLevel(logging.ERROR)

# Ensure parent path is in sys.path
_CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
_PARENT_DIR = os.path.dirname(_CURRENT_DIR)
for p in [_CURRENT_DIR, _PARENT_DIR]:
    if p not in sys.path:
        sys.path.insert(0, p)

try:
    import cv2
except ImportError:
    cv2 = None

try:
    from flask import Flask, Response, jsonify, request, send_from_directory
    _HAS_FLASK = True
except ImportError:
    _HAS_FLASK = False

try:
    import serial
except ImportError:
    serial = None

# Optional fire detector import
detector_lock = threading.Lock()
fire_detector = None
confirmation_tracker = None
DETECTOR_LABELS = {
    "hsv_fallback": "HSV_Fallback",
    "tflite": "INT8_TFLite_SSD_MobileNet_V2",
}
_requested_detector = os.environ.get("BANTAY_DETECTOR", "hsv_fallback")
if _requested_detector not in DETECTOR_LABELS:
    _requested_detector = "hsv_fallback"
_fallback_reason: Optional[str] = None
try:
    from bantay_sunog import config
    from bantay_sunog.detection.model_loader import load_model
    from bantay_sunog.detection.fire_detector import FireDetector
    from bantay_sunog.detection.confirmation import ConfirmationTracker
    model_info = load_model(_requested_detector)
    fire_detector = FireDetector(model_info)
    confirmation_tracker = ConfirmationTracker()
    _fallback_reason = model_info.get("fallback_reason")
    print(f"[Vision AI] Loaded {DETECTOR_LABELS.get(model_info['backend'], model_info['backend'])} fire detector.")
except Exception as e:
    print(f"[Vision AI] Running without detector model: {e}")

UART_PORT = os.environ.get("BANTAY_UART_PORT", "/dev/serial0")
UART_BAUD = int(os.environ.get("BANTAY_UART_BAUD", "115200"))
TCP_PORT = int(os.environ.get("BANTAY_TCP_PORT", "8888"))
VIDEO_PORT = int(os.environ.get("BANTAY_VIDEO_PORT", "5000"))

connected_clients: Set[asyncio.StreamWriter] = set()
ser_conn = None
serial_write_lock = threading.Lock()
last_esp_packet_time = 0.0
latest_telemetry = {}
recent_logs = deque(maxlen=40)
_STATIC_DIR = os.path.join(_CURRENT_DIR, "static")

CAMERA_CAL_PATH = os.path.join(_CURRENT_DIR, "camera_calibration.json")
DEFAULT_CAMERA_CAL = {
    "opt_center_x": 0.50,
    "opt_center_y": 0.50,
    "invert_x": False,
    "tilt_invert": False,
    "tilt_home": 100,
    "tilt_min": 55,
    "tilt_max": 135,
}
camera_cal_lock = threading.Lock()
camera_cal = dict(DEFAULT_CAMERA_CAL)
esp32_cal_data = {}
_esp32_has_native_tilt_cal: Optional[bool] = None


def _clamp_float(val, lo: float, hi: float, default: float) -> float:
    try:
        num = float(val)
    except (TypeError, ValueError):
        return default
    return max(lo, min(hi, num))


def _load_camera_calibration() -> None:
    if not os.path.exists(CAMERA_CAL_PATH):
        return
    try:
        with open(CAMERA_CAL_PATH, "r", encoding="utf-8") as f:
            raw = json.load(f)
        if isinstance(raw, dict):
            with camera_cal_lock:
                camera_cal["opt_center_x"] = round(_clamp_float(raw.get("opt_center_x"), 0.20, 0.80, 0.50), 3)
                camera_cal["opt_center_y"] = round(_clamp_float(raw.get("opt_center_y"), 0.20, 0.80, 0.50), 3)
                camera_cal["invert_x"] = bool(raw.get("invert_x", False))
                camera_cal["tilt_invert"] = bool(raw.get("tilt_invert", False))
                camera_cal["tilt_home"] = int(round(_clamp_float(raw.get("tilt_home"), 20, 165, 100)))
                camera_cal["tilt_min"] = int(round(_clamp_float(raw.get("tilt_min"), 20, 165, 55)))
                camera_cal["tilt_max"] = int(round(_clamp_float(raw.get("tilt_max"), 20, 165, 135)))
    except Exception as exc:
        print(f"[CAL] Failed to load {CAMERA_CAL_PATH}: {exc}")


def _save_camera_calibration() -> None:
    try:
        with camera_cal_lock:
            snap = dict(camera_cal)
        with open(CAMERA_CAL_PATH, "w", encoding="utf-8") as f:
            json.dump(snap, f, indent=2)
    except Exception as exc:
        print(f"[CAL] Failed to save {CAMERA_CAL_PATH}: {exc}")


_load_camera_calibration()


def get_camera_calibration_state() -> dict:
    with camera_cal_lock:
        cal_snap = dict(camera_cal)
        native_cal = _esp32_has_native_tilt_cal
        esp_snap = dict(esp32_cal_data)
    return {
        "ok": True,
        **cal_snap,
        "esp32_native_tilt_cal": native_cal,
        "esp32_cal": esp_snap,
    }


def map_target_for_esp32(x_cam: float, y_cam: float) -> Tuple[float, float]:
    """Map raw normalized camera coordinates into ESP32 servo/yaw coordinates without double inversion."""
    with camera_cal_lock:
        opt_x = float(camera_cal.get("opt_center_x", 0.50))
        opt_y = float(camera_cal.get("opt_center_y", 0.50))
        inv_x = bool(camera_cal.get("invert_x", False))
        inv_tilt = bool(camera_cal.get("tilt_invert", False))
        native_cal = _esp32_has_native_tilt_cal is True

    x_err = float(x_cam) - opt_x
    if inv_x:
        x_err = -x_err
    x_tx = max(0.0, min(1.0, 0.50 + x_err))

    if native_cal:
        # Updated ESP32 firmware applies opt_center_y and tilt_invert natively in NVS.
        y_tx = max(0.0, min(1.0, float(y_cam)))
    else:
        # Legacy ESP32 firmware computes angleDelta = round(-(targetY - 0.50) * 10), while
        # physical servo angle increases downward and decreases upward; invert sign unless flipped.
        y_err = float(y_cam) - opt_y
        if not inv_tilt:
            y_err = -y_err
        y_tx = max(0.0, min(1.0, 0.50 + y_err))

    return round(x_tx, 3), round(y_tx, 3)


def update_camera_calibration(payload: dict) -> dict:
    """Persist camera optical-center/polarity calibration and sync relevant keys to ESP32 NVS."""
    if not isinstance(payload, dict):
        return {"ok": False, "error": "Invalid calibration payload"}

    with camera_cal_lock:
        if "opt_center_x" in payload:
            camera_cal["opt_center_x"] = round(_clamp_float(payload["opt_center_x"], 0.20, 0.80, camera_cal["opt_center_x"]), 3)
        if "opt_center_y" in payload:
            camera_cal["opt_center_y"] = round(_clamp_float(payload["opt_center_y"], 0.20, 0.80, camera_cal["opt_center_y"]), 3)
        if "invert_x" in payload:
            camera_cal["invert_x"] = bool(payload["invert_x"])
        if "tilt_invert" in payload:
            camera_cal["tilt_invert"] = bool(payload["tilt_invert"])
        if "tilt_home" in payload:
            camera_cal["tilt_home"] = int(round(_clamp_float(payload["tilt_home"], 20, 165, camera_cal["tilt_home"])))
        if "tilt_min" in payload:
            camera_cal["tilt_min"] = int(round(_clamp_float(payload["tilt_min"], 20, 165, camera_cal["tilt_min"])))
        if "tilt_max" in payload:
            camera_cal["tilt_max"] = int(round(_clamp_float(payload["tilt_max"], 20, 165, camera_cal["tilt_max"])))
        cal_snap = dict(camera_cal)
        native_cal = _esp32_has_native_tilt_cal is True

    _save_camera_calibration()

    if ser_conn and getattr(ser_conn, "is_open", False):
        save_flash = bool(payload.get("save_flash", True))
        staged_any = False
        if "tilt_home" in payload:
            send_esp32_command(f"cal stage tilt_home {cal_snap['tilt_home']}")
            staged_any = True
        if native_cal:
            if "tilt_min" in payload:
                send_esp32_command(f"cal stage tilt_min {cal_snap['tilt_min']}")
                staged_any = True
            if "tilt_max" in payload:
                send_esp32_command(f"cal stage tilt_max {cal_snap['tilt_max']}")
                staged_any = True
            if "opt_center_y" in payload:
                send_esp32_command(f"cal stage opt_center_y {cal_snap['opt_center_y']}")
                staged_any = True
            if "tilt_invert" in payload:
                send_esp32_command(f"cal stage tilt_invert {1 if cal_snap['tilt_invert'] else 0}")
                staged_any = True
        if staged_any and save_flash:
            send_esp32_command("cal save")

    return get_camera_calibration_state()


def send_esp32_command(cmd_str: str) -> Tuple[bool, str]:
    """Thread-safe dispatch of a command string (plus FSM aliases) to the ESP32 UART."""
    clean_cmd = (cmd_str or "").strip()
    if not clean_cmd or "\n" in clean_cmd or "\r" in clean_cmd or len(clean_cmd) > 128:
        return False, "Invalid command string"
    if not ser_conn or not getattr(ser_conn, "is_open", False):
        return False, "ESP32 UART port is not connected"

    try:
        with serial_write_lock:
            ser_conn.write((clean_cmd + "\n").encode("utf-8"))
            low = clean_cmd.lower()
            if low in ("start", "patrol"):
                ser_conn.write(b"START_PATROL\n")
            elif low in ("pause", "idle", "stop"):
                ser_conn.write(b"PAUSE\n")
            elif low in ("handshake", "ready"):
                ser_conn.write(b"PI_READY\n")
            ser_conn.flush()
        recent_logs.append(f"[TX] {clean_cmd}")
        return True, "Dispatched"
    except Exception as write_err:
        return False, str(write_err)

# -----------------------------------------------------------------------------
# Video Streaming & Camera State (10 FPS Optimized Pacing)
# -----------------------------------------------------------------------------
CAMERA_FPS = int(os.environ.get("BANTAY_CAMERA_FPS", "10"))
FRAME_INTERVAL = 1.0 / max(1, CAMERA_FPS)

latest_jpeg_frame: Optional[bytes] = None
latest_clean_jpeg_frame: Optional[bytes] = None
frame_id: int = 0
frame_cond = threading.Condition()

camera_status = {
    "connected": False,
    "fps": 0.0,
    "target_fps": CAMERA_FPS,
    "device": "/dev/video0",
    "resolution": "640x360",
    "format": "MJPG",
    "flame_detected": False,
    "target": None,
    "backend": DETECTOR_LABELS.get(fire_detector._backend, "HSV_Fallback") if fire_detector else "HSV_Fallback",
    "backend_id": fire_detector._backend if fire_detector else "hsv_fallback",
    "requested_backend": _requested_detector,
    "fallback_reason": _fallback_reason,
}


def get_detector_state() -> dict:
    """Return active detection system state and available options."""
    return {
        "ok": True,
        "backend_id": camera_status.get("backend_id", "hsv_fallback"),
        "backend": camera_status.get("backend", "HSV_Fallback"),
        "requested_backend": camera_status.get("requested_backend", "hsv_fallback"),
        "fallback_reason": camera_status.get("fallback_reason"),
        "options": [
            {"id": "hsv_fallback", "label": "Old (HSV Color Detection)"},
            {"id": "tflite", "label": "INT8 TFLite SSD MobileNet V2"},
        ],
    }


def switch_detector_backend(requested: str) -> dict:
    """Switch active fire detection backend cleanly at runtime."""
    global fire_detector, confirmation_tracker, _requested_detector, _fallback_reason
    clean = (requested or "").strip().lower()
    if clean not in DETECTOR_LABELS:
        return {"ok": False, "error": f"Unsupported detector backend: {requested}"}

    try:
        from bantay_sunog.detection.model_loader import load_model
        from bantay_sunog.detection.fire_detector import FireDetector
        from bantay_sunog.detection.confirmation import ConfirmationTracker

        new_info = load_model(clean)
        new_detector = FireDetector(new_info)
        new_tracker = ConfirmationTracker()
        actual_id = new_info["backend"]
        fallback = new_info.get("fallback_reason")
        label = DETECTOR_LABELS.get(actual_id, actual_id)

        with detector_lock:
            fire_detector = new_detector
            confirmation_tracker = new_tracker
            _requested_detector = clean
            _fallback_reason = fallback
            camera_status["backend_id"] = actual_id
            camera_status["backend"] = label
            camera_status["requested_backend"] = clean
            camera_status["fallback_reason"] = fallback
            camera_status["flame_detected"] = False
            camera_status["target"] = None

        if ser_conn and getattr(ser_conn, "is_open", False):
            try:
                with serial_write_lock:
                    ser_conn.write(b'{"event":"NO_FIRE"}\n')
                    ser_conn.flush()
            except Exception:
                pass

        msg = f"[Vision AI] Detector -> {label}"
        if fallback:
            msg += f" (Fallback: {fallback})"
        recent_logs.append(msg)
        print(msg)
        return get_detector_state()
    except Exception as exc:
        return {"ok": False, "error": str(exc)}


def get_pi_metrics():
    metrics = {"cpu": "--", "temp": "--", "ram": "--"}
    try:
        import psutil
        metrics["cpu"] = f"{psutil.cpu_percent(interval=None):.1f}%"
        mem = psutil.virtual_memory()
        metrics["ram"] = f"{int(mem.used / 1048576)}MB / {int(mem.total / 1048576)}MB"
    except Exception:
        pass

    thermal_path = "/sys/class/thermal/thermal_zone0/temp"
    if os.path.exists(thermal_path):
        try:
            with open(thermal_path, "r") as f:
                c = int(f.read().strip()) / 1000.0
                metrics["temp"] = f"{c:.1f}°C"
        except Exception:
            pass
    return metrics


async def broadcast_to_clients(data_str: str):
    if not connected_clients:
        return
    payload = (data_str.strip() + "\n").encode("utf-8")
    dead = []
    for writer in list(connected_clients):
        try:
            writer.write(payload)
            await writer.drain()
        except Exception:
            dead.append(writer)
    for d in dead:
        connected_clients.discard(d)


def _build_color_matrix(sat_mult=1.65, contrast=1.18, brightness=12):
    """Precompute 3x4 BGR affine matrix for fast single-pass saturation/contrast boost."""
    import numpy as np
    wb, wg, wr = 0.114, 0.587, 0.299
    c = 1.0 - sat_mult
    return np.array([
        [contrast * (sat_mult + c * wb), contrast * (c * wg),            contrast * (c * wr),            brightness],
        [contrast * (c * wb),            contrast * (sat_mult + c * wg), contrast * (c * wr),            brightness],
        [contrast * (c * wb),            contrast * (c * wg),            contrast * (sat_mult + c * wr), brightness],
    ], dtype=np.float32)


_COLOR_ENHANCE_MATRIX = _build_color_matrix() if cv2 is not None else None


def enhance_frame_color(frame, sat_mult=1.65, contrast=1.18, brightness=12):
    """Single-pass BGR color & contrast enhancement (~0.5ms, avoids heavy HSV conversion)."""
    if cv2 is None or _COLOR_ENHANCE_MATRIX is None:
        return frame
    try:
        return cv2.transform(frame, _COLOR_ENHANCE_MATRIX)
    except Exception:
        return frame


def camera_capture_worker():
    """Continuously captures frames from USB webcam at stable 10 FPS with zero glitching or tearing."""
    global latest_jpeg_frame, latest_clean_jpeg_frame, frame_id, camera_status
    if cv2 is None:
        print("[CAM] OpenCV not installed, camera capture disabled.")
        return

    print(f"[CAM] Starting background USB webcam acquisition worker (Target: {CAMERA_FPS} FPS)...")
    cap = None
    frame_count = 0
    fps_start = time.time()

    while True:
        try:
            loop_start = time.time()

            # 1. Open camera if not opened
            if cap is None or not cap.isOpened():
                camera_status["connected"] = False
                for dev in ["/dev/video0", 0, "/dev/video1", 1]:
                    # Try YUYV first to eliminate Generalplus corrupt JPEG padding bytes, fallback to MJPG
                    for fmt in ["YUYV", "MJPG"]:
                        try:
                            c = cv2.VideoCapture(dev, cv2.CAP_V4L2)
                            if c.isOpened():
                                c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fmt))
                                c.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                                c.set(cv2.CAP_PROP_FRAME_HEIGHT, 360)
                                c.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
                                c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                                try:
                                    c.set(cv2.CAP_PROP_CONTRAST, 36)
                                    c.set(cv2.CAP_PROP_BRIGHTNESS, 28)
                                    c.set(cv2.CAP_PROP_HUE, 16)
                                except Exception:
                                    pass
                                test_ret, _ = c.read()
                                if test_ret:
                                    cap = c
                                    camera_status["connected"] = True
                                    camera_status["device"] = str(dev)
                                    camera_status["resolution"] = "640x360"
                                    camera_status["format"] = fmt
                                    print(f"[CAM] Successfully opened USB webcam on {dev} at 640x360 ({fmt} @ {CAMERA_FPS} FPS)")
                                    break
                                else:
                                    c.release()
                        except Exception:
                            continue
                    if cap and cap.isOpened():
                        break

                if cap is None or not cap.isOpened():
                    time.sleep(2.0)
                    continue

            # 2. Read frame
            ret, frame = cap.read()
            if not ret or frame is None:
                camera_status["connected"] = False
                try:
                    cap.release()
                except Exception:
                    pass
                cap = None
                time.sleep(1.0)
                continue

            # 2b. Enhance frame color (boost saturation, contrast, and warmth)
            frame = enhance_frame_color(frame)

            # Save clean unannotated frame for dataset capture (before detection overlays)
            clean_ok, clean_buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
            if clean_ok:
                with frame_cond:
                    latest_clean_jpeg_frame = clean_buf.tobytes()

            # 3. FPS calculation
            frame_count += 1
            elapsed = time.time() - fps_start
            if elapsed >= 1.0:
                camera_status["fps"] = round(frame_count / elapsed, 1)
                frame_count = 0
                fps_start = time.time()

            # 4. Fire Detection (if model loaded)
            best_target = None
            with detector_lock:
                det_ref = fire_detector
                trk_ref = confirmation_tracker
            if det_ref is not None:
                try:
                    detections = det_ref.detect(frame)
                    live_det = max(detections, key=lambda d: d.confidence) if detections else None
                    if trk_ref is not None:
                        state, _, best_det = trk_ref.update(detections)
                        is_confirmed = (state == config.DetectionState.FIRE_CONFIRMED)
                        if is_confirmed and live_det is not None:
                            x_cam = round(live_det.normalized_x, 3)
                            y_cam = round(live_det.normalized_y, 3)
                            x_tx, y_tx = map_target_for_esp32(live_det.normalized_x, live_det.normalized_y)
                            best_target = {
                                "x": x_cam,
                                "y": y_cam,
                                "tx_x": x_tx,
                                "tx_y": y_tx,
                                "confidence": round(live_det.confidence, 2),
                                "bbox": [live_det.x, live_det.y, live_det.width, live_det.height],
                                "confirmed": True,
                                "holding": False,
                            }
                            camera_status["flame_detected"] = True
                            camera_status["target"] = best_target

                            # Forward live confirmed target to ESP32 using calibrated optical/servo mapping
                            if ser_conn and ser_conn.is_open:
                                try:
                                    target_pkt = json.dumps({
                                        "event": "FIRE_CONFIRMED",
                                        "confidence": best_target["confidence"],
                                        "x": x_tx,
                                        "y": y_tx,
                                        "bbox": best_target["bbox"]
                                    }) + "\n"
                                    with serial_write_lock:
                                        ser_conn.write(target_pkt.encode("utf-8"))
                                        ser_conn.flush()
                                except Exception:
                                    pass
                        elif is_confirmed and best_det is not None:
                            # Flame flickered out briefly inside FIRE_LOSS_TIMEOUT: hold lock cleanly instead of
                            # re-sending stale off-center coordinates at 10 Hz (which ratchets servo to end-stop).
                            x_tx, y_tx = map_target_for_esp32(best_det.normalized_x, best_det.normalized_y)
                            best_target = {
                                "x": round(best_det.normalized_x, 3),
                                "y": round(best_det.normalized_y, 3),
                                "tx_x": x_tx,
                                "tx_y": y_tx,
                                "confidence": round(best_det.confidence, 2),
                                "bbox": [best_det.x, best_det.y, best_det.width, best_det.height],
                                "confirmed": True,
                                "holding": True,
                            }
                            camera_status["flame_detected"] = True
                            camera_status["target"] = best_target
                            if ser_conn and ser_conn.is_open:
                                with camera_cal_lock:
                                    native_cal = _esp32_has_native_tilt_cal is True
                                if native_cal:
                                    try:
                                        hold_pkt = json.dumps({
                                            "event": "FIRE_HOLD",
                                            "confidence": best_target["confidence"],
                                            "x": x_tx,
                                            "y": y_tx,
                                        }) + "\n"
                                        with serial_write_lock:
                                            ser_conn.write(hold_pkt.encode("utf-8"))
                                            ser_conn.flush()
                                    except Exception:
                                        pass
                        else:
                            was_detected = camera_status.get("flame_detected", False)
                            camera_status["flame_detected"] = False
                            camera_status["target"] = None
                            if was_detected and ser_conn and ser_conn.is_open:
                                lost_evt = "FIRE_LOST" if state == config.DetectionState.FIRE_LOST else "NO_FIRE"
                                try:
                                    with serial_write_lock:
                                        ser_conn.write((json.dumps({"event": lost_evt}) + "\n").encode("utf-8"))
                                        ser_conn.flush()
                                except Exception:
                                    pass
                except Exception as det_err:
                    print(f"[VISION ERR] {det_err}")

            # 5. Draw detection overlay & calibrated optical reticle onto live frame
            with camera_cal_lock:
                ret_x = int(round(camera_cal["opt_center_x"] * frame.shape[1]))
                ret_y = int(round(camera_cal["opt_center_y"] * frame.shape[0]))
            cv2.drawMarker(frame, (ret_x, ret_y), (255, 220, 0), cv2.MARKER_CROSS, 18, 1)

            if best_target and best_target.get("confirmed") and "bbox" in best_target:
                bx, by, bw, bh = best_target["bbox"]
                is_holding = bool(best_target.get("holding"))
                box_color = (0, 165, 255) if is_holding else (0, 0, 255)
                cv2.rectangle(frame, (bx, by), (bx + bw, by + bh), box_color, 2)
                tag = (
                    f"HOLD {int(best_target['confidence'] * 100)}%"
                    if is_holding else
                    f"FLAME {int(best_target['confidence'] * 100)}%"
                )
                cv2.putText(frame, tag, (bx, max(18, by - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_color, 2)
                cx = bx + bw // 2
                cy = by + bh // 2
                cv2.drawMarker(frame, (cx, cy), box_color, cv2.MARKER_CROSS, 16, 1)

            # 6. Compress to JPEG with optimized quality 70 (crystal clear, low bandwidth)
            encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 70]
            success, buffer = cv2.imencode(".jpg", frame, encode_param)
            if success:
                with frame_cond:
                    latest_jpeg_frame = buffer.tobytes()
                    frame_id += 1
                    frame_cond.notify_all()

            # 7. Sleep to lock FPS cleanly at target rate (drastically reduces CPU load & tearing)
            work_time = time.time() - loop_start
            sleep_time = max(0.01, FRAME_INTERVAL - work_time)
            time.sleep(sleep_time)

        except Exception as e:
            time.sleep(1.0)


def create_flask_app():
    """Create Flask application for MJPEG video streaming and mobile command UI."""
    app = Flask("bantay_video_stream")

    @app.route("/")
    def index():
        return (
            "<h2>BANTAY-SUNOG Pi Bridge Online</h2>"
            "<p><a href='/commands'>Open Mobile Command Console (/commands)</a></p>"
            f"<p><a href='/video_feed'>MJPEG Stream (/video_feed @ {CAMERA_FPS} FPS)</a></p>"
        )

    @app.route("/commands")
    def commands_page():
        return send_from_directory(_STATIC_DIR, "commands.html")

    @app.route("/manifest.webmanifest")
    def webmanifest():
        return send_from_directory(_STATIC_DIR, "manifest.webmanifest", mimetype="application/manifest+json")

    @app.route("/icon.svg")
    def app_icon():
        svg = (
            "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 128 128'>"
            "<rect width='128' height='128' rx='26' fill='#0b111b'/>"
            "<circle cx='64' cy='64' r='44' fill='#e63946'/>"
            "<path d='M64 28c14 14 20 26 20 38a20 20 0 1 1-40 0c0-8 4-17 10-24 1 7 5 11 10 11-2-9 0-18 0-25z' fill='#fff'/>"
            "</svg>"
        )
        return Response(svg, mimetype="image/svg+xml")

    @app.route("/video_feed")
    def video_feed():
        def generate():
            last_id = -1
            while True:
                with frame_cond:
                    if frame_id == last_id:
                        frame_cond.wait(timeout=0.25)
                    jpeg = latest_jpeg_frame
                    curr_id = frame_id

                if jpeg is not None and curr_id != last_id:
                    last_id = curr_id
                    header = (
                        f"--frame\r\n"
                        f"Content-Type: image/jpeg\r\n"
                        f"Content-Length: {len(jpeg)}\r\n\r\n"
                    ).encode("ascii")
                    yield header + jpeg + b"\r\n"
                else:
                    time.sleep(0.01)

        response = Response(generate(), mimetype="multipart/x-mixed-replace; boundary=frame")
        response.headers["Access-Control-Allow-Origin"] = "*"
        response.headers["Cache-Control"] = "no-cache, no-store, must-revalidate"
        response.headers["Pragma"] = "no-cache"
        response.headers["Expires"] = "0"
        return response

    @app.route("/snapshot")
    def snapshot():
        with frame_cond:
            jpeg = latest_jpeg_frame
        if jpeg is not None:
            response = Response(jpeg, mimetype="image/jpeg")
            response.headers["Access-Control-Allow-Origin"] = "*"
            return response
        return ("No frame captured yet", 404)

    @app.route("/snapshot_clean")
    def snapshot_clean():
        with frame_cond:
            jpeg = latest_clean_jpeg_frame
        if jpeg is not None:
            response = Response(jpeg, mimetype="image/jpeg")
            response.headers["Access-Control-Allow-Origin"] = "*"
            return response
        return ("No frame captured yet", 404)

    @app.route("/api/status")
    def api_status():
        data = {
            "camera": camera_status,
            "metrics": get_pi_metrics()
        }
        response = jsonify(data)
        response.headers["Access-Control-Allow-Origin"] = "*"
        return response

    @app.route("/api/telemetry")
    def api_telemetry():
        now = time.time()
        esp_alive = bool(ser_conn and getattr(ser_conn, "is_open", False) and (now - last_esp_packet_time < 3.0))
        data = {
            "esp_alive": esp_alive,
            "telemetry": latest_telemetry,
            "camera": {
                "connected": camera_status.get("connected", False),
                "flame_detected": camera_status.get("flame_detected", False),
                "fps": camera_status.get("fps", 0.0),
                "backend": camera_status.get("backend", "HSV_Fallback"),
                "backend_id": camera_status.get("backend_id", "hsv_fallback"),
                "requested_backend": camera_status.get("requested_backend", "hsv_fallback"),
                "fallback_reason": camera_status.get("fallback_reason"),
            },
            "pi_metrics": get_pi_metrics(),
            "logs": list(recent_logs),
        }
        response = jsonify(data)
        response.headers["Access-Control-Allow-Origin"] = "*"
        response.headers["Cache-Control"] = "no-store"
        return response

    @app.route("/api/command", methods=["POST", "OPTIONS"])
    def api_command():
        if request.method == "OPTIONS":
            resp = Response("", status=204)
            resp.headers["Access-Control-Allow-Origin"] = "*"
            resp.headers["Access-Control-Allow-Headers"] = "Content-Type"
            resp.headers["Access-Control-Allow-Methods"] = "POST, OPTIONS"
            return resp
        payload = request.get_json(silent=True) or {}
        cmd_str = str(payload.get("cmd", "")).strip()
        ok, msg = send_esp32_command(cmd_str)
        status_code = 200 if ok else (400 if "Invalid" in msg else 503)
        resp = jsonify({"ok": ok, "cmd": cmd_str, "message": msg if ok else None, "error": None if ok else msg})
        resp.status_code = status_code
        resp.headers["Access-Control-Allow-Origin"] = "*"
        return resp

    @app.route("/api/detector", methods=["GET", "POST", "OPTIONS"])
    def api_detector():
        if request.method == "OPTIONS":
            resp = Response("", status=204)
            resp.headers["Access-Control-Allow-Origin"] = "*"
            resp.headers["Access-Control-Allow-Headers"] = "Content-Type"
            resp.headers["Access-Control-Allow-Methods"] = "GET, POST, OPTIONS"
            return resp
        if request.method == "GET":
            resp = jsonify(get_detector_state())
            resp.headers["Access-Control-Allow-Origin"] = "*"
            resp.headers["Cache-Control"] = "no-store"
            return resp
        payload = request.get_json(silent=True) or {}
        res = switch_detector_backend(str(payload.get("backend", "")))
        resp = jsonify(res)
        resp.status_code = 200 if res.get("ok") else 400
        resp.headers["Access-Control-Allow-Origin"] = "*"
        return resp

    @app.route("/api/camera_cal", methods=["GET", "POST", "OPTIONS"])
    def api_camera_cal():
        if request.method == "OPTIONS":
            resp = Response("", status=204)
            resp.headers["Access-Control-Allow-Origin"] = "*"
            resp.headers["Access-Control-Allow-Headers"] = "Content-Type"
            resp.headers["Access-Control-Allow-Methods"] = "GET, POST, OPTIONS"
            return resp
        if request.method == "GET":
            resp = jsonify(get_camera_calibration_state())
            resp.headers["Access-Control-Allow-Origin"] = "*"
            resp.headers["Cache-Control"] = "no-store"
            return resp
        payload = request.get_json(silent=True) or {}
        res = update_camera_calibration(payload)
        resp = jsonify(res)
        resp.status_code = 200 if res.get("ok") else 400
        resp.headers["Access-Control-Allow-Origin"] = "*"
        return resp

    return app


async def uart_reader_task():
    global ser_conn, last_esp_packet_time, _esp32_has_native_tilt_cal
    print(f"[UART] Opening {UART_PORT} at {UART_BAUD} baud...")
    while True:
        try:
            if ser_conn is None or not ser_conn.is_open:
                ser_conn = serial.Serial(UART_PORT, UART_BAUD, timeout=1.0)
                ser_conn.reset_input_buffer()
                print(f"[UART] Connected to physical ESP32 on {UART_PORT}!")
                log_pkt = json.dumps({
                    "type": "PI_LOG",
                    "data": {
                        "source": "UART",
                        "level": "INFO",
                        "message": f"Connected to ESP32 on {UART_PORT} at {UART_BAUD} baud (Pins 8/10 TX/RX)",
                        "timestamp": time.time()
                    }
                })
                await broadcast_to_clients(log_pkt)

                # Dispatch PI_READY handshake packet & query ESP32 NVS capability
                handshake_pkt = json.dumps({
                    "type": "PI_READY",
                    "status": "OK",
                    "camera": camera_status["connected"],
                    "fps": CAMERA_FPS,
                    "model": camera_status.get("backend", "HSV_Fallback")
                }) + "\n"
                with serial_write_lock:
                    ser_conn.write(handshake_pkt.encode("utf-8"))
                    ser_conn.write(b"cal get\n")
                    ser_conn.flush()
                print("[UART] Transmitted initial PI_READY handshake & calibration query to ESP32.")

            loop = asyncio.get_running_loop()
            line = await loop.run_in_executor(None, ser_conn.readline)
            if line:
                decoded = line.decode("utf-8", errors="replace").strip()
                if decoded:
                    last_esp_packet_time = time.time()

                    # Answer ESP32 boot beacon if it's waiting for Pi boot completion
                    if "WAITING_FOR_PI" in decoded or "ESP32_BOOT" in decoded:
                        print("[HANDSHAKE] ESP32 boot beacon detected. Answering with PI_READY...")
                        hs_reply = json.dumps({
                            "type": "PI_READY",
                            "status": "OK",
                            "camera": camera_status["connected"],
                            "fps": CAMERA_FPS,
                            "model": camera_status.get("backend", "HSV_Fallback")
                        }) + "\n"
                        with serial_write_lock:
                            ser_conn.write(hs_reply.encode("utf-8"))
                            ser_conn.write(b"cal get\n")
                            ser_conn.flush()

                    if decoded.startswith("{") and decoded.endswith("}"):
                        try:
                            pkt = json.loads(decoded)
                            if "robot_state" in pkt:
                                latest_telemetry.clear()
                                latest_telemetry.update(pkt)
                            else:
                                if pkt.get("type") == "CAL_DATA":
                                    with camera_cal_lock:
                                        esp32_cal_data.clear()
                                        esp32_cal_data.update(pkt)
                                        _esp32_has_native_tilt_cal = ("tilt_invert" in pkt)
                                recent_logs.append(decoded)
                        except Exception:
                            pass
                        await broadcast_to_clients(decoded)
                    else:
                        recent_logs.append(decoded)
                        # Forward as ESP32 serial console log
                        esp_log = json.dumps({
                            "type": "ESP32_LOG",
                            "data": {
                                "source": "ESP32",
                                "level": "INFO",
                                "message": decoded,
                                "timestamp": time.time(),
                                "is_physical": True
                            }
                        })
                        await broadcast_to_clients(esp_log)
        except Exception as e:
            print(f"[UART] Error on {UART_PORT}: {e}")
            if ser_conn:
                try:
                    ser_conn.close()
                except Exception:
                    pass
                ser_conn = None
            await asyncio.sleep(2.0)


_last_auto_cal_query = 0.0


async def periodic_status_task():
    global ser_conn, last_esp_packet_time, _last_auto_cal_query
    while True:
        await asyncio.sleep(1.0)
        now = time.time()
        esp_alive = bool(ser_conn and ser_conn.is_open and (now - last_esp_packet_time < 3.0))
        with camera_cal_lock:
            need_cal = not bool(esp32_cal_data)
        if esp_alive and need_cal and (now - _last_auto_cal_query >= 5.0):
            _last_auto_cal_query = now
            try:
                with serial_write_lock:
                    ser_conn.write(b"cal get\n")
                    ser_conn.flush()
            except Exception:
                pass
        metrics = get_pi_metrics()
        status_pkt = json.dumps({
            "type": "HARDWARE_STATUS",
            "connected": esp_alive,
            "port": f"Raspberry Pi 3B (10.42.0.1 -> {UART_PORT})",
            "baudrate": UART_BAUD,
            "available_ports": [UART_PORT],
            "pi_metrics": metrics,
            "camera": camera_status,
            "source": "PI_WIFI_BRIDGE",
            "esp_alive": esp_alive,
            "last_esp_packet_age": round(now - last_esp_packet_time, 2) if last_esp_packet_time > 0 else 999.0
        })
        await broadcast_to_clients(status_pkt)


async def handle_client(reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
    peer = writer.get_extra_info("peername")
    print(f"[TCP] Dashboard client connected from {peer}")
    connected_clients.add(writer)

    if ser_conn and ser_conn.is_open:
        try:
            ser_conn.write(b"PI_READY\n")
            ser_conn.flush()
        except Exception:
            pass

    welcome_log = json.dumps({
        "type": "PI_LOG",
        "data": {
            "source": "NETWORK",
            "level": "INFO",
            "message": f"Laptop Dashboard connected over Wi-Fi from {peer}. Streaming live ESP32 telemetry from {UART_PORT}.",
            "timestamp": time.time()
        }
    })
    writer.write((welcome_log + "\n").encode("utf-8"))
    await writer.drain()

    metrics = get_pi_metrics()
    esp_alive = bool(ser_conn and ser_conn.is_open and (time.time() - last_esp_packet_time < 3.0))
    status_pkt = json.dumps({
        "type": "HARDWARE_STATUS",
        "connected": esp_alive,
        "port": f"Raspberry Pi 3B (10.42.0.1 -> {UART_PORT})",
        "baudrate": UART_BAUD,
        "available_ports": [UART_PORT],
        "pi_metrics": metrics,
        "camera": camera_status,
        "source": "PI_WIFI_BRIDGE"
    })
    writer.write((status_pkt + "\n").encode("utf-8"))
    await writer.drain()

    try:
        while True:
            line = await reader.readline()
            if not line:
                break
            cmd_str = line.decode("utf-8", errors="replace").strip()
            if cmd_str:
                ok, info = send_esp32_command(cmd_str)
                if ok:
                    print(f"[UART TX] Dispatched command to ESP32: {cmd_str}")
                else:
                    print(f"[UART TX ERR] {info}")
    except Exception as e:
        print(f"[TCP] Client {peer} connection error: {e}")
    finally:
        print(f"[TCP] Client {peer} disconnected.")
        connected_clients.discard(writer)
        try:
            writer.close()
            await writer.wait_closed()
        except Exception:
            pass


async def main():
    # 1. Start background camera acquisition worker
    cam_thread = threading.Thread(target=camera_capture_worker, daemon=True, name="CameraCapture")
    cam_thread.start()

    # 2. Start background Flask video streaming server on port 5000
    if _HAS_FLASK:
        flask_app = create_flask_app()
        flask_thread = threading.Thread(
            target=lambda: flask_app.run(host="0.0.0.0", port=VIDEO_PORT, threaded=True, use_reloader=False),
            daemon=True,
            name="VideoStreamer"
        )
        flask_thread.start()
        print(f"[HTTP] Video streaming server active on http://0.0.0.0:{VIDEO_PORT}/video_feed")

    # 3. Start TCP bridge on port 8888
    server = await asyncio.start_server(handle_client, "0.0.0.0", TCP_PORT)
    print(f"============================================================")
    print(f"   BANTAY-SUNOG Raspberry Pi 3B Telemetry & Video Bridge")
    print(f"   Listening on TCP 0.0.0.0:{TCP_PORT}")
    print(f"   MJPEG Stream: http://0.0.0.0:{VIDEO_PORT}/video_feed")
    print(f"   Hardware UART: {UART_PORT} @ {UART_BAUD} baud")
    print(f"============================================================")

    async with server:
        await asyncio.gather(
            server.serve_forever(),
            uart_reader_task(),
            periodic_status_task()
        )


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nShutdown bridge.")
