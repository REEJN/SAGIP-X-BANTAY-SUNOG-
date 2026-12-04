"""
BANTAY-SUNOG Real Webcam Capture & Dataset Builder Web GUI

Lightweight local Flask web interface (runs with zero extra desktop GUI packages)
for capturing clean 640x360 frames from the Raspberry Pi (/snapshot_clean) or
local USB webcam, auto-proposing/editing candle bounding boxes, capturing
empty-room negatives, and building the mixed 0.6x gray + real dataset ZIP.

Run:
    python3 -m bantay_sunog.training.capture_gui
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import threading
import time
import uuid
import webbrowser
from collections import OrderedDict
from pathlib import Path
from typing import Dict, List, Optional

import cv2
import numpy as np
from flask import Flask, Response, jsonify, request

from bantay_sunog.training.collect_and_mix_dataset import (
    DEFAULT_MIXED_DIR,
    DEFAULT_PI_URL,
    DEFAULT_REAL_DIR,
    FrameSource,
    build_mixed_dataset,
    propose_candle_boxes,
)


_HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>BANTAY-SUNOG Dataset Studio</title>
<style>
  :root {
    --bg: #0b111b; --card: #121c2c; --border: #23334d;
    --text: #e6edf7; --muted: #93a4bd; --accent: #ff6b35;
    --green: #22c55e; --blue: #3b82f6; --red: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 18px; background: var(--bg); color: var(--text);
    font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
  }
  h1 { margin: 0 0 6px; font-size: 20px; }
  .sub { color: var(--muted); font-size: 13px; margin-bottom: 16px; }
  .grid { display: grid; grid-template-columns: minmax(420px, 660px) 1fr; gap: 18px; align-items: start; }
  @media (max-width: 980px) { .grid { grid-template-columns: 1fr; } }
  .card {
    background: var(--card); border: 1px solid var(--border);
    border-radius: 12px; padding: 14px;
  }
  .canvas-wrap {
    position: relative; width: 100%; background: #000; border-radius: 8px;
    overflow: hidden; border: 1px solid var(--border);
  }
  canvas { display: block; width: 100%; height: auto; cursor: crosshair; }
  .row { display: flex; flex-wrap: wrap; gap: 8px; margin-top: 12px; }
  button {
    border: 0; border-radius: 8px; padding: 10px 14px; font-weight: 600;
    cursor: pointer; font-size: 13px; color: #fff; background: #263854;
  }
  button:hover { filter: brightness(1.1); }
  button:disabled { opacity: 0.45; cursor: not-allowed; }
  .btn-candle { background: var(--accent); }
  .btn-neg { background: var(--blue); }
  .btn-green { background: var(--green); color: #052010; }
  .btn-red { background: var(--red); }
  .stats { display: flex; gap: 12px; margin-bottom: 12px; }
  .stat-box {
    flex: 1; background: #0e1726; border: 1px solid var(--border);
    border-radius: 8px; padding: 10px 12px;
  }
  .stat-val { font-size: 22px; font-weight: 700; }
  .stat-lbl { font-size: 12px; color: var(--muted); }
  .thumbs {
    display: grid; grid-template-columns: repeat(auto-fill, minmax(132px, 1fr));
    gap: 8px; margin-top: 10px; max-height: 460px; overflow-y: auto;
  }
  .thumb {
    position: relative; border: 1px solid var(--border); border-radius: 8px;
    overflow: hidden; background: #000; cursor: pointer;
  }
  .thumb img { width: 100%; display: block; }
  .thumb .tag {
    position: absolute; left: 4px; top: 4px; padding: 2px 6px; border-radius: 4px;
    font-size: 10px; font-weight: 700; background: rgba(0,0,0,0.75);
  }
  .tag-pos { color: #4ade80; }
  .tag-neg { color: #60a5fa; }
  .thumb .del {
    position: absolute; right: 4px; top: 4px; background: rgba(239,68,68,0.88);
    color: #fff; border: 0; border-radius: 4px; padding: 1px 6px; font-size: 11px;
  }
  .log {
    margin-top: 10px; font-size: 12px; color: var(--muted);
    background: #0e1726; border: 1px solid var(--border); border-radius: 8px; padding: 8px 10px;
    min-height: 36px; white-space: pre-wrap;
  }
  .hint { font-size: 12px; color: var(--muted); margin-top: 8px; }
</style>
</head>
<body>
  <h1>BANTAY-SUNOG Real Webcam Dataset Studio</h1>
  <div class="sub">Capture clean 640x360 frames, auto-box or drag-adjust candle flames, collect room negatives, and build <code>fire_mixed.zip</code>.</div>

  <div class="grid">
    <div class="card">
      <div class="canvas-wrap">
        <canvas id="previewCanvas" width="640" height="360"></canvas>
      </div>
      <div class="row">
        <button class="btn-candle" onclick="captureCurrent('candle')">Capture Candle [C]</button>
        <button id="burstCandleBtn" class="btn-candle" onclick="toggleBurst('candle')">Start Candle Burst</button>
        <button class="btn-neg" onclick="captureCurrent('negative')">Capture Negative [N]</button>
        <button id="burstNegBtn" class="btn-neg" onclick="toggleBurst('negative')">Start Neg Burst</button>
        <button onclick="clearManualBox()">Reset Auto-Box [R]</button>
      </div>
      <div class="hint">
        Shortcuts: <b>C</b> = save candle frame, <b>N</b> = save negative (no-fire) frame, <b>R</b> = clear manual box.<br/>
        Tip: Drag mouse on the preview to manually draw/tighten the candle box before clicking <b>Capture Candle</b>.
      </div>
      <div id="statusLog" class="log">Connecting to camera...</div>
    </div>

    <div class="card">
      <div class="stats">
        <div class="stat-box">
          <div id="candleCount" class="stat-val">0</div>
          <div class="stat-lbl">Real Candle Frames</div>
        </div>
        <div class="stat-box">
          <div id="negCount" class="stat-val">0</div>
          <div class="stat-lbl">Real Negative Frames</div>
        </div>
      </div>

      <div class="row" style="margin-top:0; margin-bottom:10px;">
        <button id="buildBtn" class="btn-green" onclick="buildMixed()">Build Mixed Dataset + ZIP</button>
        <button onclick="refreshStats()">Refresh Gallery</button>
      </div>
      <div id="buildStatus" class="log">Ready. Recommended: ~80+ candle frames (varied angles/distances) &amp; ~60+ room negatives.</div>

      <h3 style="margin:14px 0 6px; font-size:14px;">Recent Captured Samples (click to inspect / × to delete)</h3>
      <div id="thumbsGrid" class="thumbs"></div>
    </div>
  </div>

<script>
const canvas = document.getElementById('previewCanvas');
const ctx = canvas.getContext('2d');
let currentToken = null;
let autoBoxes = [];
let manualBox = null;
let dragState = null;
let burstMode = null;
let lastBurstSave = 0;
let previewImg = new Image();

function setLog(msg) {
  document.getElementById('statusLog').textContent = msg;
}

function drawScene() {
  if (previewImg.complete && previewImg.naturalWidth > 0) {
    ctx.drawImage(previewImg, 0, 0, canvas.width, canvas.height);
  }
  const boxesToDraw = manualBox ? [manualBox] : autoBoxes;
  for (const b of boxesToDraw) {
    ctx.strokeStyle = manualBox ? '#facc15' : '#22c55e';
    ctx.lineWidth = 2;
    ctx.strokeRect(b.xmin, b.ymin, b.xmax - b.xmin, b.ymax - b.ymin);
    ctx.fillStyle = ctx.strokeStyle;
    ctx.font = 'bold 13px sans-serif';
    ctx.fillText(manualBox ? 'fire (manual)' : 'fire (auto)', b.xmin, Math.max(14, b.ymin - 4));
  }
  if (dragState) {
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2;
    const x = Math.min(dragState.x0, dragState.x1);
    const y = Math.min(dragState.y0, dragState.y1);
    const w = Math.abs(dragState.x1 - dragState.x0);
    const h = Math.abs(dragState.y1 - dragState.y0);
    ctx.strokeRect(x, y, w, h);
  }
}

function canvasCoords(ev) {
  const rect = canvas.getBoundingClientRect();
  return {
    x: Math.round((ev.clientX - rect.left) * (canvas.width / rect.width)),
    y: Math.round((ev.clientY - rect.top) * (canvas.height / rect.height)),
  };
}

canvas.addEventListener('mousedown', (ev) => {
  const p = canvasCoords(ev);
  dragState = { x0: p.x, y0: p.y, x1: p.x, y1: p.y };
  drawScene();
});
canvas.addEventListener('mousemove', (ev) => {
  if (!dragState) return;
  const p = canvasCoords(ev);
  dragState.x1 = p.x; dragState.y1 = p.y;
  drawScene();
});
window.addEventListener('mouseup', () => {
  if (!dragState) return;
  const xmin = Math.max(0, Math.min(dragState.x0, dragState.x1));
  const xmax = Math.min(canvas.width, Math.max(dragState.x0, dragState.x1));
  const ymin = Math.max(0, Math.min(dragState.y0, dragState.y1));
  const ymax = Math.min(canvas.height, Math.max(dragState.y0, dragState.y1));
  dragState = null;
  if ((xmax - xmin) >= 8 && (ymax - ymin) >= 8) {
    manualBox = { xmin, ymin, xmax, ymax, class_name: 'fire' };
  }
  drawScene();
});

function clearManualBox() {
  manualBox = null;
  drawScene();
}

async function pollPreview() {
  if (!dragState) {
    try {
      const res = await fetch('/api/preview_frame');
      const data = await res.json();
      if (data.ok) {
        currentToken = data.token;
        autoBoxes = data.boxes || [];
        previewImg.onload = () => {
          drawScene();
          if (burstMode && (Date.now() - lastBurstSave) >= 400) {
            lastBurstSave = Date.now();
            captureCurrent(burstMode, true);
          }
        };
        previewImg.src = data.image_data_url;
        if (!burstMode) {
          setLog('Live feed OK | auto boxes: ' + autoBoxes.length);
        }
      } else {
        setLog('Waiting for camera frame: ' + (data.error || 'no frame'));
      }
    } catch (err) {
      setLog('Camera poll error: ' + err);
    }
  }
  setTimeout(pollPreview, 220);
}

async function captureCurrent(kind, silent=false) {
  if (!currentToken) return;
  const boxes = kind === 'negative' ? [] : (manualBox ? [manualBox] : autoBoxes);
  if (kind === 'candle' && boxes.length === 0 && !silent) {
    setLog('No candle box detected — drag a box on the image or move candle into view.');
    return;
  }
  if (kind === 'candle' && boxes.length === 0 && silent) {
    return;
  }
  try {
    const res = await fetch('/api/save_sample', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ token: currentToken, kind, boxes }),
    });
    const out = await res.json();
    if (out.ok) {
      setLog((burstMode ? '[BURST ' + burstMode.toUpperCase() + '] ' : '') + 'Saved ' + out.key);
      if (!silent) manualBox = null;
      refreshStats();
    } else {
      setLog('Save failed: ' + out.error);
    }
  } catch (err) {
    setLog('Save error: ' + err);
  }
}

function toggleBurst(kind) {
  if (burstMode === kind) {
    burstMode = null;
  } else {
    burstMode = kind;
    lastBurstSave = 0;
  }
  document.getElementById('burstCandleBtn').textContent = (burstMode === 'candle') ? 'Stop Candle Burst' : 'Start Candle Burst';
  document.getElementById('burstNegBtn').textContent = (burstMode === 'negative') ? 'Stop Neg Burst' : 'Start Neg Burst';
}

async function deleteSample(key, ev) {
  ev.stopPropagation();
  await fetch('/api/delete_sample', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ key }),
  });
  refreshStats();
}

async function refreshStats() {
  const res = await fetch('/api/stats');
  const data = await res.json();
  document.getElementById('candleCount').textContent = data.candle_count;
  document.getElementById('negCount').textContent = data.negative_count;
  const grid = document.getElementById('thumbsGrid');
  grid.innerHTML = '';
  for (const item of data.recent) {
    const div = document.createElement('div');
    div.className = 'thumb';
    const isPos = item.boxes.length > 0;
    const tagCls = isPos ? 'tag tag-pos' : 'tag tag-neg';
    const tagTxt = isPos ? ('FIRE (' + item.boxes.length + ')') : 'NEG';
    div.innerHTML = `
      <img src="/api/sample_img?key=${encodeURIComponent(item.key)}&t=${Date.now()}" />
      <span class="${tagCls}">${tagTxt}</span>
      <button class="del" title="Delete sample">×</button>
    `;
    div.querySelector('.del').onclick = (ev) => deleteSample(item.key, ev);
    grid.appendChild(div);
  }
}

async function buildMixed() {
  const btn = document.getElementById('buildBtn');
  btn.disabled = true;
  document.getElementById('buildStatus').textContent = 'Building 0.6x gray synthetic + real mixed dataset and ZIP (please wait ~20-35s)...';
  await fetch('/api/build_mixed', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' });
  pollBuild();
}

async function pollBuild() {
  const res = await fetch('/api/build_status');
  const st = await res.json();
  const box = document.getElementById('buildStatus');
  if (st.running) {
    box.textContent = st.message || 'Building mixed dataset...';
    setTimeout(pollBuild, 1200);
  } else {
    document.getElementById('buildBtn').disabled = false;
    box.textContent = st.message;
  }
}

window.addEventListener('keydown', (ev) => {
  if (ev.key === 'c' || ev.key === 'C') captureCurrent('candle');
  if (ev.key === 'n' || ev.key === 'N') captureCurrent('negative');
  if (ev.key === 'r' || ev.key === 'R') clearManualBox();
});

refreshStats();
pollPreview();
</script>
</body>
</html>
"""


def _read_annotations(ann_file: Path) -> Dict[str, List[dict]]:
    if ann_file.is_file():
        return json.loads(ann_file.read_text(encoding="utf-8"))
    return {}


def _write_annotations(ann_file: Path, data: Dict[str, List[dict]]) -> None:
    ann_file.parent.mkdir(parents=True, exist_ok=True)
    ann_file.write_text(json.dumps(data, indent=2), encoding="utf-8")


def _next_index(directory: Path, prefix: str) -> int:
    existing = sorted(directory.glob(f"{prefix}_*.jpg"))
    if not existing:
        return 0
    best = 0
    for p in existing:
        try:
            best = max(best, int(p.stem.split("_")[-1]) + 1)
        except ValueError:
            pass
    return best


def create_capture_app(
    real_dir: str = DEFAULT_REAL_DIR,
    mixed_dir: str = DEFAULT_MIXED_DIR,
    source: str = "pi",
    pi_url: str = DEFAULT_PI_URL,
    device: int = 0,
    frame_source: Optional[FrameSource] = None,
) -> Flask:
    """Create the Flask web GUI application for capturing & mixing real webcam data."""
    app = Flask("bantay_capture_gui")
    root = Path(real_dir)
    candle_dir = root / "candle_raw"
    neg_dir = root / "negatives"
    ann_file = root / "real_annotations.json"
    candle_dir.mkdir(parents=True, exist_ok=True)
    neg_dir.mkdir(parents=True, exist_ok=True)

    cam = frame_source or FrameSource(source=source, pi_url=pi_url, device=device)
    if frame_source is None:
        cam.open()

    lock = threading.Lock()
    recent_frames: "OrderedDict[str, np.ndarray]" = OrderedDict()
    build_state = {"running": False, "message": "Idle"}

    @app.route("/")
    def index():
        return Response(_HTML_PAGE, mimetype="text/html")

    @app.route("/api/preview_frame")
    def preview_frame():
        frame = cam.read()
        if frame is None:
            return jsonify({"ok": False, "error": "Unable to read frame from camera"}), 503

        proposals = propose_candle_boxes(frame)
        boxes = [
            {"xmin": b.xmin, "ymin": b.ymin, "xmax": b.xmax, "ymax": b.ymax, "class_name": b.class_name}
            for b in proposals
        ]
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if not ok:
            return jsonify({"ok": False, "error": "JPEG encode failed"}), 500

        token = uuid.uuid4().hex[:12]
        with lock:
            recent_frames[token] = frame
            while len(recent_frames) > 24:
                recent_frames.popitem(last=False)

        b64 = base64.b64encode(buf.tobytes()).decode("ascii")
        return jsonify({
            "ok": True,
            "token": token,
            "width": int(frame.shape[1]),
            "height": int(frame.shape[0]),
            "boxes": boxes,
            "image_data_url": f"data:image/jpeg;base64,{b64}",
        })

    @app.route("/api/save_sample", methods=["POST"])
    def save_sample():
        payload = request.get_json(silent=True) or {}
        token = payload.get("token")
        kind = payload.get("kind", "candle")
        boxes = payload.get("boxes")

        with lock:
            frame = recent_frames.get(token)
        if frame is None:
            return jsonify({"ok": False, "error": "Frame token expired; try again"}), 400

        if kind == "negative":
            target_dir = neg_dir
            prefix = "neg"
            rel_prefix = "negatives"
            clean_boxes: List[dict] = []
        else:
            target_dir = candle_dir
            prefix = "candle"
            rel_prefix = "candle_raw"
            if boxes is None:
                proposals = propose_candle_boxes(frame)
                clean_boxes = [
                    {"xmin": b.xmin, "ymin": b.ymin, "xmax": b.xmax, "ymax": b.ymax, "class_name": "fire"}
                    for b in proposals
                ]
            else:
                clean_boxes = [
                    {
                        "xmin": int(b["xmin"]),
                        "ymin": int(b["ymin"]),
                        "xmax": int(b["xmax"]),
                        "ymax": int(b["ymax"]),
                        "class_name": str(b.get("class_name", "fire")),
                    }
                    for b in boxes
                    if int(b["xmax"]) > int(b["xmin"]) and int(b["ymax"]) > int(b["ymin"])
                ]

        with lock:
            idx = _next_index(target_dir, prefix)
            filename = f"{prefix}_{idx:05d}.jpg"
            out_path = target_dir / filename
            cv2.imwrite(str(out_path), frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])

            anns = _read_annotations(ann_file)
            key = f"{rel_prefix}/{filename}"
            anns[key] = clean_boxes
            _write_annotations(ann_file, anns)

        return jsonify({"ok": True, "key": key, "boxes": clean_boxes})

    @app.route("/api/stats")
    def api_stats():
        with lock:
            anns = _read_annotations(ann_file)
            for p in sorted(neg_dir.glob("*.jpg")):
                anns.setdefault(f"negatives/{p.name}", [])

        candle_items = [(k, v) for k, v in anns.items() if k.startswith("candle_raw/") and (root / k).is_file()]
        neg_items = [(k, v) for k, v in anns.items() if k.startswith("negatives/") and (root / k).is_file()]

        # Show newest first (interleaved recent captures)
        all_existing = sorted(
            candle_items + neg_items,
            key=lambda kv: (root / kv[0]).stat().st_mtime,
            reverse=True,
        )
        recent = [{"key": k, "boxes": v} for k, v in all_existing[:24]]
        return jsonify({
            "candle_count": len(candle_items),
            "negative_count": len(neg_items),
            "recent": recent,
        })

    @app.route("/api/sample_img")
    def sample_img():
        rel_key = request.args.get("key", "")
        target = (root / rel_key).resolve()
        if not str(target).startswith(str(root.resolve())) or not target.is_file():
            return ("Not found", 404)

        img = cv2.imread(str(target))
        if img is None:
            return ("Unreadable", 500)

        with lock:
            anns = _read_annotations(ann_file)
        for b in anns.get(rel_key, []):
            cv2.rectangle(img, (int(b["xmin"]), int(b["ymin"])), (int(b["xmax"]), int(b["ymax"])), (0, 255, 0), 2)

        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if not ok:
            return ("Encode failed", 500)
        return Response(buf.tobytes(), mimetype="image/jpeg")

    @app.route("/api/delete_sample", methods=["POST"])
    def delete_sample():
        payload = request.get_json(silent=True) or {}
        rel_key = payload.get("key", "")
        target = (root / rel_key).resolve()
        if not str(target).startswith(str(root.resolve())):
            return jsonify({"ok": False, "error": "Invalid path"}), 400

        with lock:
            if target.is_file():
                target.unlink()
            anns = _read_annotations(ann_file)
            anns.pop(rel_key, None)
            _write_annotations(ann_file, anns)
        return jsonify({"ok": True})

    @app.route("/api/build_mixed", methods=["POST"])
    def api_build_mixed():
        with lock:
            if build_state["running"]:
                return jsonify({"ok": False, "error": "Build already in progress"}), 409
            build_state["running"] = True
            build_state["message"] = "Generating 0.6x gray synthetic + real mixed dataset..."

        def _worker():
            try:
                manifest = build_mixed_dataset(
                    real_dir=str(root),
                    output_dir=mixed_dir,
                    create_zip=True,
                )
                tr = manifest["splits"]["train"]["images"]
                va = manifest["splits"]["val"]["images"]
                te = manifest["splits"]["test"]["images"]
                zip_p = manifest.get("zip_path", "")
                msg = (
                    f"DONE! Train={tr}, Val={va}, Test={te} | "
                    f"Real pos={manifest['real_positive_images']}, Real neg={manifest['real_negative_images']}\n"
                    f"Upload ZIP to Colab: {zip_p}"
                )
                with lock:
                    build_state["running"] = False
                    build_state["message"] = msg
            except Exception as exc:
                with lock:
                    build_state["running"] = False
                    build_state["message"] = f"Build error: {exc}"

        threading.Thread(target=_worker, daemon=True).start()
        return jsonify({"ok": True})

    @app.route("/api/build_status")
    def api_build_status():
        with lock:
            return jsonify(dict(build_state))

    return app


def main(argv: Optional[List[str]] = None) -> None:
    parser = argparse.ArgumentParser(description="Launch BANTAY-SUNOG real webcam capture & dataset web GUI.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5055)
    parser.add_argument("--source", choices=("pi", "local"), default="pi")
    parser.add_argument("--pi-url", default=DEFAULT_PI_URL)
    parser.add_argument("--device", type=int, default=0)
    parser.add_argument("--real-dir", default=DEFAULT_REAL_DIR)
    parser.add_argument("--mixed-dir", default=DEFAULT_MIXED_DIR)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args(argv)

    app = create_capture_app(
        real_dir=args.real_dir,
        mixed_dir=args.mixed_dir,
        source=args.source,
        pi_url=args.pi_url,
        device=args.device,
    )
    url = f"http://{args.host}:{args.port}"
    print(f"BANTAY-SUNOG Capture Studio running at {url} (source={args.source})")
    if not args.no_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    app.run(host=args.host, port=args.port, threaded=True, use_reloader=False)


if __name__ == "__main__":
    main()
