#!/usr/bin/env bash
set -euo pipefail

# Parameterized HTML-to-Print large-format poster exporter & verifier.
# Usage:
#   export_and_verify.sh --html poster.html --w-in 24 --h-in 60 --w-css 1200 \
#     --scale 3 --out-prefix dist/Poster [--blocklist "foo|bar"] [--inspect-dir /tmp/inspect]

HTML=""
W_IN=""
H_IN=""
W_CSS="1200"
SCALE="3"
OUT_PREFIX=""
BLOCKLIST=""
INSPECT_DIR=""
CHROME_BIN=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --html) HTML="$2"; shift 2 ;;
    --w-in) W_IN="$2"; shift 2 ;;
    --h-in) H_IN="$2"; shift 2 ;;
    --w-css) W_CSS="$2"; shift 2 ;;
    --scale) SCALE="$2"; shift 2 ;;
    --out-prefix) OUT_PREFIX="$2"; shift 2 ;;
    --blocklist) BLOCKLIST="$2"; shift 2 ;;
    --inspect-dir) INSPECT_DIR="$2"; shift 2 ;;
    --chrome) CHROME_BIN="$2"; shift 2 ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
done

if [[ -z "$HTML" || -z "$W_IN" || -z "$H_IN" || -z "$OUT_PREFIX" ]]; then
  echo "Required: --html --w-in --h-in --out-prefix" >&2
  exit 2
fi

HTML_ABS="$(realpath "$HTML")"
OUT_PNG="$(realpath -m "${OUT_PREFIX}.png")"
OUT_PDF="$(realpath -m "${OUT_PREFIX}_Print.pdf")"
mkdir -p "$(dirname "$OUT_PNG")"

H_CSS="$(python3 -c "print(round($W_CSS * ($H_IN) / ($W_IN)))")"
EXPECTED_PTS_W="$(python3 -c "print(round(($W_IN) * 72))")"
EXPECTED_PTS_H="$(python3 -c "print(round(($H_IN) * 72))")"

if [[ -z "$CHROME_BIN" ]]; then
  for cand in \
    "$(command -v google-chrome || true)" \
    "$(command -v chromium || true)" \
    "$(command -v chromium-browser || true)" \
    $(find "${HOME}/.cache/ms-playwright" -name chrome-headless-shell -type f 2>/dev/null | sort -V | tail -n 1 || true); do
    if [[ -n "$cand" && -x "$cand" ]]; then
      CHROME_BIN="$cand"
      break
    fi
  done
fi

if [[ -z "$CHROME_BIN" ]]; then
  echo "ERROR: No Chromium/Chrome binary found. Pass --chrome /path/to/binary." >&2
  exit 1
fi

if [[ -n "$BLOCKLIST" ]]; then
  echo "=== BLOCKLIST AUDIT ==="
  if grep -inE "$BLOCKLIST" "$HTML_ABS"; then
    echo "ERROR: Forbidden term found in $HTML_ABS" >&2
    exit 1
  fi
  echo "CLEAN AUDIT: Zero forbidden terms matched."
fi

echo "=== EXPORT PNG (${W_CSS}x${H_CSS} @ ${SCALE}x) ==="
"$CHROME_BIN" --headless --no-sandbox --disable-gpu \
  --screenshot="$OUT_PNG" \
  --window-size="${W_CSS},${H_CSS}" \
  --force-device-scale-factor="$SCALE" \
  --hide-scrollbars \
  "file://${HTML_ABS}"

echo "=== EXPORT PDF (${W_IN}x${H_IN} in -> ${EXPECTED_PTS_W}x${EXPECTED_PTS_H} pts) ==="
"$CHROME_BIN" --headless --no-sandbox --disable-gpu \
  --print-to-pdf="$OUT_PDF" \
  --print-to-pdf-no-header \
  --no-pdf-header-footer \
  "file://${HTML_ABS}"

echo "=== VERIFY OUTPUTS ==="
python3 - "$OUT_PNG" <<'PY'
import sys
from PIL import Image
im = Image.open(sys.argv[1])
print(f"PNG pixels: {im.width} x {im.height} ({im.mode})")
PY

if command -v pdfinfo >/dev/null 2>&1; then
  pdfinfo "$OUT_PDF" | grep -E "Pages|Page size"
  PAGES="$(pdfinfo "$OUT_PDF" | awk '/^Pages:/ {print $2}')"
  if [[ "$PAGES" != "1" ]]; then
    echo "ERROR: Expected 1 PDF page, got $PAGES (check @media print html { zoom } or overflow)" >&2
    exit 1
  fi
fi

if command -v gs >/dev/null 2>&1; then
  gs -q -dNODISPLAY -dNOSAFER -c "($OUT_PDF) (r) file runpdfbegin 1 pdfgetpage /MediaBox get {=print ( ) print} forall (\n) print pdfpagecount = quit"
fi

if [[ -n "$INSPECT_DIR" ]]; then
  mkdir -p "$INSPECT_DIR"
  python3 - "$OUT_PNG" "$INSPECT_DIR" <<'PY'
import os, sys
from PIL import Image
im = Image.open(sys.argv[1])
out_dir = sys.argv[2]
w, h = im.size
slices = 3 if h >= w else 2
for i in range(slices):
    y0 = int(round(h * i / slices))
    y1 = int(round(h * (i + 1) / slices))
    im.crop((0, y0, w, y1)).save(os.path.join(out_dir, f"slice_{i+1}.png"))
print(f"Wrote {slices} inspection PNG slices to {out_dir}")
PY
  if command -v pdftoppm >/dev/null 2>&1; then
    pdftoppm -png -r 40 "$OUT_PDF" "$INSPECT_DIR/pdf_page"
  fi
fi
