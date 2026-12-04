#!/usr/bin/env python3
"""Remove fake checkerboard or solid backgrounds from hero images/drawings via border flood-fill."""

import argparse
import os
import cv2
import numpy as np
from PIL import Image


def extract_foreground(
    src_path: str,
    dst_path: str,
    mode: str = "checkerboard",
    lum_min: int | None = None,
    chroma_max: int = 18,
    pad: int = 16,
    keep_largest_only: bool = False,
    check_path: str | None = None,
) -> tuple[int, int]:
    bgr = cv2.imread(src_path, cv2.IMREAD_COLOR)
    if bgr is None:
        raise FileNotFoundError(f"Could not read image: {src_path}")

    h, w = bgr.shape[:2]
    b, g, r = cv2.split(bgr.astype(np.int16))
    lum = 0.299 * r + 0.587 * g + 0.114 * b
    chroma = np.maximum(np.maximum(r, g), b) - np.minimum(np.minimum(r, g), b)

    if lum_min is None:
        lum_min = 130 if mode == "checkerboard" else 238

    cand = ((lum >= lum_min) & (chroma <= chroma_max)).astype(np.uint8) * 255
    _, labels = cv2.connectedComponents(cand, connectivity=8)

    border_labels = (
        set(np.unique(labels[0, :]).tolist())
        | set(np.unique(labels[-1, :]).tolist())
        | set(np.unique(labels[:, 0]).tolist())
        | set(np.unique(labels[:, -1]).tolist())
    )
    border_labels.discard(0)

    ext_bg = np.isin(labels, list(border_labels))
    fg_mask = (~ext_bg).astype(np.uint8)

    if keep_largest_only:
        num_fg, fg_lbl, stats, _ = cv2.connectedComponentsWithStats(fg_mask, connectivity=8)
        if num_fg > 1:
            best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            fg_mask = (fg_lbl == best).astype(np.uint8)

    # Anti-aliased edge cleanup & neutral fringe attenuation
    dist_in = cv2.distanceTransform(fg_mask, cv2.DIST_L2, 3)
    alpha = fg_mask.astype(np.float32) * 255.0
    rim = (dist_in <= 1.8) & (fg_mask == 1) & (lum > lum_min) & (chroma < chroma_max + 8)
    alpha[rim] = np.minimum(alpha[rim], np.clip((dist_in[rim] - 0.2) / 1.4, 0.0, 1.0) * 255.0)
    alpha = cv2.GaussianBlur(alpha, (3, 3), 0.45)
    alpha[fg_mask == 0] = 0.0

    rgba = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGBA)
    rgba[:, :, 3] = np.clip(alpha, 0, 255).astype(np.uint8)

    ys, xs = np.where(rgba[:, :, 3] > 10)
    if ys.size and xs.size:
        rgba = rgba[
            max(0, int(ys.min()) - pad) : min(h, int(ys.max()) + 1 + pad),
            max(0, int(xs.min()) - pad) : min(w, int(xs.max()) + 1 + pad),
        ]

    os.makedirs(os.path.dirname(os.path.abspath(dst_path)), exist_ok=True)
    Image.fromarray(rgba, "RGBA").save(dst_path, "PNG", optimize=True)

    if check_path:
        os.makedirs(os.path.dirname(os.path.abspath(check_path)), exist_ok=True)
        fg_im = Image.fromarray(rgba, "RGBA")
        fg_im.thumbnail((560, 560), Image.LANCZOS)
        sheet = Image.new("RGBA", (1200, 620), (247, 245, 240, 255))
        dark = Image.new("RGBA", (600, 620), (23, 23, 23, 255))
        sheet.paste(dark, (600, 0))
        sheet.alpha_composite(fg_im, ((600 - fg_im.width) // 2, (620 - fg_im.height) // 2))
        sheet.alpha_composite(fg_im, (600 + (600 - fg_im.width) // 2, (620 - fg_im.height) // 2))
        sheet.convert("RGB").save(check_path, "PNG")

    return rgba.shape[1], rgba.shape[0]


def main():
    p = argparse.ArgumentParser(description="Border-connected background remover for poster assets.")
    p.add_argument("src", help="Input JPG/PNG image")
    p.add_argument("dst", help="Output transparent RGBA PNG")
    p.add_argument("--mode", choices=["checkerboard", "solid"], default="checkerboard")
    p.add_argument("--lum-min", type=int, default=None, help="Minimum luminance threshold for background")
    p.add_argument("--chroma-max", type=int, default=18, help="Max RGB channel spread for neutral bg")
    p.add_argument("--pad", type=int, default=16, help="Transparent padding around trimmed foreground")
    p.add_argument("--largest-only", action="store_true", help="Drop stray border islands, keep main object")
    p.add_argument("--check-out", default=None, help="Optional side-by-side light/dark verification PNG")
    args = p.parse_args()

    w, h = extract_foreground(
        args.src,
        args.dst,
        mode=args.mode,
        lum_min=args.lum_min,
        chroma_max=args.chroma_max,
        pad=args.pad,
        keep_largest_only=args.largest_only,
        check_path=args.check_out,
    )
    print(f"Saved {args.dst} ({w}x{h} RGBA)")
    if args.check_out:
        print(f"Saved verification sheet: {args.check_out}")


if __name__ == "__main__":
    main()
