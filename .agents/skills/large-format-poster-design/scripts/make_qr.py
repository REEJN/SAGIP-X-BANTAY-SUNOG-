#!/usr/bin/env python3
"""Generate a print-safe PNG QR code and verify decode round-trip via OpenCV.

Uses the `qrcode` library when available, with a built-in pure-Python
ISO/IEC 18004 (EC Level M, byte mode, versions 1-6, up to 106 UTF-8 bytes)
fallback so any environment with OpenCV + NumPy + Pillow works out of the box.
"""

import argparse
import os
import sys
import cv2
import numpy as np
from PIL import Image


class _PureQR:
    """Zero-dependency ISO/IEC 18004 Byte Mode QR encoder (EC Level M, V1-V6)."""

    EXP = [0] * 512
    LOG = [0] * 256
    _v = 1
    for _i in range(255):
        EXP[_i] = _v
        LOG[_v] = _i
        _v <<= 1
        if _v & 0x100:
            _v ^= 0x11D
    for _i in range(255, 512):
        EXP[_i] = EXP[_i - 255]

    SPECS_M = {
        1: (16, 10, 1, 16, 0, 0, []),
        2: (28, 16, 1, 28, 0, 0, [6, 18]),
        3: (44, 26, 1, 44, 0, 0, [6, 22]),
        4: (64, 18, 2, 32, 0, 0, [6, 26]),
        5: (86, 24, 2, 43, 0, 0, [6, 30]),
        6: (108, 16, 4, 27, 0, 0, [6, 34]),
    }

    @classmethod
    def _gf_mul(cls, a: int, b: int) -> int:
        return 0 if (a == 0 or b == 0) else cls.EXP[cls.LOG[a] + cls.LOG[b]]

    @classmethod
    def _rs_poly(cls, n: int) -> list[int]:
        p = [1]
        for i in range(n):
            np_ = [0] * (len(p) + 1)
            g = cls.EXP[i]
            for j, c in enumerate(p):
                np_[j] ^= c
                np_[j + 1] ^= cls._gf_mul(c, g)
            p = np_
        return p

    @classmethod
    def _rs_encode(cls, data: list[int], nsym: int) -> list[int]:
        gen = cls._rs_poly(nsym)
        res = list(data) + [0] * nsym
        for i in range(len(data)):
            coef = res[i]
            if coef != 0:
                for j in range(1, len(gen)):
                    res[i + j] ^= cls._gf_mul(gen[j], coef)
        return res[len(data):]

    @classmethod
    def encode(cls, text: str, border: int = 5, scale: int = 16) -> np.ndarray:
        raw = text.encode("utf-8")
        ver = next((v for v in (1, 2, 3, 4, 5, 6) if 2 + len(raw) <= cls.SPECS_M[v][0]), None)
        if ver is None:
            raise ValueError(f"Payload too long ({len(raw)} bytes) for built-in V1-V6 fallback; install `qrcode`.")

        total_data, ec_len, g1_cnt, g1_len, g2_cnt, g2_len, align = cls.SPECS_M[ver]
        bits: list[int] = []

        def push_bits(val: int, n: int):
            for i in range(n - 1, -1, -1):
                bits.append((val >> i) & 1)

        push_bits(0b0100, 4)
        push_bits(len(raw), 8)
        for b in raw:
            push_bits(b, 8)
        push_bits(0, min(4, total_data * 8 - len(bits)))
        while len(bits) % 8 != 0:
            bits.append(0)
        pad_bytes = (0xEC, 0x11)
        pi = 0
        while len(bits) < total_data * 8:
            push_bits(pad_bytes[pi % 2], 8)
            pi += 1

        data_bytes = [sum((bits[i + j] << (7 - j)) for j in range(8)) for i in range(0, len(bits), 8)]

        blocks, ecs, idx = [], [], 0
        for count, blen in ((g1_cnt, g1_len), (g2_cnt, g2_len)):
            for _ in range(count):
                blk = data_bytes[idx : idx + blen]
                idx += blen
                blocks.append(blk)
                ecs.append(cls._rs_encode(blk, ec_len))

        codewords = [b[i] for i in range(max(len(b) for b in blocks)) for b in blocks if i < len(b)]
        codewords.extend(ec[i] for i in range(ec_len) for ec in ecs)

        size = 17 + 4 * ver
        mat = np.full((size, size), -1, dtype=np.int8)
        is_func = np.zeros((size, size), dtype=bool)

        def set_mod(r: int, c: int, v: int, func: bool = True):
            mat[r, c] = 1 if v else 0
            if func:
                is_func[r, c] = True

        def add_finder(r0: int, c0: int):
            for r in range(-1, 8):
                for c in range(-1, 8):
                    rr, cc = r0 + r, c0 + c
                    if 0 <= rr < size and 0 <= cc < size:
                        v = 1 if (0 <= r <= 6 and 0 <= c <= 6 and (r in (0, 6) or c in (0, 6) or (2 <= r <= 4 and 2 <= c <= 4))) else 0
                        set_mod(rr, cc, v)

        add_finder(0, 0)
        add_finder(0, size - 7)
        add_finder(size - 7, 0)

        for r in align:
            for c in align:
                if is_func[r, c]:
                    continue
                for dr in range(-2, 3):
                    for dc in range(-2, 3):
                        set_mod(r + dr, c + dc, 1 if max(abs(dr), abs(dc)) in (0, 2) else 0)

        for i in range(8, size - 8):
            v = 1 if i % 2 == 0 else 0
            if not is_func[6, i]:
                set_mod(6, i, v)
            if not is_func[i, 6]:
                set_mod(i, 6, v)

        set_mod(size - 8, 8, 1)
        for i in range(9):
            if i != 6:
                is_func[8, i] = True
                is_func[i, 8] = True
        for i in range(8):
            is_func[8, size - 1 - i] = True
            is_func[size - 1 - i, 8] = True

        all_bits = [(cw >> b) & 1 for cw in codewords for b in range(7, -1, -1)]
        bit_idx, up, col = 0, True, size - 1
        while col > 0:
            if col == 6:
                col -= 1
            for r in (range(size - 1, -1, -1) if up else range(size)):
                for dc in (0, -1):
                    cc = col + dc
                    if not is_func[r, cc]:
                        mat[r, cc] = all_bits[bit_idx] if bit_idx < len(all_bits) else 0
                        bit_idx += 1
            up = not up
            col -= 2

        masks = [
            lambda r, c: (r + c) % 2 == 0,
            lambda r, c: r % 2 == 0,
            lambda r, c: c % 3 == 0,
            lambda r, c: (r + c) % 3 == 0,
            lambda r, c: (r // 2 + c // 3) % 2 == 0,
            lambda r, c: ((r * c) % 2 + (r * c) % 3) == 0,
            lambda r, c: (((r * c) % 2) + ((r * c) % 3)) % 2 == 0,
            lambda r, c: (((r + c) % 2) + ((r * c) % 3)) % 2 == 0,
        ]

        def apply_format(m: np.ndarray, mask_id: int):
            data = (0b00 << 3) | mask_id
            rem = data << 10
            for i in range(4, -1, -1):
                if rem & (1 << (i + 10)):
                    rem ^= 0b10100110111 << i
            fmt = ((data << 10) | rem) ^ 0b101010000010010
            for i in range(6):
                b = (fmt >> (14 - i)) & 1
                m[8, i] = b
                m[size - 1 - i, 8] = b
            for src, dst1, dst2 in ((6, (8, 7), (size - 7, 8)), (7, (8, 8), (8, size - 8)), (8, (7, 8), (8, size - 7))):
                b = (fmt >> (14 - src)) & 1
                m[dst1] = b
                m[dst2] = b
            for i in range(9, 15):
                b = (fmt >> (14 - i)) & 1
                m[14 - i, 8] = b
                m[8, size - 15 + i] = b

        def penalty(m: np.ndarray) -> int:
            p = 0
            for arr in (m, m.T):
                for row in arr:
                    cnt = 1
                    for k in range(1, size):
                        if row[k] == row[k - 1]:
                            cnt += 1
                        else:
                            if cnt >= 5:
                                p += 3 + (cnt - 5)
                            cnt = 1
                    if cnt >= 5:
                        p += 3 + (cnt - 5)
            for r in range(size - 1):
                for c in range(size - 1):
                    v = m[r, c]
                    if m[r, c + 1] == v and m[r + 1, c] == v and m[r + 1, c + 1] == v:
                        p += 3
            dark = int(np.sum(m))
            p += int(abs((dark * 100) / (size * size) - 50) // 5) * 10
            return p

        best_mat, best_pen = None, 10**9
        for mid, fn in enumerate(masks):
            cand = mat.copy()
            for r in range(size):
                for c in range(size):
                    if not is_func[r, c] and fn(r, c):
                        cand[r, c] ^= 1
            apply_format(cand, mid)
            pen = penalty(cand)
            if pen < best_pen:
                best_pen, best_mat = pen, cand

        full_sz = size + 2 * border
        grid = np.zeros((full_sz, full_sz), dtype=np.uint8)
        grid[border : border + size, border : border + size] = best_mat.astype(np.uint8) * 255
        return 255 - np.repeat(np.repeat(grid, scale, axis=0), scale, axis=1)


def build_qr(url: str, out_path: str, border: int = 5, box_size: int = 16, fg: str = "black", bg: str = "white"):
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    try:
        import qrcode  # type: ignore

        qr = qrcode.QRCode(
            version=None,
            error_correction=qrcode.constants.ERROR_CORRECT_M,
            box_size=box_size,
            border=border,
        )
        qr.add_data(url)
        qr.make(fit=True)
        img = qr.make_image(fill_color=fg, back_color=bg).convert("RGB")
    except ModuleNotFoundError:
        arr = _PureQR.encode(url, border=border, scale=box_size)
        img = Image.fromarray(arr, mode="L").convert("RGB")

    img.save(out_path, "PNG")

    mat = cv2.imread(out_path)
    detector = cv2.QRCodeDetector()
    decoded, _, _ = detector.detectAndDecode(mat)
    if decoded != url:
        print(f"ERROR: QR decode mismatch! expected={url!r} got={decoded!r}", file=sys.stderr)
        sys.exit(1)
    print(f"Verified QR saved to {out_path} ({img.width}x{img.height}), decoded={decoded}")


def main():
    p = argparse.ArgumentParser(description="Create and verify a QR code PNG for posters.")
    p.add_argument("url", help="Target URL or text to encode")
    p.add_argument("out", help="Output PNG path")
    p.add_argument("--border", type=int, default=5, help="Quiet-zone modules (minimum 4 recommended)")
    p.add_argument("--box-size", type=int, default=16, help="Pixels per QR module")
    p.add_argument("--fg", default="black", help="Foreground color (used when `qrcode` package is installed)")
    p.add_argument("--bg", default="white", help="Background color (used when `qrcode` package is installed)")
    args = p.parse_args()
    build_qr(args.url, args.out, args.border, args.box_size, args.fg, args.bg)


if __name__ == "__main__":
    main()
