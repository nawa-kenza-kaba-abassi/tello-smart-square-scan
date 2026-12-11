"""M7: matched complete-call timing, C/ctypes histogram vs NumPy reference (no drone)."""
import platform
import statistics
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "source"))

from ctypes_colour_bridge import ColourLibrary

lib = ColourLibrary(ROOT / "source" / "colour_histogram_student.dll")
IMAGE_PATH = ROOT / "evidence" / "mission07" / "target.jpeg"


def reference_counts(hsv):
    """Independent NumPy reference (same rules as in test_colour.py)."""
    h2 = 2 * hsv[..., 0].astype(np.int32)
    s = hsv[..., 1].astype(np.int32)
    v = hsv[..., 2].astype(np.int32)
    dark = v < 60
    low_s = ~dark & (s < 40)
    chroma = ~dark & (s >= 40)
    masks = [
        dark,
        low_s & (v > 180),
        low_s & (v <= 180),
        chroma & ((h2 < 15) | (h2 >= 320)),
        chroma & (h2 >= 15) & (h2 < 45),
        chroma & (h2 >= 45) & (h2 < 70),
        chroma & (h2 >= 70) & (h2 < 170),
        chroma & (h2 >= 170) & (h2 < 200),
        chroma & (h2 >= 200) & (h2 < 260),
        chroma & (h2 >= 260) & (h2 < 320),
    ]
    return [int(m.sum()) for m in masks]


def numpy_path(bgr):
    """Complete NumPy path: BGR -> HSV conversion, then the reference counts."""
    return reference_counts(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV))


def c_path(bgr):
    """Complete C path: BGR -> HSV conversion, then the full ctypes bridge."""
    return lib.histogram(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV))


def times_ms(fn, bgr, repeats):
    times = []
    for _ in range(repeats):
        t0 = time.perf_counter()
        fn(bgr)
        times.append((time.perf_counter() - t0) * 1000)
    return statistics.median(times), float(np.percentile(times, 95))


img = cv2.imread(str(IMAGE_PATH))
if img is None:
    sys.exit(f"cannot read {IMAGE_PATH}")

print(f"Python {platform.python_version()} | {platform.processor()} | {platform.platform()}")
print("BGR->HSV conversion is included in both paths; the NumPy path is vectorised.")
print(f"{'ROI':>9} | {'repeats':>7} | {'NumPy med/P95 ms':>18} | {'C+ctypes med/P95 ms':>20} | input copy?")
for size, repeats in [(32, 1000), (128, 500), (256, 200)]:
    # same saved image resized to a square ROI, so both paths get identical input
    bgr = cv2.resize(img, (size, size), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    assert c_path(bgr) == numpy_path(bgr), "C and NumPy counts differ"
    copy_needed = np.ascontiguousarray(hsv) is not hsv
    for _ in range(50):          # warm-up of both paths, not timed
        c_path(bgr)
        numpy_path(bgr)
    np_med, np_p95 = times_ms(numpy_path, bgr, repeats)
    c_med, c_p95 = times_ms(c_path, bgr, repeats)
    print(f"{size:>4}x{size:<4} | {repeats:>7} | {np_med:>8.4f} / {np_p95:<8.4f} | "
          f"{c_med:>9.4f} / {c_p95:<9.4f} | {'yes' if copy_needed else 'no'}")