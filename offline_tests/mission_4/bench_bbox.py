"""M4: matched complete-call timing, C/ctypes bridge vs pure Python (no drone)."""
import ctypes
import platform
import random
import statistics
import sys
import time
from pathlib import Path

SOURCE = Path(__file__).resolve().parent.parent.parent / "source"
sys.path.insert(0, str(SOURCE))

from ctypes_bbox_bridge import BBoxLibrary

lib = BBoxLibrary(SOURCE / "bbox_metrics.dll")
random.seed(0)  # same data on every run


def f32(v):
    """Round a Python float to float32, as the C function receives it."""
    return ctypes.c_float(v).value


def make_boxes(n):
    """n valid boxes with float32 coordinates (positive width and height)."""
    boxes = []
    for _ in range(n):
        x1, y1 = f32(random.uniform(0, 500)), f32(random.uniform(0, 500))
        x2 = f32(x1 + random.uniform(1, 200))
        y2 = f32(y1 + random.uniform(1, 200))
        boxes.append((x1, y1, x2, y2))
    return boxes


def python_reference(boxes):
    """Complete pure-Python path: compute aspect ratio and area for every box."""
    aspect, area = [], []
    for x1, y1, x2, y2 in boxes:
        w, h = x2 - x1, y2 - y1
        aspect.append(w / h)
        area.append(w * h)
    return aspect, area


def c_path(boxes):
    """Complete C/ctypes path: validation, packing, buffers, DLL call, conversion.
    verify=False excludes the Python recomputation used only in the tests."""
    return lib.metrics(boxes, verify=False)


def median_ms(fn, boxes, repeats):
    times = []
    for _ in range(repeats):
        t0 = time.perf_counter()
        fn(boxes)
        times.append((time.perf_counter() - t0) * 1000)
    return statistics.median(times)


print(f"Python {platform.python_version()} | {platform.processor()} | {platform.platform()}")
print(f"{'boxes':>7} | {'repeats':>7} | {'C/ctypes median ms':>19} | {'Python median ms':>17}")
for n, repeats in [(1, 1000), (10, 1000), (100, 500), (1000, 200)]:
    boxes = make_boxes(n)
    for _ in range(50):          # warm-up of both paths, not timed
        c_path(boxes)
        python_reference(boxes)
    c_med = median_ms(c_path, boxes, repeats)
    py_med = median_ms(python_reference, boxes, repeats)
    print(f"{n:>7} | {repeats:>7} | {c_med:>19.4f} | {py_med:>17.4f}")