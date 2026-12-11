"""M7: offline tests of the ten-category HSV histogram (no drone). IDs follow the Mission 7 sheet."""
import sys
from pathlib import Path
import cv2
import numpy as np
import ctypes

SOURCE = Path(__file__).resolve().parent.parent.parent / "source"
sys.path.insert(0, str(SOURCE))

from ctypes_colour_bridge import ColourLibrary

lib = ColourLibrary(SOURCE / "colour_histogram_student.dll")
results = []

NAMES = ["black", "white", "grey", "red", "orange", "yellow",
         "green", "cyan", "blue", "purple"]


def reference_counts(hsv):
    """Independent NumPy reference: same first-match rules, own boolean masks."""
    h2 = 2 * hsv[..., 0].astype(np.int32)   # 0..358, needs a wider type than uint8
    s = hsv[..., 1].astype(np.int32)
    v = hsv[..., 2].astype(np.int32)
    dark = v < 60
    low_s = ~dark & (s < 40)
    chroma = ~dark & (s >= 40)
    masks = [
        dark,                                        # 0 black
        low_s & (v > 180),                           # 1 white
        low_s & (v <= 180),                          # 2 grey
        chroma & ((h2 < 15) | (h2 >= 320)),          # 3 red
        chroma & (h2 >= 15) & (h2 < 45),             # 4 orange
        chroma & (h2 >= 45) & (h2 < 70),             # 5 yellow
        chroma & (h2 >= 70) & (h2 < 170),            # 6 green
        chroma & (h2 >= 170) & (h2 < 200),           # 7 cyan
        chroma & (h2 >= 200) & (h2 < 260),           # 8 blue
        chroma & (h2 >= 260) & (h2 < 320),           # 9 purple
    ]
    return [int(m.sum()) for m in masks]


def report(test_id, name, passed, detail):
    results.append(passed)
    print(f"{'PASS' if passed else 'FAIL'} | {test_id} | {name} | {detail}")


def check(test_id, name, pixels, expected):
    """pixels: list of (H, S, V). expected: counts worked out by hand."""
    arr = np.array([pixels], dtype=np.uint8)          # shape (1, N, 3)
    c_counts = lib.histogram(arr)
    ref_counts = reference_counts(arr)
    total = arr.shape[0] * arr.shape[1]
    passed = (c_counts == ref_counts == expected) and sum(c_counts) == total
    report(test_id, name, passed,
           f"C={c_counts} ref={ref_counts} expected={expected} sum={sum(c_counts)}/{total}")


def one_hot(index, n=1):
    counts = [0] * 10
    counts[index] = n
    return counts


# M7-T01: one synthetic pixel for each of the ten categories
t01 = [
    ("black",  (0, 0, 0),       0),
    ("white",  (0, 0, 255),     1),
    ("grey",   (0, 0, 100),     2),
    ("red",    (0, 200, 200),   3),
    ("orange", (15, 200, 200),  4),
    ("yellow", (30, 200, 200),  5),
    ("green",  (60, 200, 200),  6),
    ("cyan",   (90, 200, 200),  7),
    ("blue",   (120, 200, 200), 8),
    ("purple", (150, 200, 200), 9),
]
for name, pixel, index in t01:
    check("M7-T01", name, [pixel], one_hot(index))
# all ten pixels in one image: every category must appear exactly once
check("M7-T01", "all ten together", [p for _, p, _ in t01], [1] * 10)

# M7-T02: hue wrap-around, H=0 and H=179 are both red
check("M7-T02", "H=0 and H=179 (red)", [(0, 200, 200), (179, 200, 200)], one_hot(3, 2))

# M7-T03: V=59 despite a red-like hue -> black first
check("M7-T03", "V=59 red-like", [(0, 200, 59)], one_hot(0))

# M7-T04: S=39, V=181 -> white first
check("M7-T04", "S=39 V=181", [(0, 39, 181)], one_hot(1))

# M7-T05: S=39, V=180 -> grey first
check("M7-T05", "S=39 V=180", [(0, 39, 180)], one_hot(2))

SENT = 123456789  # sentinel written into counts before each direct C call

def call_c(hsv_bytes, bytes_arg, bins=10, null=None):
    data = (ctypes.c_uint8 * max(len(hsv_bytes), 1))(*hsv_bytes)
    counts = (ctypes.c_uint64 * 10)(*([SENT] * 10))
    hsv_arg = None if null == "hsv" else data
    counts_arg = None if null == "counts" else counts
    status = lib.lib.colour_histogram(hsv_arg, bytes_arg, counts_arg, bins)
    return status, list(counts)


def direct(test_id, name, hsv_bytes, bytes_arg, expected, bins=10, null=None):
    status, counts = call_c(hsv_bytes, bytes_arg, bins, null)
    unchanged = (null == "counts") or all(c == SENT for c in counts)
    report(test_id, name, status == expected and unchanged,
           f"status={status} (expected {expected}), counts unchanged={unchanged}")


def rejected(test_id, name, value, message):
    try:
        lib.histogram(value)
        report(test_id, name, False, "accepted, but should be rejected")
    except ValueError as err:
        report(test_id, name, message in str(err), repr(err))
    except Exception as err:
        report(test_id, name, False, f"wrong error type: {err!r}")


# M7-T07 / M7-T10: non-contiguous slice, and input arrays must stay unchanged
rng = np.random.default_rng(0)
base = np.zeros((40, 60, 3), dtype=np.uint8)
base[..., 0] = rng.integers(0, 180, size=(40, 60))
base[..., 1:] = rng.integers(0, 256, size=(40, 60, 2))
roi = base[5:25, 10:40]
before = roi.copy()
base_before = base.copy()
contiguous = bool(roi.flags['C_CONTIGUOUS'])
c_counts = lib.histogram(roi)
ref_counts = reference_counts(np.ascontiguousarray(roi))
total = roi.shape[0] * roi.shape[1]
report("M7-T07", "non-contiguous slice",
       (not contiguous) and c_counts == ref_counts and sum(c_counts) == total,
       f"contiguous={contiguous} (expected False), C == ref: {c_counts == ref_counts}, sum={sum(c_counts)}/{total}")
report("M7-T10", "slice unchanged", np.array_equal(roi, before), f"unchanged={np.array_equal(roi, before)}")
report("M7-T10", "parent image unchanged", np.array_equal(base, base_before), f"unchanged={np.array_equal(base, base_before)}")

# M7-T08: the Python bridge rejects bad inputs
rejected("M7-T08", "empty array", np.empty((0, 5, 3), dtype=np.uint8), "empty")
rejected("M7-T08", "wrong dtype (int32)", np.zeros((2, 2, 3), dtype=np.int32), "uint8")
rejected("M7-T08", "wrong channels (4)", np.zeros((2, 2, 4), dtype=np.uint8), "3 channels")
rejected("M7-T08", "wrong ndim (2)", np.zeros((2, 2), dtype=np.uint8), "3-dimensional")
rejected("M7-T08", "a list, not an ndarray", [[1, 2, 3]], "numpy array")

# M7-T09: direct C calls with invalid input, counts must stay unchanged
good = [0, 200, 200]
direct("M7-T09", "NULL hsv", good, 3, -1, null="hsv")
direct("M7-T09", "NULL counts", good, 3, -1, null="counts")
direct("M7-T09", "bytes = 0", good, 0, -2)
direct("M7-T09", "bytes = 4", good + [0], 4, -2)
direct("M7-T09", "bins = 9", good, 3, -3, bins=9)
direct("M7-T09", "bins = 11", good, 3, -3, bins=11)
direct("M7-T09", "H = 180", [180, 200, 200], 3, -4)
direct("M7-T09", "H = 180 in the middle", good + [180, 200, 200] + good, 9, -4)
direct("M7-T09", "H = 255 (last pixel)", good + good + [255, 0, 0], 9, -4)

# M7-T06: real cropped image, C counts must equal the reference and sum to H x W
IMAGE_PATH = Path(__file__).resolve().parent.parent.parent / "evidence" / "mission07" / "target.jpeg"
CROPS = [
    ("circle", "blue circle only", (427, 450, 889, 910)),
    ("triangle", "triangle with white background", (67, 47, 1253, 1024)),
    ("full", "full image with margins", (0, 0, 2000, 2000)),
]


def real_crop(tag, name, box, path=IMAGE_PATH):
    img = cv2.imread(str(path))
    if img is None:
        report("M7-T06", name, False, f"cannot read {path}")
        return
    h, w = img.shape[:2]
    x1, y1, x2, y2 = box
    x1, x2, y1, y2 = max(0, x1), min(w, x2), max(0, y1), min(h, y2)
    if x2 <= x1 or y2 <= y1:
        report("M7-T06", name, False, f"empty or reversed ROI {box}")
        return
    crop = img[y1:y2, x1:x2]
    saved = cv2.imwrite(str(path.parent / f"roi_{tag}.png"), crop)
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    c_counts = lib.histogram(hsv)
    ref_counts = reference_counts(hsv)
    total = hsv.shape[0] * hsv.shape[1]
    report("M7-T06", name, c_counts == ref_counts and sum(c_counts) == total,
           f"image={w}x{h} roi=({x1},{y1},{x2},{y2}) size={hsv.shape[1]}x{hsv.shape[0]} "
           f"C={c_counts} ref={ref_counts} sum={sum(c_counts)}/{total} saved={saved}")


for tag, name, box in CROPS:
    real_crop(tag, name, box)

CAMERA_PATH = IMAGE_PATH.parent / "target_camera.jpeg"
for tag, name, box in [
    ("cam_circle", "camera: blue circle only", (258, 358, 368, 458)),
    ("cam_target", "camera: triangle with sheet", (183, 278, 460, 508)),
    ("cam_scene", "camera: whole photo with table and keyboard", (0, 0, 960, 720)),
]:
    real_crop(tag, name, box, CAMERA_PATH)

print(f"\n{sum(results)}/{len(results)} tests passed")
sys.exit(0 if all(results) else 1)