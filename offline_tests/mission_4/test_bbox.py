"""M4: offline tests of the C/ctypes bridge (no drone). IDs follow the Mission 4 sheet."""
import ctypes
import math
import sys
from pathlib import Path

SOURCE = Path(__file__).resolve().parent.parent.parent / "source"
sys.path.insert(0, str(SOURCE))

from ctypes_bbox_bridge import BBoxLibrary

lib = BBoxLibrary(SOURCE / "bbox_metrics.dll")
results = []
SENT = -999.0   # sentinel written into the output buffers before each direct C call
REL_TOL = 1e-6  # declared tolerance: float32 arithmetic, relative


def report(test_id, name, passed, detail):
    results.append(passed)
    print(f"{'PASS' if passed else 'FAIL'} | {test_id} | {name} | {detail}")


def test_valid(test_id, name, boxes, expected_aspect, expected_area):
    """Valid input through the bridge: compare with independently computed values."""
    try:
        aspect, area = lib.metrics(boxes)
        diffs = [abs(a - e) for a, e in zip(aspect, expected_aspect)]
        diffs += [abs(a - e) for a, e in zip(area, expected_area)]
        passed = (
            len(aspect) == len(expected_aspect)
            and len(area) == len(expected_area)
            and all(math.isclose(a, e, rel_tol=REL_TOL) for a, e in zip(aspect, expected_aspect))
            and all(math.isclose(a, e, rel_tol=REL_TOL) for a, e in zip(area, expected_area))
        )
        report(test_id, name, passed,
               f"aspect={aspect} area={area} max_abs_diff={max(diffs):.3e} rel_tol={REL_TOL}")
    except Exception as err:
        report(test_id, name, False, repr(err))


def test_rejected(test_id, name, boxes, error_type, message):
    """Invalid input refused by the Python-side checks."""
    try:
        lib.metrics(boxes)
        report(test_id, name, False, "accepted, but should be rejected")
    except Exception as err:
        passed = isinstance(err, error_type) and message in str(err)
        report(test_id, name, passed, repr(err))


def call_c(flat, count, null=None):
    """Call the C function directly with sentinel-filled outputs.
    null can be 'boxes', 'aspect' or 'area' to pass a NULL pointer."""
    n = max(len(flat) // 4, 1)
    args = {
        "boxes": (ctypes.c_float * len(flat))(*flat),
        "aspect": (ctypes.c_float * n)(*([SENT] * n)),
        "area": (ctypes.c_float * n)(*([SENT] * n)),
    }
    aspect, area = args["aspect"], args["area"]
    if null:
        args[null] = None
    status = lib.lib.bbox_metrics(args["boxes"], count, args["aspect"], args["area"])
    return status, aspect, area


def direct(test_id, name, flat, count, expected, null=None):
    """Direct C call: check the status code and that outputs are unchanged."""
    status, aspect, area = call_c(flat, count, null)
    unchanged = True
    if null != "aspect":
        unchanged = unchanged and all(v == SENT for v in aspect)
    if null != "area":
        unchanged = unchanged and all(v == SENT for v in area)
    report(test_id, name, status == expected and unchanged,
           f"status={status} (expected {expected}), outputs unchanged={unchanged}")


# M4-T01 / M4-T02: normal inputs
test_valid("M4-T01", "10x10 square", [(0, 0, 10, 10)], [1.0], [100.0])
test_valid("M4-T02", "20x10 rectangle", [(1, 2, 21, 12)], [2.0], [200.0])

# M4-T03: zero width or height
test_rejected("M4-T03", "python: zero width", [(0, 0, 0, 10)], ValueError, "non-positive")
test_rejected("M4-T03", "python: zero height", [(0, 0, 10, 0)], ValueError, "non-positive")
direct("M4-T03", "C: zero width", [0, 0, 0, 10], 1, -3)
direct("M4-T03", "C: zero height", [0, 0, 10, 0], 1, -3)

# M4-T04: negative width or height
test_rejected("M4-T04", "python: negative width", [(10, 0, 0, 10)], ValueError, "non-positive")
test_rejected("M4-T04", "python: negative height", [(0, 10, 10, 0)], ValueError, "non-positive")
direct("M4-T04", "C: negative width", [10, 0, 0, 10], 1, -3)
direct("M4-T04", "C: negative height", [0, 10, 10, 0], 1, -3)

# M4-T05: NaN / infinity
test_rejected("M4-T05", "python: NaN", [(0, math.nan, 10, 10)], ValueError, "not a finite number")
test_rejected("M4-T05", "python: infinity", [(0, math.inf, 10, 10)], ValueError, "not a finite number")
direct("M4-T05", "C: NaN", [0, float("nan"), 10, 10], 1, -3)
direct("M4-T05", "C: +infinity", [0, 0, float("inf"), 10], 1, -3)
direct("M4-T05", "C: -infinity", [float("-inf"), 0, 10, 10], 1, -3)

# M4-T06: empty batch, NULL pointers, size overflow
test_rejected("M4-T06", "python: empty list", [], ValueError, "empty")
direct("M4-T06", "C: count 0", [0, 0, 10, 10], 0, -2)
direct("M4-T06", "C: count size overflow", [0, 0, 10, 10], 2**62, -2)
direct("M4-T06", "C: NULL boxes", [0, 0, 10, 10], 1, -1, null="boxes")
direct("M4-T06", "C: NULL aspect_out", [0, 0, 10, 10], 1, -1, null="aspect")
direct("M4-T06", "C: NULL area_out", [0, 0, 10, 10], 1, -1, null="area")

# M4-T07: mixed valid + invalid batch, ALL outputs must stay unchanged
direct("M4-T07", "C: valid, valid, invalid (last)",
       [0, 0, 10, 10, 0, 0, 20, 10, 0, 0, 5, 0], 3, -3)
direct("M4-T07", "C: invalid first, then valid",
       [0, 0, 0, 10, 0, 0, 10, 10], 2, -3)
direct("M4-T07", "C: valid, invalid, valid (middle)",
       [0, 0, 10, 10, 0, 0, 0, 10, 0, 0, 20, 10], 3, -3)
test_rejected("M4-T07", "python: one bad box among valid",
              [(0, 0, 10, 10), (0, 0, 0, 10)], ValueError, "non-positive")

# M4-T08: several valid boxes including a small positive near-boundary box
test_valid("M4-T08", "3 valid boxes incl. 1e-3 x 1e-3",
           [(0, 0, 10, 10), (0, 0, 1e-3, 1e-3), (5, 5, 25, 15)],
           [1.0, 1.0, 2.0], [100.0, 1e-6, 200.0])

# Extra: float32 limits (valid doubles, but invalid float32 results)
direct("EXTRA", "C: float overflow (width = inf)", [-3e38, 0, 3e38, 3e38], 1, -3)
direct("EXTRA", "C: area underflows to 0", [0, 0, 1e-30, 1e-30], 1, -3)
test_rejected("EXTRA", "python: 3 coordinates", [(0, 0, 10)], ValueError, "4 coordinates")

print(f"\n{sum(results)}/{len(results)} tests passed")
sys.exit(0 if all(results) else 1)