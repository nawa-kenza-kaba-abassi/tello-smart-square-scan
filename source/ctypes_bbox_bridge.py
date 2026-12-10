"""MANDATORY Mission 4: call a small C bounding-box kernel via ctypes.

Never move UDP, takeoff/land, threads, Tkinter or YOLO into C.
Python allocates every buffer; C only borrows the addresses and never frees them.
"""
from __future__ import annotations
import ctypes
import math
from pathlib import Path


class BBoxLibrary:
    def __init__(self, path):
        # Load the exact DLL. Python and the DLL must both be 64-bit.
        self.lib = ctypes.CDLL(str(Path(path).resolve()))
        float_ptr = ctypes.POINTER(ctypes.c_float)
        self.lib.bbox_metrics.argtypes = [float_ptr, ctypes.c_size_t, float_ptr, float_ptr]
        self.lib.bbox_metrics.restype = ctypes.c_int

    def metrics(self, boxes, verify=True):
        """boxes: list of (x1,y1,x2,y2); return aspect ratio and area lists.

        verify=True also recomputes the results in Python and compares them.
        Use verify=False to time the complete C/ctypes path without that check.
        """
        # Python-side validation, before any native call.
        if not boxes:
            raise ValueError("boxes list cannot be empty")
        for box in boxes:
            if len(box) != 4:
                raise ValueError(f"box {box} does not have 4 coordinates")
            for coord in box:
                if not isinstance(coord, (int, float)) or not math.isfinite(coord):
                    raise ValueError(f"box coordinate {coord} is not a finite number")
            if box[2] <= box[0] or box[3] <= box[1]:
                raise ValueError(f"box {box} has non-positive width or height")

        # Pack the boxes into one flat float32 array.
        count = len(boxes)
        flat = []
        for box in boxes:
            flat.extend(box)
        if len(flat) != count * 4:
            raise ValueError("packed buffer length does not match count * 4")

        # These three arrays stay alive until the synchronous C call returns.
        c_boxes = (ctypes.c_float * (count * 4))(*flat)
        c_aspect = (ctypes.c_float * count)()
        c_area = (ctypes.c_float * count)()

        status = self.lib.bbox_metrics(c_boxes, count, c_aspect, c_area)
        if status != 0:
            # Outputs are not read when the status is not 0.
            raise RuntimeError(f"C function returned error code {status}")

        if verify:
            # Reference computed from the float32 values actually sent to C.
            for i in range(count):
                x1, y1, x2, y2 = c_boxes[i * 4:i * 4 + 4]
                width = x2 - x1
                height = y2 - y1
                ref_aspect = width / height
                ref_area = width * height
                if not math.isclose(ref_aspect, c_aspect[i], rel_tol=1e-6, abs_tol=0.0):
                    raise AssertionError(
                        f"Aspect ratio mismatch for box {boxes[i]}: "
                        f"expected {ref_aspect}, got {c_aspect[i]}")
                if not math.isclose(ref_area, c_area[i], rel_tol=1e-6, abs_tol=0.0):
                    raise AssertionError(
                        f"Area mismatch for box {boxes[i]}: "
                        f"expected {ref_area}, got {c_area[i]}")

        return list(c_aspect), list(c_area)