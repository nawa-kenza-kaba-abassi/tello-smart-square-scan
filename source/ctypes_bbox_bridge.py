"""MANDATORY Mission 4 (starter): call a small C bounding-box kernel via ctypes.

Never move UDP, takeoff/land, threads, Tkinter or YOLO into C.
Students complete interface declaration, array conversion and status checks.
"""
from __future__ import annotations
import ctypes
from pathlib import Path

class BBoxLibrary:
    def __init__(self, path):
        self.lib = ctypes.CDLL(str(Path(path).resolve()))
        # TODO: set bbox_metrics argtypes (float*, size_t, float*, float*)
        # TODO: set bbox_metrics restype to ctypes.c_int

    def metrics(self, boxes):
        """boxes: list of (x1,y1,x2,y2); return aspect ratio and area lists."""
        # TODO: reject empty/invalid boxes; allocate contiguous float buffers.
        # TODO: keep inputs alive; call library; check status; compare to Python.
        raise NotImplementedError('Implement the bounded C/ctypes bridge')
