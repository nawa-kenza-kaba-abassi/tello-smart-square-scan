"""Advanced Mission 7 starter: ctypes bridge for a ten-category HSV colour histogram DLL (not equally spaced hue bins).

Do not move drone communication or flight safety into C. C is used only for a
small image calculation on the laptop.
"""
from __future__ import annotations
import ctypes
import numpy as np
from pathlib import Path

API_VERSION = 1
BINS = 10

class ColourLibrary:
    def __init__(self, library_path):
        self.path = Path(library_path)
        self.lib = ctypes.CDLL(str(self.path))
        self.lib.colour_api_version.argtypes = []
        self.lib.colour_api_version.restype = ctypes.c_int
        self.lib.colour_histogram.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t, ctypes.POINTER(ctypes.c_uint64), ctypes.c_size_t]
        self.lib.colour_histogram.restype = ctypes.c_int
        version = self.lib.colour_api_version()
        if version != API_VERSION:
            raise RuntimeError(f"Colour library API version mismatch: expected {API_VERSION}, got {version}")

    def histogram(self, hsv_uint8):
        """Return 10 integer counts for a contiguous HxWx3 uint8 HSV array."""
        if not isinstance(hsv_uint8, np.ndarray):
            raise ValueError("Input must be a numpy array.")
        if hsv_uint8.dtype != np.uint8:
            raise ValueError("Input array must be of type uint8.")
        if hsv_uint8.ndim != 3:
            raise ValueError("Input array must be 3-dimensional (HxWx3).")
        if hsv_uint8.shape[2] != 3:
            raise ValueError("Input array must have 3 channels (HxWx3).")
        if hsv_uint8.size == 0:
            raise ValueError("Input array must not be empty.")
        arr = np.ascontiguousarray(hsv_uint8)
        counts = (ctypes.c_uint64 * BINS)()
        ptr = arr.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8))
        status = self.lib.colour_histogram(ptr, arr.nbytes, counts, BINS)
        if status != 0:
            raise RuntimeError("Failed to compute colour histogram, error code: {}".format(status))
        return list(counts)

