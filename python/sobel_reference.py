
from __future__ import annotations

import numpy as np

WIDTH = HEIGHT = 128


def sobel(image: np.ndarray, threshold: int = 128) -> dict[str, np.ndarray]:
    
    image = np.asarray(image)
    if image.shape != (HEIGHT, WIDTH) or image.dtype != np.uint8:
        raise ValueError("Expected exactly 128 by 128 uint8 raster pixels")
    if (not isinstance(threshold, (int, np.integer))
            or isinstance(threshold, (bool, np.bool_))
            or not 0 <= threshold <= 65535):
        raise ValueError("Threshold must be an unsigned 16-bit integer")

    windows = np.lib.stride_tricks.sliding_window_view(image.astype(np.int32), (3, 3))
    kernel_x = np.array([[-1, 0, 1], [-2, 0, 2], [-1, 0, 1]], dtype=np.int32)
    kernel_y = np.array([[-1, -2, -1], [0, 0, 0], [1, 2, 1]], dtype=np.int32)
    gx = np.einsum("ijmn,mn->ij", windows, kernel_x)
    gy = np.einsum("ijmn,mn->ij", windows, kernel_y)
    magnitude = np.abs(gx) + np.abs(gy)
    edge = np.zeros((HEIGHT, WIDTH), dtype=bool)
    edge[1:-1, 1:-1] = magnitude >= threshold
    return dict(gx=gx.astype(np.int16), gy=gy.astype(np.int16),
                magnitude=magnitude.astype(np.uint16), edge=edge)
