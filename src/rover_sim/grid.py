"""Log-odds occupancy grid with a bottom-left world origin."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from rover_sim.config import MapConfig


def bresenham(x0: int, y0: int, x1: int, y1: int) -> tuple[list[int], list[int]]:
    """Cells on the line from (x0, y0) to (x1, y1), both ends included."""
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    xs, ys = [x0], [y0]
    while x0 != x1 or y0 != y1:
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy
        xs.append(x0)
        ys.append(y0)
    return xs, ys


class OccupancyGrid:
    """Global map. ``log_odds[iy, ix]`` has row 0 at the bottom (y = 0)."""

    def __init__(self, config: MapConfig | None = None):
        self.config = config or MapConfig()
        self.log_odds = np.zeros((self.config.height, self.config.width), dtype=np.float32)

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        res = self.config.resolution
        return math.floor(x / res), math.floor(y / res)

    def in_bounds(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.config.width and 0 <= iy < self.config.height

    def _add(self, index: Any, delta: float) -> None:
        cfg = self.config
        self.log_odds[index] = np.maximum(
            np.minimum(self.log_odds[index] + delta, cfg.log_max), cfg.log_min
        )

    def integrate_ray(self, origin: tuple[int, int], hit: tuple[int, int]) -> None:
        """Lower the odds along a beam, then raise them at and around its end point."""
        if origin == hit or not (self.in_bounds(*origin) and self.in_bounds(*hit)):
            return
        cfg = self.config
        xs, ys = bresenham(*origin, *hit)
        self._add((ys[:-1], xs[:-1]), cfg.log_free)
        self._add((hit[1], hit[0]), cfg.log_occ)

        r = cfg.inflate_cells
        if r > 0:
            rows = slice(max(0, hit[1] - r), hit[1] + r + 1)
            cols = slice(max(0, hit[0] - r), hit[0] + r + 1)
            self._add((rows, cols), cfg.inflate_gain * cfg.log_occ)

    def probability(self) -> np.ndarray:
        return 1.0 / (1.0 + np.exp(-self.log_odds))

    def occupied(self) -> np.ndarray:
        return self.probability() >= self.config.occ_threshold

    def local_window(self, x: float, y: float, t: float) -> dict[str, Any]:
        """Robot-centred binary window, row-major from its bottom-left corner.

        Cells outside the global map are reported as free.
        """
        cfg = self.config
        n = cfg.local_cells
        origin_x, origin_y = x - 0.5 * cfg.local_size_m, y - 0.5 * cfg.local_size_m
        centres = (np.arange(n) + 0.5) * cfg.resolution
        ix = np.floor((origin_x + centres) / cfg.resolution).astype(int)
        iy = np.floor((origin_y + centres) / cfg.resolution).astype(int)
        inside = np.outer((iy >= 0) & (iy < cfg.height), (ix >= 0) & (ix < cfg.width))
        cells = self.log_odds[np.ix_(np.clip(iy, 0, cfg.height - 1), np.clip(ix, 0, cfg.width - 1))]
        threshold = math.log(cfg.occ_threshold / (1.0 - cfg.occ_threshold))
        data = (inside & (cells >= threshold)).astype(int)
        return {
            "width": n,
            "height": n,
            "resolution": cfg.resolution,
            "origin_x": origin_x,
            "origin_y": origin_y,
            "timestamp": t,
            "data": data.ravel().tolist(),
        }

    def to_image(self) -> np.ndarray:
        """8-bit image with north up: white is free, black is occupied."""
        return np.flipud(255.0 * (1.0 - self.probability())).astype(np.uint8)
