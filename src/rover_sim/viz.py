"""Saving maps as images."""

from __future__ import annotations

from pathlib import Path

from PIL import Image, ImageDraw

from rover_sim.geometry import Pose2D, relative_pose
from rover_sim.grid import OccupancyGrid
from rover_sim.lab import BOXES, START_POSE


def map_image(grid: OccupancyGrid, scale: int = 3) -> Image.Image:
    image = Image.fromarray(grid.to_image())
    return image.resize((image.width * scale, image.height * scale), Image.Resampling.NEAREST)


def overlay_walls(image: Image.Image, grid: OccupancyGrid) -> Image.Image:
    """Outline the real lab walls in red on a map that began at the lab's start pose."""
    cfg = grid.config
    pixels_per_m = image.width / (cfg.width * cfg.resolution)

    def to_pixel(x: float, y: float) -> tuple[float, float]:
        local = relative_pose(START_POSE, Pose2D(x, y, 0.0))
        return image.width / 2 + local.x * pixels_per_m, image.height / 2 - local.y * pixels_per_m

    result = image.convert("RGB")
    draw = ImageDraw.Draw(result)
    for x0, x1, y0, y1 in BOXES:
        corners = [to_pixel(*corner) for corner in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
        draw.polygon(corners, outline=(230, 40, 40), width=2)
    return result


def save_map(grid: OccupancyGrid, path: Path, walls: bool = False) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    image = map_image(grid)
    (overlay_walls(image, grid) if walls else image).save(path)
