"""Saving maps as images."""

from __future__ import annotations

from pathlib import Path

from PIL import Image

from rover_sim.grid import OccupancyGrid


def map_image(grid: OccupancyGrid, scale: int = 3) -> Image.Image:
    image = Image.fromarray(grid.to_image())
    return image.resize((image.width * scale, image.height * scale), Image.Resampling.NEAREST)


def save_map(grid: OccupancyGrid, path: Path, scale: int = 3) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    map_image(grid, scale).save(path)
