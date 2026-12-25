import numpy as np
import pytest

from rover_sim.config import MapConfig
from rover_sim.grid import OccupancyGrid, bresenham


@pytest.mark.parametrize("end", [(5, 0), (0, 5), (-4, 3), (3, -7), (6, 6), (0, 0)])
def test_bresenham_is_connected(end):
    xs, ys = bresenham(0, 0, *end)
    assert (xs[0], ys[0]) == (0, 0)
    assert (xs[-1], ys[-1]) == end
    assert len(xs) == max(map(abs, end)) + 1
    assert np.abs(np.diff(xs)).max(initial=0) <= 1
    assert np.abs(np.diff(ys)).max(initial=0) <= 1


def test_ray_frees_the_path_and_marks_the_hit():
    grid = OccupancyGrid(MapConfig(inflate_m=0.0))
    grid.integrate_ray((10, 10), (15, 10))
    assert (grid.log_odds[10, 10:15] < 0).all()
    assert grid.log_odds[10, 15] == pytest.approx(0.55)
    assert np.count_nonzero(grid.log_odds) == 6


def test_log_odds_are_clamped():
    grid = OccupancyGrid()
    for _ in range(100):
        grid.integrate_ray((10, 10), (15, 10))
    assert grid.log_odds.min() == -3.0
    assert grid.log_odds.max() == 3.0


def test_rays_leaving_the_map_are_ignored():
    grid = OccupancyGrid()
    grid.integrate_ray((10, 10), (200, 10))
    grid.integrate_ray((-1, 10), (5, 10))
    assert not grid.log_odds.any()


def test_local_window_layout():
    grid = OccupancyGrid(MapConfig(inflate_m=0.0))
    grid.log_odds[95, 108] = 3.0  # 0.85 m ahead and 0.45 m below (10, 10)
    window = grid.local_window(10.0, 10.0, t=1.0)
    assert (window["width"], window["height"]) == (20, 20)
    assert (window["origin_x"], window["origin_y"]) == (9.0, 9.0)
    data = np.array(window["data"]).reshape(20, 20)
    assert [tuple(map(int, c)) for c in np.argwhere(data)] == [(5, 18)]


def test_local_window_outside_the_map_is_free():
    grid = OccupancyGrid()
    grid.log_odds[:] = 3.0
    data = np.array(grid.local_window(0.0, 0.0, t=0.0)["data"]).reshape(20, 20)
    assert data[10:, 10:].all()
    assert data.sum() == 100


def test_image_has_north_up():
    grid = OccupancyGrid()
    grid.log_odds[0, 0] = 3.0
    assert grid.to_image()[-1, 0] < 20
