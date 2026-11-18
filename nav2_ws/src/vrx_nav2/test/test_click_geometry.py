import math
import pytest
from vrx_nav2.click_geometry import georeferenced_click, map_goal_to_world


def test_identity_georeference():
    assert georeferenced_click(4., 2., (0., 0., 0.), (0., 0., 0., 1.)) == (4., 2.)


@pytest.mark.parametrize('x,y', [(4., 0.), (7., 3.), (-2., -5.)])
def test_map_goal_roundtrip(x, y):
    t, q = (12., 45., 1.3), (0., 0., math.sin(.5), math.cos(.5))
    wx, wy = map_goal_to_world(x, y, t, q)
    assert georeferenced_click(wx, wy, t, q) == pytest.approx((x, y))


def test_invalid_world_click():
    with pytest.raises(ValueError):
        georeferenced_click(math.nan, 0., (0., 0., 0.), (0., 0., 0., 1.))


def test_unprojectable_water_plane_is_rejected():
    with pytest.raises(ValueError, match='not projectable'):
        map_goal_to_world(0., 0., (0., 0., 0.), (math.sin(math.pi/4), 0., 0., math.cos(math.pi/4)))


def test_water_plane_projection_with_tilt_and_inverse():
    translation, q = (12., -4., .3), (.1, -.2, .3, .92736185)
    x, y = georeferenced_click(50., -30., translation, q)
    assert map_goal_to_world(x, y, translation, q) == pytest.approx((50., -30.))
    with pytest.raises(ValueError):
        georeferenced_click(float('nan'), 0., translation, q)
