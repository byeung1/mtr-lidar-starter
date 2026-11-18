"""Coordinate conversions for GNSS-georeferenced GUI clicks."""
import math
import numpy as np
from .localization_math import rotation


def georeferenced_click(x, y, translation, quaternion):
    values = [x, y, *translation]
    if not all(math.isfinite(v) for v in values):
        raise ValueError('Coordinates must be finite')
    point = rotation(quaternion) @ np.array([x, y, 0.])+translation
    return float(point[0]), float(point[1])


def map_goal_to_world(x, y, translation, quaternion):
    """Inverse of the water-plane projection, for the sensor-only smoke probe."""
    if not all(math.isfinite(v) for v in (x, y, *translation)):
        raise ValueError('Coordinates must be finite')
    plane = rotation(quaternion)[:2, :2]
    if abs(np.linalg.det(plane)) < 1e-6:
        raise ValueError('Water plane is not projectable into the map')
    world = np.linalg.solve(plane, np.array([x, y])-np.asarray(translation)[:2])
    return float(world[0]), float(world[1])
