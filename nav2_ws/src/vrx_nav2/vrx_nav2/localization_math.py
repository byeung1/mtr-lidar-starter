"""WGS84 and rigid-body conversions, independent of ROS."""
import math
import numpy as np


def rotation(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(q).all() or norm < .5 or norm > 1.5:
        raise ValueError('invalid orientation quaternion')
    x, y, z, w = q / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def ecef(latitude, longitude, altitude):
    if not all(math.isfinite(v) for v in (latitude, longitude, altitude)) or abs(latitude) > 90 or abs(longitude) > 180:
        raise ValueError('invalid GPS fix')
    lat, lon = math.radians(latitude), math.radians(longitude)
    e2 = 6.69437999014e-3
    n = 6378137. / math.sqrt(1-e2*math.sin(lat)**2)
    return np.array([(n+altitude)*math.cos(lat)*math.cos(lon),
                     (n+altitude)*math.cos(lat)*math.sin(lon),
                     (n*(1-e2)+altitude)*math.sin(lat)])


def enu_rotation(latitude, longitude):
    lat, lon = math.radians(latitude), math.radians(longitude)
    return np.array([[-math.sin(lon), math.cos(lon), 0.],
                     [-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)],
                     [math.cos(lat)*math.cos(lon), math.cos(lat)*math.sin(lon), math.sin(lat)]])


def antenna_to_hull(enu, initial_lever, orientation, lever, local_rotation):
    return local_rotation @ (np.asarray(enu)+initial_lever-rotation(orientation) @ lever)


def matrix_quaternion(r):
    """Unit XYZW quaternion for a proper 3-D rotation matrix."""
    r = np.asarray(r, dtype=float)
    if r.shape != (3, 3) or not np.isfinite(r).all() or not np.allclose(r.T @ r, np.eye(3), atol=1e-6) or np.linalg.det(r) < 0:
        raise ValueError('invalid rotation matrix')
    q = np.zeros(4)
    if np.trace(r) > 0:
        s = 2*math.sqrt(1+np.trace(r))
        q[:] = [(r[2, 1]-r[1, 2])/s, (r[0, 2]-r[2, 0])/s, (r[1, 0]-r[0, 1])/s, s/4]
    else:
        i = int(np.argmax(np.diag(r)))
        j, k = (i+1) % 3, (i+2) % 3
        s = 2*math.sqrt(1+r[i, i]-r[j, j]-r[k, k])
        q[i], q[j], q[k], q[3] = s/4, (r[j, i]+r[i, j])/s, (r[k, i]+r[i, k])/s, (r[k, j]-r[j, k])/s
    return q/np.linalg.norm(q)


def georeferenced_alignment(world_reference, gps_fix, initial_lever, yaw0):
    """Gazebo ENU world -> sensor map using a surveyed reference and sensor datum.

    No model position is needed. Reference/fix are (latitude, longitude,
    ellipsoid altitude); initial_lever is the IMU-rotated GPS mounting offset.
    The world must use ENU axes and heading_deg=0, as Sydney Regatta does.
    """
    world_origin, datum = ecef(*world_reference), ecef(*gps_fix)
    local = rotation([0., 0., math.sin(-yaw0/2), math.cos(-yaw0/2)])
    datum_enu = enu_rotation(*gps_fix[:2])
    r = local @ datum_enu @ enu_rotation(*world_reference[:2]).T
    t = local @ (datum_enu @ (world_origin-datum)+initial_lever)
    return t, matrix_quaternion(r)


class InputFreshness:
    """An EKF heartbeat must never stand in for advancing sensor observations."""
    def __init__(self):
        self.samples = {}

    def accept(self, name, stamp, wall, now):
        if not all(math.isfinite(v) for v in (stamp, wall, now)) or not -.1 <= now-stamp <= .5:
            return False
        if name in self.samples and stamp <= self.samples[name][0]:
            return False
        self.samples[name] = stamp, wall
        return True

    def ready(self, wall, now):
        return all(name in self.samples and 0 <= wall-self.samples[name][1] <= .75
                   and -.1 <= now-self.samples[name][0] <= .5 for name in ('imu', 'gps'))


class GyroLowPass:
    def __init__(self, tau=.3):
        self.tau, self.value, self.stamp = tau, None, None

    def update(self, value, stamp):
        value = np.asarray(value, dtype=float)
        if self.value is None or stamp-self.stamp > .5:
            self.value = value.copy()
        elif stamp > self.stamp:
            self.value += (1.-math.exp(-(stamp-self.stamp)/self.tau))*(value-self.value)
        self.stamp = stamp
        return self.value.copy()
