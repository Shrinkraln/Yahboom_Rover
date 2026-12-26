"""Fixed 2 m workspace. The initial heading defines +X and left defines +Y."""
import math

START = .8
SIDE = 2.
SIZE = 40
RES = SIDE/SIZE


def anchor(tx, ty, yaw):
    """Transform from the SLAM frame to map, given the first odom pose in SLAM."""
    c, s = math.cos(yaw), math.sin(yaw)
    return START-c*tx-s*ty, START+s*tx-c*ty, -yaw


def transform_origin(transform, geometry):
    x, y, a = transform
    ox, oy, yaw, res = geometry
    c, s = math.cos(a), math.sin(a)
    return x+c*ox-s*oy, y+s*ox+c*oy, a+yaw, res
