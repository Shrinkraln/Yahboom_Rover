"""Fixed 2 m workspace. Map +X is right, +Y is up. Start facing +Y."""
import math

START = .8
START_YAW = math.pi / 2
SIDE = 2.
EDGE = .20
SIZE = 100
GRID_SIZES = (40, SIZE)
RES = SIDE/SIZE


def anchor(tx, ty, yaw):
    """Transform from the SLAM frame to map, given the first odom pose in SLAM."""
    angle = START_YAW - yaw
    c, s = math.cos(angle), math.sin(angle)
    return START-c*tx+s*ty, START-s*tx-c*ty, angle


def survey_pose(forward, left, yaw):
    """Start-relative /survey/odom to physical map (metres, radians)."""
    return START-left, START+forward, START_YAW+yaw


def transform_origin(transform, geometry):
    x, y, a = transform
    ox, oy, yaw, res = geometry
    c, s = math.cos(a), math.sin(a)
    return x+c*ox-s*oy, y+s*ox+c*oy, a+yaw, res


def scan_geometry(msg):
    n = len(msg.ranges)
    return n in (361, 721) and math.isclose(msg.angle_increment, math.tau/(n-1), abs_tol=1e-5)


def reverse_x3(msg, reverse=True):
    """For the clockwise X3, check whether to switch to ROS order (-pi to +pi).

    The middle ray stays forward. Only raw MCU sweeps use this conversion, never
    /mapping_scan or map-frame hits. Do not mutate shared subscriber data.
    """
    return (reverse and len(msg.ranges) in (361, 721)
            and getattr(getattr(msg, "header", None), "frame_id", "") == "laser_frame"
            and math.isclose(msg.angle_min, -math.pi, abs_tol=1e-4)
            and scan_geometry(msg))


def add_scan_direction(parser):
    import argparse
    parser.add_argument("--reverse-scan", action=argparse.BooleanOptionalAction, default=True,
                        help="默认修正原始 X3 左右镜像。上游已修正时用 --no-reverse-scan")
