"""Planar symmetry (radians), independent of ROS and OpenCV."""
import math


def wrap_period(angle, period):
    return (angle + period / 2) % period - period / 2


def square_yaw(angle):
    """Deterministic representative for a confirmed square face."""
    return wrap_period(angle, math.pi / 2)


def square_delta(angle, reference):
    """Shortest physically distinct change (<=45 degrees)."""
    return square_yaw(angle - reference)
