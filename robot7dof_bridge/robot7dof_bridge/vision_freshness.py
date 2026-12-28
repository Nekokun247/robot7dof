"""Capture-time freshness contract for vision publishers and ROS consumers.

Use the shared ROS clock for capture age, monotonic time for elapsed time
after receipt. Unknown, invalid and materially future stamps are not fresh.
These are software data-quality limits, not certified safety limits.
"""
import math

FUTURE_TOL_S = 0.03
TARGET_MAX_AGE_S = 0.35
OBSTACLE_MAX_AGE_S = 0.20
SCENE_INPUT_MAX_AGE_S = 0.25


def capture_age_s(stamp, now_ros):
    try:
        stamp, now_ros = float(stamp), float(now_ros)
    except (TypeError, ValueError, OverflowError):
        return None
    if not (math.isfinite(stamp) and math.isfinite(now_ros)) or stamp <= 0 or now_ros <= 0:
        return None
    age = now_ros - stamp
    return max(0.0, age) if age >= -FUTURE_TOL_S else None


def result_capture_stamp(data):
    """Oldest contributing image; legacy messages carry only 'stamp'."""
    try:
        stamp = float(data["stamp"])
        oldest = float(data.get("capture_stamp", stamp))
    except (KeyError, TypeError, ValueError, OverflowError, AttributeError):
        return None
    if not (math.isfinite(stamp) and math.isfinite(oldest)) or min(stamp, oldest) <= 0:
        return None
    return min(stamp, oldest)


def fresh_age(stamp, now_ros, max_age_s):
    age = capture_age_s(stamp, now_ros)
    if age is None or not math.isfinite(max_age_s) or max_age_s <= 0 or age > max_age_s:
        return None
    return age


def newer_capture(stamp, last_stamp, now_ros):
    """Ignore duplicates/out-of-order frames; accept a valid new ROS epoch."""
    return last_stamp is None or stamp > last_stamp or last_stamp > now_ros + FUTURE_TOL_S


def age_since_receive(age_at_receive, received_mono, now_mono):
    if age_at_receive is None or received_mono <= 0 or now_mono < received_mono:
        return float("inf")
    return age_at_receive + (now_mono - received_mono)
