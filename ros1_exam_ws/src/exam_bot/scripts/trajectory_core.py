#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Geometry and small helpers for the two-T trajectory controller.

Everything in this module is pure Python / NumPy-free so that it can be unit
tested without a running ROS master or Gazebo.

Coordinate convention
---------------------
The plan is expressed as offsets from the pose at which the controller starts.
+offset_x is world +x and +offset_y is world +y.  The robot is spawned facing
+y (yaw = +pi/2); therefore the "stem" of each T is drawn while driving in
+y and the "top bar" is drawn while driving along x.
"""

import math

#: Size of each letter T (metres).
STEM_HEIGHT = 1.0
BAR_HALF_WIDTH = 0.45
#: x offset (relative to T1 stem start) of the second T's stem.
T2_OFFSET_X = 1.8

#: Ordered list of waypoints (label, dx, dy) relative to the start pose.
#: The path is drawn as: stem up, left half of bar, back to junction, right
#: half of bar, back to junction.  All turns are made in place so no extra
#: ground track is produced while rotating.  A transfer leg then takes the
#: robot to the second stem and the same pattern is repeated.
PLAN = [
    ("T1 stem: bottom -> junction", 0.0, STEM_HEIGHT),
    ("T1 bar: junction -> left end", -BAR_HALF_WIDTH, STEM_HEIGHT),
    ("T1 bar: left end -> junction", 0.0, STEM_HEIGHT),
    ("T1 bar: junction -> right end", BAR_HALF_WIDTH, STEM_HEIGHT),
    ("T1 bar: right end -> junction", 0.0, STEM_HEIGHT),
    ("Transfer: retrace T1 stem to bottom", 0.0, 0.0),
    ("Transfer: drive to T2 stem bottom", T2_OFFSET_X, 0.0),
    ("T2 stem: bottom -> junction", T2_OFFSET_X, STEM_HEIGHT),
    ("T2 bar: junction -> left end", T2_OFFSET_X - BAR_HALF_WIDTH, STEM_HEIGHT),
    ("T2 bar: left end -> junction", T2_OFFSET_X, STEM_HEIGHT),
    ("T2 bar: junction -> right end", T2_OFFSET_X + BAR_HALF_WIDTH, STEM_HEIGHT),
    ("T2 bar: right end -> junction", T2_OFFSET_X, STEM_HEIGHT),
]

#: Waypoints that belong to the two letters (transfers are everything else).
T1_SEGMENTS = [
    ((0.0, 0.0), (0.0, STEM_HEIGHT)),
    ((0.0, STEM_HEIGHT), (-BAR_HALF_WIDTH, STEM_HEIGHT)),
    ((0.0, STEM_HEIGHT), (BAR_HALF_WIDTH, STEM_HEIGHT)),
]
T2_SEGMENTS = [
    ((T2_OFFSET_X, 0.0), (T2_OFFSET_X, STEM_HEIGHT)),
    ((T2_OFFSET_X, STEM_HEIGHT), (T2_OFFSET_X - BAR_HALF_WIDTH, STEM_HEIGHT)),
    ((T2_OFFSET_X, STEM_HEIGHT), (T2_OFFSET_X + BAR_HALF_WIDTH, STEM_HEIGHT)),
]
TRANSFER_SEGMENTS = [
    ((0.0, STEM_HEIGHT), (0.0, 0.0)),
    ((0.0, 0.0), (T2_OFFSET_X, 0.0)),
]


def normalize_angle(angle):
    """Wrap an angle to (-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


def quaternion_to_yaw(x, y, z, w):
    """Yaw (rotation around Z) of a quaternion, without importing tf."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def clamp(value, low, high):
    return max(low, min(high, value))


def speed_for_distance(distance, stop_distance, slow_distance, max_linear):
    """Smooth speed profile used by the waypoint controller.

    Zero below ``stop_distance``, ``max_linear`` above ``slow_distance`` and a
    smoothstep interpolation in between.  This is what makes the robot creep
    into each waypoint instead of overshooting it.
    """
    if distance <= stop_distance:
        return 0.0
    if distance >= slow_distance:
        return max_linear
    frac = (distance - stop_distance) / (slow_distance - stop_distance)
    return max_linear * frac * frac * (3.0 - 2.0 * frac)


def plan_joint_angles(plan=None):
    """Return yaw (world rad) of every straight leg of the plan.

    Useful for documentation, plots and validating the plan in unit tests.
    The first leg starts at the origin and points along +y.
    """
    if plan is None:
        plan = PLAN
    angles = []
    prev = (0.0, 0.0)
    for _label, x, y in plan:
        dx, dy = x - prev[0], y - prev[1]
        if math.hypot(dx, dy) > 1e-9:
            angles.append(math.atan2(dy, dx))
        prev = (x, y)
    return angles


def plan_length(plan=None):
    """Total length of the commanded polyline (including retraced parts)."""
    if plan is None:
        plan = PLAN
    total = 0.0
    prev = (0.0, 0.0)
    for _label, x, y in plan:
        total += math.hypot(x - prev[0], y - prev[1])
        prev = (x, y)
    return total
