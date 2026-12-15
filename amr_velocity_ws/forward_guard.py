"""Stationary preflight and continuous scan gate for supervised straight tests.
No motor or ROS I/O. Distances are metres; angles are radians in laser_link.
A pass is a sampling check, not a guarantee of free space outside the scan plane.
"""
import numpy as np


def check_scan(ranges, angles, age, required, minimum=.15, maximum=12.):
    """Return a reason and nearest observed forward distance from base_link.

    Use required=2.0 for preflight, .70 for the in-motion stop margin.
    The caller must stop on any result other than PASS, including missing scans.
    """
    r = np.asarray(ranges, dtype=float)
    a = np.asarray(angles, dtype=float)
    if not np.isfinite(age) or not 0 <= age < .32:
        return 'STALE', None
    if (r.ndim != 1 or a.shape != r.shape or r.size < 100 or
            not np.isfinite(a).all() or not .70 <= required <= 2.0 or
            not 0 < minimum < maximum <= 12.):
        return 'INVALID', None
    valid = np.isfinite(r) & (r >= minimum) & (r < maximum)
    x = r[valid]*np.cos(a[valid]) + .1225
    y = r[valid]*np.sin(a[valid])
    corridor = x[(x > .205) & (np.abs(y) < .34)]
    nearest = float(corridor.min()) if corridor.size else None
    if nearest is not None and nearest < required:
        return 'OBSTACLE', nearest
    if valid.sum() < 100:
        return 'SCAN_LOSS', nearest
    # A cluster on one side must not certify the centre or the other side.
    # Require current positive evidence across the central 40 degrees.
    front = np.abs(a) < np.deg2rad(20)
    hits = np.rad2deg(a[front & valid])
    counts = np.histogram(hits, bins=[-20,-10,-2,2,10,20])[0]
    if nearest is None or hits.size < 10 or np.any(counts == 0):
        return 'SPARSE_FRONT', nearest
    return 'PASS', nearest


def check_message(msg, age, required):
    angles = msg.angle_min + np.arange(len(msg.ranges))*msg.angle_increment
    return check_scan(msg.ranges, angles, age, required, msg.range_min, msg.range_max)
