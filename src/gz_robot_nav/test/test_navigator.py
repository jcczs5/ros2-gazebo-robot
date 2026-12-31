"""
Unit test for the navigation logic WITHOUT ROS or Gazebo.

A tiny 2D simulator (unicycle robot + ray-cast lidar) recreates the same
obstacle course as worlds/obstacle_course.sdf and checks that the robot
visits every waypoint without hitting anything.

Run:  python3 -m pytest test/test_navigator.py -v     (or just: python3 test/test_navigator.py)
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from gz_robot_nav.navigator import Navigator, scan_to_sectors  # noqa: E402

# Same layout as the Gazebo world ------------------------------------------
ARENA = 5.0                                   # walls at x,y = +-5
BOXES = [  # (cx, cy, size_x, size_y)
    (1.75, 0.0, 0.6, 1.0),
    (0.25, 3.2, 1.0, 0.6),
    (-1.5, -1.5, 0.6, 0.6),
]
CYLINDERS = [  # (cx, cy, radius)
    (3.5, 1.75, 0.3),
    (-3.0, 0.0, 0.4),
]
WAYPOINTS = [(3.5, 0.0), (3.5, 3.5), (-3.0, 3.0), (-3.0, -3.0), (0.0, 0.0)]
ROBOT_RADIUS = 0.22
RANGE_MAX = 8.0


def ray_box(ox, oy, dx, dy, b):
    cx, cy, sx, sy = b
    tmin, tmax = -math.inf, math.inf
    for o, d, lo, hi in ((ox, dx, cx - sx / 2, cx + sx / 2), (oy, dy, cy - sy / 2, cy + sy / 2)):
        if abs(d) < 1e-12:
            if o < lo or o > hi:
                return math.inf
        else:
            t1, t2 = (lo - o) / d, (hi - o) / d
            tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
    return tmin if tmax >= tmin > 0 else math.inf


def ray_circle(ox, oy, dx, dy, c):
    cx, cy, r = c
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    disc = b * b - (fx * fx + fy * fy - r * r)
    if disc < 0:
        return math.inf
    t = -b - math.sqrt(disc)
    return t if t > 0 else math.inf


def lidar(x, y, yaw, n=360):
    ranges = []
    for i in range(n):
        a = -math.pi + i * 2 * math.pi / n
        dx, dy = math.cos(yaw + a), math.sin(yaw + a)
        best = RANGE_MAX
        for wall in ((0, ARENA, 2 * ARENA, 0.1), (0, -ARENA, 2 * ARENA, 0.1),
                     (ARENA, 0, 0.1, 2 * ARENA), (-ARENA, 0, 0.1, 2 * ARENA)):
            best = min(best, ray_box(x, y, dx, dy, wall))
        for b in BOXES:
            best = min(best, ray_box(x, y, dx, dy, b))
        for c in CYLINDERS:
            best = min(best, ray_circle(x, y, dx, dy, c))
        ranges.append(best if best >= 0.12 else math.inf)
    return ranges, -math.pi, 2 * math.pi / n


def clearance(x, y):
    d = min(ARENA - abs(x), ARENA - abs(y))
    for cx, cy, sx, sy in BOXES:
        qx, qy = max(abs(x - cx) - sx / 2, 0), max(abs(y - cy) - sy / 2, 0)
        d = min(d, math.hypot(qx, qy))
    for cx, cy, r in CYLINDERS:
        d = min(d, math.hypot(x - cx, y - cy) - r)
    return d


def run(max_time=300.0, dt=0.05):
    nav = Navigator(WAYPOINTS)
    x = y = yaw = 0.0
    t, min_clear, path = 0.0, math.inf, []
    while t < max_time and nav.state != Navigator.DONE:
        ranges, amin, ainc = lidar(x, y, yaw)
        v, w = nav.step(x, y, yaw, scan_to_sectors(ranges, amin, ainc, RANGE_MAX), t)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
        t += dt
        min_clear = min(min_clear, clearance(x, y))
        path.append((x, y))
    return nav, t, min_clear, path


def test_visits_all_waypoints_without_collision():
    nav, t, min_clear, _ = run()
    assert nav.state == Navigator.DONE, f"only reached {nav.index}/{len(WAYPOINTS)} waypoints in {t:.0f}s"
    assert min_clear > ROBOT_RADIUS, f"collision: clearance {min_clear:.2f} m"


if __name__ == "__main__":
    nav, t, min_clear, path = run()
    print(f"state={nav.state} waypoints={nav.index}/{len(WAYPOINTS)} time={t:.1f}s "
          f"min_clearance={min_clear:.2f} m (robot radius {ROBOT_RADIUS})")
