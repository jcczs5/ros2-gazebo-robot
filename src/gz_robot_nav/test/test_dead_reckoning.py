"""Unit tests for the wheel + gyro position estimate (no ROS needed)."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from gz_robot_nav.dead_reckoning import DeadReckoner  # noqa: E402


def drive(use_gyro, slip=1.1, dt=0.02):
    """Drive a 2 m square. While turning, the wheels report 10% more rotation than really happens."""
    est = DeadReckoner()
    x = y = yaw = 0.0           # truth
    ox = oy = oyaw = t = 0.0    # wheel odometry
    est.update_odom(ox, oy, oyaw)
    for _ in range(4):
        for v, w, seconds in ((0.4, 0.0, 5.0), (0.0, math.pi / 4, 2.0)):
            for _ in range(round(seconds / dt)):
                yaw += w * dt
                oyaw += w * slip * dt
                x, y = x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt
                ox, oy = ox + v * math.cos(oyaw) * dt, oy + v * math.sin(oyaw) * dt
                t += dt
                if use_gyro:
                    est.update_gyro(w, t)
                pose = est.update_odom(ox, oy, oyaw)
    return math.hypot(pose[0] - x, pose[1] - y)


def test_gyro_removes_heading_drift():
    assert drive(use_gyro=False) > 0.3
    assert drive(use_gyro=True) < 0.05


def test_without_gyro_follows_wheels():
    est = DeadReckoner()
    assert est.update_odom(1.0, 2.0, 0.5) == (1.0, 2.0, 0.5)
