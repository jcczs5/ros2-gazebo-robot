"""
Position estimate from wheel odometry + gyro (pure Python, no ROS imports).

Wheels slip a little whenever the robot turns, so the heading from wheel
odometry slowly goes wrong, and every metre driven after that adds position
error. A gyro measures the turning directly. So: take the distance driven from
the wheels and the heading from the gyro.
"""
import math


class DeadReckoner:
    MAX_GAP = 0.5       # s, ignore gyro gaps longer than this

    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self.has_gyro = False
        self.last_gyro_t = None
        self.last_odom = None       # (x, y, yaw) from the wheels
        self.last_yaw = 0.0         # our heading at the previous odometry message

    def update_gyro(self, yaw_rate, t):
        """yaw_rate in rad/s, t in s."""
        if self.last_gyro_t is not None and 0.0 < t - self.last_gyro_t < self.MAX_GAP:
            self.yaw += yaw_rate * (t - self.last_gyro_t)
        self.last_gyro_t = t
        self.has_gyro = True

    def update_odom(self, x, y, yaw):
        """Feed a wheel odometry pose. Returns the corrected (x, y, yaw)."""
        if not self.has_gyro:                   # no gyro: trust the wheels
            self.x, self.y, self.yaw = x, y, yaw
        elif self.last_odom is not None:
            ox, oy, oyaw = self.last_odom
            mid = oyaw + math.remainder(yaw - oyaw, math.tau) / 2
            forward = (x - ox) * math.cos(mid) + (y - oy) * math.sin(mid)
            heading = (self.last_yaw + self.yaw) / 2
            self.x += forward * math.cos(heading)
            self.y += forward * math.sin(heading)
        self.last_odom = (x, y, yaw)
        self.last_yaw = self.yaw
        return self.x, self.y, self.yaw
