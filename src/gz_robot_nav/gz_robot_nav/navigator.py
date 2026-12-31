"""
Pure-Python navigation logic (no ROS imports) so it can be unit-tested and
reused. The ROS 2 node in nav_node.py just feeds it odometry + lidar data.

Behaviour is a small state machine:

    GO_TO_GOAL --(obstacle ahead)--> AVOID --(front clear)--> CLEAR --(passed it)--> GO_TO_GOAL
         |                                                                          |
         +---------------------- reached last waypoint ---------------------> DONE  <+

* GO_TO_GOAL: proportional controller on heading error and distance.
* AVOID:      stop and turn toward the side with more free space. The side is
              locked for the whole episode so the robot doesn't wiggle back and forth.
* CLEAR:      drive straight while the obstacle is still beside us, then a
              little longer, so we actually get past it before turning back.
"""
import math
from dataclasses import dataclass


def wrap_angle(a):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


@dataclass
class NavParams:
    max_linear: float = 0.4        # m/s
    max_angular: float = 1.5       # rad/s
    k_linear: float = 0.6          # P gain on distance
    k_angular: float = 2.0         # P gain on heading error
    goal_tolerance: float = 0.2    # m
    obstacle_dist: float = 0.55    # start avoiding when something is this close ahead
    clear_dist: float = 0.9        # front counts as clear beyond this
    side_clear_dist: float = 0.7   # obstacle counts as "passed" when the side is clear beyond this
    clear_time: float = 0.8        # extra straight driving after passing an obstacle (s)
    emergency_dist: float = 0.28   # anything this close within +-90 deg -> avoid


@dataclass
class ScanSectors:
    front: float
    left: float
    right: float
    nearest_side: float  # min range within +-90 deg


def scan_to_sectors(ranges, angle_min, angle_increment, range_max, range_min=0.0,
                    front_half_angle=math.radians(35)):
    """Reduce a LaserScan to the minimum distance in a few sectors (angles in robot frame, CCW +)."""
    front = left = right = side = range_max
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= 0.0 or r < range_min:   # invalid / too close to trust
            r = range_max
        a = wrap_angle(angle_min + i * angle_increment)
        if abs(a) <= front_half_angle:
            front = min(front, r)
        elif front_half_angle < a <= math.radians(100):
            left = min(left, r)
        elif -math.radians(100) <= a < -front_half_angle:
            right = min(right, r)
        if abs(a) <= math.pi / 2:
            side = min(side, r)
    return ScanSectors(front, left, right, side)


class Navigator:
    GO = "GO_TO_GOAL"
    AVOID = "AVOID"
    CLEAR = "CLEAR"
    DONE = "DONE"

    def __init__(self, waypoints, params=None):
        self.p = params or NavParams()
        self.waypoints = [tuple(w) for w in waypoints]
        self.index = 0
        self.state = self.GO if self.waypoints else self.DONE
        self.turn_dir = 1          # +1 = turn left (CCW), -1 = turn right
        self.clear_until = 0.0

    # ------------------------------------------------------------------ #
    @property
    def goal(self):
        return self.waypoints[self.index] if self.index < len(self.waypoints) else None

    def set_goals(self, waypoints):
        self.waypoints = [tuple(w) for w in waypoints]
        self.index = 0
        self.state = self.GO if self.waypoints else self.DONE

    # ------------------------------------------------------------------ #
    def step(self, x, y, yaw, sectors, t):
        """Return (linear_velocity, angular_velocity) for the current pose, scan and time."""
        p = self.p
        if self.state == self.DONE:
            return 0.0, 0.0

        gx, gy = self.goal
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        if dist < p.goal_tolerance:
            self.index += 1
            if self.index >= len(self.waypoints):
                self.state = self.DONE
                return 0.0, 0.0
            self.state = self.GO
            return 0.0, 0.0

        blocked = sectors.front < p.obstacle_dist or sectors.nearest_side < p.emergency_dist

        # ---- enter AVOID ----
        if self.state == self.GO and blocked:
            self.state = self.AVOID
            self.turn_dir = 1 if sectors.left >= sectors.right else -1

        # ---- AVOID: rotate in place until the way ahead is clear ----
        if self.state == self.AVOID:
            if sectors.front > p.clear_dist and sectors.nearest_side >= p.emergency_dist:
                self.state = self.CLEAR
                self.clear_until = t + p.clear_time
            else:
                return 0.0, self.turn_dir * 0.7 * p.max_angular

        # ---- CLEAR: drive straight past the obstacle ----
        if self.state == self.CLEAR:
            if blocked:
                self.state = self.AVOID          # keep the same turn direction
                return 0.0, self.turn_dir * 0.7 * p.max_angular
            # obstacle is on the opposite side of the way we turned
            obstacle_side = sectors.right if self.turn_dir > 0 else sectors.left
            if obstacle_side < p.side_clear_dist:
                self.clear_until = t + p.clear_time
            if t < self.clear_until:
                return 0.7 * p.max_linear, 0.0
            self.state = self.GO

        # ---- GO_TO_GOAL: P-control on heading and distance ----
        heading_err = wrap_angle(math.atan2(dy, dx) - yaw)
        w = clamp(p.k_angular * heading_err, -p.max_angular, p.max_angular)
        v = min(p.max_linear, p.k_linear * dist) * max(0.0, math.cos(heading_err))
        if sectors.front < p.clear_dist:     # slow down near obstacles
            v *= 0.5
        return v, w
