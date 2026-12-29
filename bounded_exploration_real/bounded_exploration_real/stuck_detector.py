"""Detect a robot that has not moved for a while (no new SLAM scans)."""

import math


class StuckDetector:
    """Reports `stuck` once the pose stayed within (min_move_m, min_turn_rad) of
    an anchor pose for longer than window_s. Any larger motion moves the anchor.

    slam_toolbox only adds a scan after minimum_travel_distance/heading, so a
    robot that stands still never refreshes the map: a phantom obstacle written
    into /map earlier stays there and keeps blocking the path.
    """

    def __init__(self, window_s, min_move_m, min_turn_rad):
        self.window_s = float(window_s)
        self.min_move_m = float(min_move_m)
        self.min_turn_rad = float(min_turn_rad)
        self.anchor = None  # (t, x, y, yaw)

    def reset(self, t=None, x=None, y=None, yaw=None):
        self.anchor = None if t is None else (t, x, y, yaw)

    def update(self, t, x, y, yaw):
        if self.anchor is None:
            self.anchor = (t, x, y, yaw)
            return False
        t0, x0, y0, yaw0 = self.anchor
        turn = abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
        if math.hypot(x - x0, y - y0) > self.min_move_m or turn > self.min_turn_rad:
            self.anchor = (t, x, y, yaw)
            return False
        return t - t0 >= self.window_s
