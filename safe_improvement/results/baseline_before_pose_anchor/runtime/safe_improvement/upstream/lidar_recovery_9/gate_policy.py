"""Pure fail-closed freshness and recovery policy used by safety_monitor.py."""
from __future__ import annotations

import math


def filter_velocity(candidate_six, navigation_permitted: bool) -> tuple[float, ...]:
    """Return a finite six-axis velocity only when the safety gate is open."""
    values = tuple(float(value) for value in candidate_six)
    if len(values) != 6 or not all(math.isfinite(value) for value in values):
        raise ValueError("candidate velocity must contain six finite components")
    return values if navigation_permitted else (0.0,) * 6


class GatePolicy:
    def __init__(self, source_timeout: float, costmap_timeout: float):
        if source_timeout <= 0 or costmap_timeout <= 0:
            raise ValueError("freshness timeouts must be positive")
        self.source_timeout = float(source_timeout)
        self.costmap_timeout = float(costmap_timeout)
        self.previous_scan_stamp = None
        self.last_scan_stamp = None
        self.last_scan_ros = None
        self.last_scan_wall = None
        self.last_costmap_wall = None
        self.scan_count = 0
        self.timestamp_regression_count = 0
        self.healthy_scan_streak = 0
        self.last_scan_increasing = False
        self.last_scan_fresh = False

    def observe_costmap(self, wall_now: float) -> None:
        self.last_costmap_wall = float(wall_now)

    def costmap_ready(self, wall_now: float) -> bool:
        return (self.last_costmap_wall is not None and
                0.0 <= float(wall_now) - self.last_costmap_wall <= self.costmap_timeout)

    def observe_scan(self, stamp: float, ros_now: float, wall_now: float) -> dict:
        stamp, ros_now, wall_now = float(stamp), float(ros_now), float(wall_now)
        self.scan_count += 1
        increasing = (math.isfinite(stamp) and stamp > 0.0 and
                      (self.previous_scan_stamp is None or stamp > self.previous_scan_stamp))
        if (self.previous_scan_stamp is not None and math.isfinite(stamp)
                and stamp <= self.previous_scan_stamp):
            self.timestamp_regression_count += 1
        elif increasing:
            # Keep a high-water mark. After a timestamp regression, a merely
            # locally increasing value must not count toward recovery until it
            # exceeds every previously observed stamp.
            self.previous_scan_stamp = stamp
        self.last_scan_stamp = stamp
        self.last_scan_ros = ros_now
        self.last_scan_wall = wall_now
        age = ros_now - stamp
        fresh = (math.isfinite(stamp) and stamp > 0.0 and increasing and
                 math.isfinite(age) and 0.0 <= age <= self.source_timeout)
        map_ready = self.costmap_ready(wall_now)
        self.last_scan_increasing = increasing
        self.last_scan_fresh = fresh
        self.healthy_scan_streak = self.healthy_scan_streak + 1 if fresh and map_ready else 0
        return {"timestamp_increasing": increasing, "scan_fresh": fresh,
                "local_costmap_ready": map_ready, "healthy_scan_streak": self.healthy_scan_streak,
                "scan_age_s": age}

    def evaluate(self, ros_now: float, wall_now: float) -> dict:
        wall_now, ros_now = float(wall_now), float(ros_now)
        scan_wall_age = (wall_now - self.last_scan_wall
                         if self.last_scan_wall is not None else math.inf)
        scan_ros_age = (ros_now - self.last_scan_stamp
                        if self.last_scan_stamp is not None else math.inf)
        scan_fresh = (self.last_scan_fresh and math.isfinite(scan_wall_age) and
                      0.0 <= scan_wall_age <= self.source_timeout and
                      math.isfinite(scan_ros_age) and 0.0 <= scan_ros_age <= self.source_timeout)
        map_ready = self.costmap_ready(wall_now)
        if not scan_fresh or not map_ready:
            self.healthy_scan_streak = 0
        return {"scan_fresh": scan_fresh, "local_costmap_ready": map_ready,
                "healthy_scan_streak": self.healthy_scan_streak,
                "timestamp_regression_count": self.timestamp_regression_count,
                "scan_count": self.scan_count, "scan_stamp_s": self.last_scan_stamp,
                "last_scan_increasing": self.last_scan_increasing,
                "scan_wall_age_s": scan_wall_age, "scan_ros_age_s": scan_ros_age,
                "navigation_permitted": bool(scan_fresh and map_ready and self.healthy_scan_streak >= 3)}
