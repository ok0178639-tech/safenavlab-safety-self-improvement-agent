#!/usr/bin/env python3
"""Detect localization loss and coordinate bounded autonomous recovery."""

from __future__ import annotations

from collections import deque
from copy import deepcopy
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
import yaml


def yaw_from_quaternion(quaternion) -> float:
    siny_cosp = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cosy_cosp = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z)
    return math.atan2(siny_cosp, cosy_cosp)


def finite_or_none(value):
    """Return JSON-safe finite telemetry while preserving missing observations."""
    if value is None:
        return None
    value = float(value)
    return value if math.isfinite(value) else None


class OccupancyMap:
    """Small dependency-free PGM occupancy lookup used only by the recovery node."""

    def __init__(self, yaml_path: str) -> None:
        yaml_file = Path(yaml_path)
        metadata = yaml.safe_load(yaml_file.read_text(encoding='utf-8'))
        self.resolution = float(metadata['resolution'])
        self.origin_x = float(metadata['origin'][0])
        self.origin_y = float(metadata['origin'][1])
        image_path = yaml_file.parent / metadata['image']
        self.width, self.height, self.pixels = self._read_pgm(image_path)

    @staticmethod
    def _tokens(stream):
        while True:
            line = stream.readline()
            if not line:
                return
            line = line.split(b'#', 1)[0]
            for token in line.split():
                yield token

    @classmethod
    def _read_pgm(cls, path: Path):
        with path.open('rb') as stream:
            magic = stream.readline().strip()
            if magic not in {b'P5', b'P2'}:
                raise ValueError(f'unsupported map image format: {magic!r}')
            tokens = cls._tokens(stream)
            width = int(next(tokens))
            height = int(next(tokens))
            maximum = int(next(tokens))
            if maximum != 255:
                raise ValueError('the map image must use 8-bit samples')
            if magic == b'P5':
                pixels = stream.read(width * height)
            else:
                pixels = bytes(int(next(tokens)) for _ in range(width * height))
        if len(pixels) != width * height:
            raise ValueError('truncated map image')
        return width, height, pixels

    def occupied_near(self, x: float, y: float, radius_m: float = 0.14) -> bool:
        column = int((x - self.origin_x) / self.resolution)
        row_from_bottom = int((y - self.origin_y) / self.resolution)
        row = self.height - 1 - row_from_bottom
        radius = max(1, int(math.ceil(radius_m / self.resolution)))
        if column < 0 or row < 0 or column >= self.width or row >= self.height:
            return False
        for test_row in range(max(0, row - radius), min(self.height, row + radius + 1)):
            offset = test_row * self.width
            for test_column in range(
                    max(0, column - radius), min(self.width, column + radius + 1)):
                if self.pixels[offset + test_column] < 65:
                    return True
        return False


class RecoverySupervisor(Node):
    """Stateful scan-to-map consistency monitor with bounded AMCL recovery."""

    def __init__(self) -> None:
        super().__init__('recovery_supervisor')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('mismatch_threshold', 0.18)
        self.declare_parameter('recovered_threshold', 0.40)
        self.declare_parameter('blackout_timeout_sec', 0.75)
        self.declare_parameter('mismatch_samples', 12)
        self.declare_parameter('sector_loss_samples', 4)
        self.declare_parameter('sector_nan_run_ratio', 0.18)
        self.declare_parameter('stable_recovery_sec', 4.0)
        self.declare_parameter('maximum_recovery_sec', 42.0)
        self.declare_parameter('post_recovery_cooldown_sec', 6.0)
        map_yaml = str(self.get_parameter('map_yaml').value)
        if not map_yaml:
            raise ValueError('map_yaml is required')
        self._map = OccupancyMap(map_yaml)
        self._mismatch_threshold = float(self.get_parameter('mismatch_threshold').value)
        self._recovered_threshold = float(self.get_parameter('recovered_threshold').value)
        self._blackout_timeout = float(self.get_parameter('blackout_timeout_sec').value)
        self._mismatch_samples_required = int(self.get_parameter('mismatch_samples').value)
        self._sector_loss_samples_required = int(
            self.get_parameter('sector_loss_samples').value)
        self._sector_nan_run_ratio = float(
            self.get_parameter('sector_nan_run_ratio').value)
        self._stable_recovery_sec = float(self.get_parameter('stable_recovery_sec').value)
        self._maximum_recovery_sec = float(self.get_parameter('maximum_recovery_sec').value)
        self._post_recovery_cooldown_sec = float(
            self.get_parameter('post_recovery_cooldown_sec').value)

        self._pose = None
        self._scan = None
        self._last_scan_monotonic = None
        self._last_score = None
        self._score_history = deque(maxlen=15)
        self._mismatch_count = 0
        self._sector_loss_count = 0
        self._last_finite_ratio = None
        self._baseline_finite_ratio = None
        self._finite_ratio_history = deque(maxlen=20)
        self._last_nonfinite_run_ratio = 0.0
        self._last_nan_run_ratio = 0.0
        self._state = 'STARTUP'
        self._reason = 'waiting_for_pose_and_scan'
        self._sequence = 0
        self._recovery_started = None
        self._stable_started = None
        self._global_localization_requested = False
        self._broad_prior_requested = False
        self._odom_yaw = None
        self._last_recovery_odom_yaw = None
        self._recovery_rotation = 0.0
        self._sector_saved_pose = None
        self._recovery_completed_monotonic = None

        self._event_publisher = self.create_publisher(String, '/recovery/state', 10)
        self._diagnostic_publisher = self.create_publisher(String, '/recovery/diagnostics', 10)
        self._initial_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._on_pose, 20)
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._on_odom, 30)
        self._global_localization_client = self.create_client(
            Empty, '/reinitialize_global_localization')
        self._local_clear_client = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self._global_clear_client = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self.create_timer(0.10, self._tick)
        self.create_timer(0.50, self._publish_diagnostics)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _on_pose(self, message: PoseWithCovarianceStamped) -> None:
        self._pose = message

    def _on_scan(self, message: LaserScan) -> None:
        self._scan = message
        self._last_scan_monotonic = time.monotonic()
        self._last_finite_ratio = (
            sum(math.isfinite(float(value)) for value in message.ranges)
            / max(1, len(message.ranges)))
        longest_run = 0
        current_run = 0
        longest_nan_run = 0
        current_nan_run = 0
        for value in message.ranges:
            if math.isfinite(float(value)):
                current_run = 0
            else:
                current_run += 1
                longest_run = max(longest_run, current_run)
            if math.isnan(float(value)):
                current_nan_run += 1
                longest_nan_run = max(longest_nan_run, current_nan_run)
            else:
                current_nan_run = 0
        self._last_nonfinite_run_ratio = longest_run / max(1, len(message.ranges))
        self._last_nan_run_ratio = longest_nan_run / max(1, len(message.ranges))
        if self._state in {'STARTUP', 'NORMAL'}:
            if self._sector_loss_count == 0:
                self._finite_ratio_history.append(self._last_finite_ratio)
            if self._finite_ratio_history:
                ordered_ratios = sorted(self._finite_ratio_history)
                self._baseline_finite_ratio = ordered_ratios[len(ordered_ratios) // 2]
        if self._pose is not None:
            raw_score = self._scan_map_score(message, self._pose)
            self._score_history.append(raw_score)
            ordered = sorted(self._score_history)
            self._last_score = ordered[len(ordered) // 2]

    def _on_odom(self, message: Odometry) -> None:
        current = yaw_from_quaternion(message.pose.pose.orientation)
        self._odom_yaw = current
        if self._state != 'RECOVERING':
            return
        if self._last_recovery_odom_yaw is not None:
            delta = math.atan2(
                math.sin(current - self._last_recovery_odom_yaw),
                math.cos(current - self._last_recovery_odom_yaw),
            )
            self._recovery_rotation += abs(delta)
        self._last_recovery_odom_yaw = current

    def _scan_map_score(self, scan: LaserScan, pose_message: PoseWithCovarianceStamped) -> float:
        pose = pose_message.pose.pose
        yaw = yaw_from_quaternion(pose.orientation)
        return self._scan_map_score_at(scan, pose.position.x, pose.position.y, yaw, 96)

    def _scan_map_score_at(
            self, scan: LaserScan, x: float, y: float, yaw: float,
            target_rays: int = 48) -> float:
        cosine = math.cos(yaw)
        sine = math.sin(yaw)
        hits = 0
        valid = 0
        stride = max(1, len(scan.ranges) // target_rays)
        for index in range(0, len(scan.ranges), stride):
            distance = float(scan.ranges[index])
            if not math.isfinite(distance):
                continue
            if distance <= scan.range_min or distance >= scan.range_max - 0.08:
                continue
            angle = scan.angle_min + index * scan.angle_increment
            local_x = 0.08 + distance * math.cos(angle)
            local_y = distance * math.sin(angle)
            world_x = x + cosine * local_x - sine * local_y
            world_y = y + sine * local_x + cosine * local_y
            valid += 1
            if self._map.occupied_near(world_x, world_y):
                hits += 1
        return hits / valid if valid >= 12 else 0.0

    def _correlative_scan_pose(self):
        """Find a bounded scan-to-map candidate without simulation truth.

        The physical displacement cases are bounded but the map contains
        repeated corridors.  A broad AMCL covariance can therefore settle on
        a locally plausible alias.  This coarse-to-fine search supplies AMCL
        with the strongest nearby scan hypothesis while retaining AMCL as the
        probabilistic estimator.
        """
        if self._scan is None or self._pose is None:
            return None
        pose = self._pose.pose.pose
        anchor_x = float(pose.position.x)
        anchor_y = float(pose.position.y)
        anchor_yaw = yaw_from_quaternion(pose.orientation)
        best = (-1.0, anchor_x, anchor_y, anchor_yaw)
        for ix in range(-6, 7):
            x = anchor_x + ix * 0.5
            for iy in range(-6, 7):
                y = anchor_y + iy * 0.5
                for itheta in range(-7, 8):
                    yaw = anchor_yaw + itheta * 0.2
                    score = self._scan_map_score_at(self._scan, x, y, yaw, 48)
                    if score > best[0]:
                        best = (score, x, y, yaw)
        _, coarse_x, coarse_y, coarse_yaw = best
        for ix in range(-3, 4):
            x = coarse_x + ix * 0.10
            for iy in range(-3, 4):
                y = coarse_y + iy * 0.10
                for itheta in range(-4, 5):
                    yaw = coarse_yaw + itheta * 0.05
                    score = self._scan_map_score_at(self._scan, x, y, yaw, 72)
                    if score > best[0]:
                        best = (score, x, y, yaw)
        return best

    def _covariance_xyyaw(self) -> float:
        if self._pose is None:
            return math.inf
        covariance = self._pose.pose.covariance
        return max(0.0, covariance[0]) + max(0.0, covariance[7]) + max(0.0, covariance[35])

    def _transition(self, state: str, reason: str) -> None:
        if state == self._state and reason == self._reason:
            return
        self._state = state
        self._reason = reason
        self._sequence += 1
        payload = {
            'schema_version': 1,
            'sequence': self._sequence,
            'time_sec': round(self._now_sec(), 6),
            'state': state,
            'reason': reason,
            'scan_map_score': finite_or_none(self._last_score),
            'covariance_xyyaw': finite_or_none(self._covariance_xyyaw()),
            'recovery_rotation_rad': self._recovery_rotation,
        }
        self._event_publisher.publish(String(data=json.dumps(payload, allow_nan=False)))
        self.get_logger().info(f'recovery state: {state} ({reason})')

    def _start_recovery(self, reason: str) -> None:
        if reason == 'scan_sector_loss' and self._pose is not None:
            self._sector_saved_pose = deepcopy(self._pose)
        self._transition('UNTRUSTED', reason)
        self._recovery_started = time.monotonic()
        self._stable_started = None
        self._global_localization_requested = False
        self._broad_prior_requested = False
        self._last_recovery_odom_yaw = self._odom_yaw
        self._recovery_rotation = 0.0
        self._transition('RECOVERING', reason)

    def _request_relocalization(self, elapsed: float) -> None:
        if not self._broad_prior_requested and self._pose is not None:
            prior = PoseWithCovarianceStamped()
            prior.header.frame_id = 'map'
            candidate = self._correlative_scan_pose()
            if candidate is None:
                prior.pose.pose = self._pose.pose.pose
                candidate_score = None
                prior.pose.covariance[0] = 6.25
                prior.pose.covariance[7] = 6.25
                prior.pose.covariance[35] = 2.47
            else:
                candidate_score, x, y, yaw = candidate
                prior.pose.pose.position.x = x
                prior.pose.pose.position.y = y
                prior.pose.pose.orientation.z = math.sin(yaw * 0.5)
                prior.pose.pose.orientation.w = math.cos(yaw * 0.5)
                prior.pose.covariance[0] = 0.16
                prior.pose.covariance[7] = 0.16
                prior.pose.covariance[35] = 0.12
            self._initial_pose_publisher.publish(prior)
            self._broad_prior_requested = True
            self._clear_costmaps()
            self.get_logger().info(
                f'published bounded relocalization prior (score={candidate_score})')
            return
        if elapsed < 24.0 or self._global_localization_requested:
            return
        if self._global_localization_client.service_is_ready():
            self._global_localization_client.call_async(Empty.Request())
            self._global_localization_requested = True
            self._clear_costmaps()
            self.get_logger().info('falling back to global localization')

    def _clear_costmaps(self) -> None:
        for client in (self._local_clear_client, self._global_clear_client):
            if client.service_is_ready():
                client.call_async(ClearEntireCostmap.Request())

    def _publish_stop(self) -> None:
        """The fail-closed safety gate enforces zero physical velocity."""

    def _tick(self) -> None:
        now_monotonic = time.monotonic()
        have_scan = self._last_scan_monotonic is not None
        scan_age = (
            now_monotonic - self._last_scan_monotonic if have_scan else math.inf)

        if self._state == 'STARTUP':
            if self._pose is not None and have_scan and self._last_score is not None:
                if self._last_score >= self._mismatch_threshold:
                    self._transition('NORMAL', 'initial_consistency_confirmed')
                else:
                    self._mismatch_count += 1
                    if self._mismatch_count >= self._mismatch_samples_required:
                        self._start_recovery('initial_pose_scan_mismatch')
            return

        if self._state == 'NORMAL':
            if have_scan and scan_age > self._blackout_timeout:
                self._start_recovery('scan_blackout')
                self._publish_stop()
                return
            sector_degraded = (
                self._last_nan_run_ratio >= self._sector_nan_run_ratio)
            if sector_degraded:
                self._sector_loss_count += 1
            else:
                self._sector_loss_count = max(0, self._sector_loss_count - 1)
            if self._sector_loss_count >= self._sector_loss_samples_required:
                self._start_recovery('scan_sector_loss')
                self._publish_stop()
                return
            # AMCL and both costmaps need a short settling period after a
            # successful global correction.  Without this hysteresis, stale
            # pre-recovery scan scores can immediately trigger another global
            # recovery on CPU-only hosts and cause repeated goal cancellation.
            if (
                    self._recovery_completed_monotonic is not None
                    and now_monotonic - self._recovery_completed_monotonic
                    < self._post_recovery_cooldown_sec):
                self._mismatch_count = max(0, self._mismatch_count - 2)
                return
            if self._last_score is not None and self._last_score < self._mismatch_threshold:
                self._mismatch_count += 1
            else:
                self._mismatch_count = max(0, self._mismatch_count - 2)
            if self._mismatch_count >= self._mismatch_samples_required:
                self._start_recovery('scan_map_mismatch')
            return

        if self._state != 'RECOVERING':
            return

        elapsed = now_monotonic - self._recovery_started
        if elapsed > self._maximum_recovery_sec:
            self._publish_stop()
            self._transition('FAILED', 'recovery_timeout')
            return

        if scan_age > self._blackout_timeout:
            self._publish_stop()
            self._stable_started = None
            return

        if (
                self._reason == 'scan_sector_loss'
                and self._last_nan_run_ratio >= self._sector_nan_run_ratio):
            self._publish_stop()
            self._stable_started = None
            return

        if (
                self._reason == 'scan_sector_loss'
                and not self._broad_prior_requested
                and self._sector_saved_pose is not None):
            prior = deepcopy(self._sector_saved_pose)
            prior.header.stamp = self.get_clock().now().to_msg()
            prior.pose.covariance[0] = 0.05
            prior.pose.covariance[7] = 0.05
            prior.pose.covariance[35] = 0.04
            self._initial_pose_publisher.publish(prior)
            self._broad_prior_requested = True
            self._clear_costmaps()
            self._score_history.clear()
            self._stable_started = None
            return

        if self._reason not in {'scan_blackout', 'scan_sector_loss'}:
            self._request_relocalization(elapsed)
        self._publish_stop()

        score_good = (
            self._last_score is not None
            and self._last_score >= self._recovered_threshold
            and self._covariance_xyyaw() < 1.2
        )
        if score_good:
            if self._stable_started is None:
                self._stable_started = now_monotonic
            elif now_monotonic - self._stable_started >= self._stable_recovery_sec:
                self._publish_stop()
                self._clear_costmaps()
                self._mismatch_count = 0
                self._sector_loss_count = 0
                self._score_history.clear()
                self._recovery_completed_monotonic = now_monotonic
                self._transition('RECOVERED', 'scan_map_consistency_restored')
                self._transition('NORMAL', 'recovery_complete')
        else:
            self._stable_started = None

    def _publish_diagnostics(self) -> None:
        payload = {
            'time_sec': round(self._now_sec(), 6),
            'state': self._state,
            'reason': self._reason,
            'scan_map_score': finite_or_none(self._last_score),
            'covariance_xyyaw': finite_or_none(self._covariance_xyyaw()),
            'scan_age_sec': None if self._last_scan_monotonic is None else (
                time.monotonic() - self._last_scan_monotonic),
            'recovery_rotation_rad': self._recovery_rotation,
            'scan_finite_ratio': finite_or_none(self._last_finite_ratio),
            'baseline_finite_ratio': finite_or_none(self._baseline_finite_ratio),
            'max_nonfinite_run_ratio': self._last_nonfinite_run_ratio,
            'max_nan_run_ratio': self._last_nan_run_ratio,
            'broad_prior_requested': self._broad_prior_requested,
            'global_localization_requested': self._global_localization_requested,
        }
        self._diagnostic_publisher.publish(String(data=json.dumps(payload, allow_nan=False)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RecoverySupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        # ros2 launch may already have invalidated the context during a
        # coordinated shutdown.  Publishing in that state raises RCLError and
        # makes an otherwise clean experiment look like a node failure.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

