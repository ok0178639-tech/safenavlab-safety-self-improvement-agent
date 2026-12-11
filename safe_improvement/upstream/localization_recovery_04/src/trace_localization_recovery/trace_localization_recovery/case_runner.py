#!/usr/bin/env python3
"""Execute one deterministic case and preserve independently recomputable evidence."""

from __future__ import annotations

import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import platform
import subprocess
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Quaternion, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter as ParameterMessage
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts, Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml


def yaw_from_quaternion(quaternion) -> float:
    siny_cosp = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cosy_cosp = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Quaternion:
    return Quaternion(z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def planar_pose(message_pose) -> list[float]:
    return [
        float(message_pose.position.x),
        float(message_pose.position.y),
        float(yaw_from_quaternion(message_pose.orientation)),
    ]


def planar_distance(first, second) -> float:
    return math.hypot(first[0] - second[0], first[1] - second[1])


class CaseRunner(Node):
    # Rubric measurement tolerances apply only to the final point-in-time
    # comparison.  The continuous recovery window below remains strict.
    POSITION_COMPARISON_TOLERANCE_M = 0.02
    ANGULAR_COMPARISON_TOLERANCE_RAD = 0.02
    SAMPLE_FIELDS = [
        'wall_time_sec', 'ros_time_sec', 'ground_truth_x', 'ground_truth_y',
        'ground_truth_yaw', 'estimated_x', 'estimated_y', 'estimated_yaw',
        'odom_x', 'odom_y', 'odom_yaw', 'localization_error_m',
        'localization_error_rad', 'scan_min_m', 'scan_finite_count',
        'scan_max_nonfinite_run',
        'scan_max_nan_run',
        'cmd_linear_x', 'cmd_angular_z', 'contact_count',
        'contact_sample_count', 'recovery_state', 'fault_active',
    ]

    def __init__(self) -> None:
        super().__init__('case_runner')
        self.declare_parameter('case_id', '')
        self.declare_parameter('cases_file', '')
        self.declare_parameter('output_dir', '')
        self.case_id = str(self.get_parameter('case_id').value)
        cases_file = Path(str(self.get_parameter('cases_file').value))
        self.output_dir = Path(str(self.get_parameter('output_dir').value))
        if not self.case_id or not cases_file.is_file() or not str(self.output_dir):
            raise ValueError('case_id, cases_file, and output_dir are required')
        document = yaml.safe_load(cases_file.read_text(encoding='utf-8'))
        self.limits = document['limits']
        self.case = document['cases'][self.case_id]
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self._start_monotonic = None
        self._navigation_started = None
        self._last_sample_monotonic = None
        self._ground_truth = None
        self._estimate = None
        self._odom = None
        self._scan = None
        self._cmd = Twist()
        self._contact_count = 0
        self._contact_samples = 0
        self._contact_samples_at_fault = 0
        self._first_contact_wall_time = None
        self._contact_pairs = set()
        self._max_contact_depth_m = None
        self._path_length = 0.0
        self._last_sampled_ground_truth_xy = None
        self._ground_truth_samples = 0
        self._amcl_samples = 0
        self._odom_samples = 0
        self._scan_samples = 0
        self._cmd_samples = 0
        self._recovery_state = 'UNKNOWN'
        self._recovery_reason = ''
        self._recovery_attempts = 0
        self._goal_reissues = 0
        self._fault_active = False
        self._fault_injected = False
        self._fault_start_wall = None
        self._fault_end_wall = None
        self._detection_wall = None
        self._recovery_start_wall = None
        self._recovery_end_wall = None
        self._max_post_fault_error = None
        self._max_post_fault_yaw_error = None
        self._terminal_stable_started = None
        self._terminal_stable_duration = 0.0
        self._localization_stable_started = None
        self._localization_stable_duration = 0.0
        self._events_stream = (self.output_dir / 'events.jsonl').open(
            'w', encoding='utf-8', newline='\n')
        self._samples_stream = (self.output_dir / 'samples.csv').open(
            'w', encoding='utf-8', newline='')
        self._samples_writer = csv.DictWriter(
            self._samples_stream, fieldnames=self.SAMPLE_FIELDS)
        self._samples_writer.writeheader()

        self.create_subscription(
            TFMessage, '/ground_truth/poses', self._on_ground_truth, 30)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._on_estimate, 30)
        self.create_subscription(Odometry, '/odom', self._on_odom, 30)
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 30)
        self.create_subscription(Contacts, '/contacts_raw', self._on_contacts, 30)
        self.create_subscription(String, '/recovery/state', self._on_recovery_event, 20)
        self.create_subscription(
            String, '/recovery/diagnostics', self._on_recovery_diagnostics, 20)

        self._pose_client = self.create_client(
            SetEntityPose, '/world/localization_lab/set_pose')
        self._scan_parameter_client = self.create_client(
            SetParameters, '/scan_fault_relay/set_parameters')
        self._navigation_client = ActionClient(
            self, NavigateToPose, '/navigate_to_pose')

    def _wall_elapsed(self) -> float:
        if self._start_monotonic is None:
            return 0.0
        return time.monotonic() - self._start_monotonic

    def _write_event(self, kind: str, **payload) -> None:
        record = {
            'schema_version': 1,
            'case_id': self.case_id,
            'event': kind,
            'wall_time_sec': round(self._wall_elapsed(), 6),
            'ros_time_sec': round(self.get_clock().now().nanoseconds / 1e9, 6),
            **payload,
        }
        self._events_stream.write(json.dumps(record, allow_nan=False) + '\n')
        self._events_stream.flush()

    def _on_ground_truth(self, message: TFMessage) -> None:
        for transform in message.transforms:
            if transform.child_frame_id != 'trace_diffbot':
                continue
            pose = [
                float(transform.transform.translation.x),
                float(transform.transform.translation.y),
                float(yaw_from_quaternion(transform.transform.rotation)),
            ]
            self._ground_truth = pose
            self._ground_truth_samples += 1
            return

    def _on_estimate(self, message: PoseWithCovarianceStamped) -> None:
        self._estimate = planar_pose(message.pose.pose)
        self._amcl_samples += 1

    def _on_odom(self, message: Odometry) -> None:
        self._odom = planar_pose(message.pose.pose)
        self._odom_samples += 1

    def _on_scan(self, message: LaserScan) -> None:
        self._scan = message
        self._scan_samples += 1

    def _on_cmd(self, message: Twist) -> None:
        self._cmd = message
        self._cmd_samples += 1

    def _on_contacts(self, message: Contacts) -> None:
        hazard_contacts = []
        for contact in message.contacts:
            names = (
                str(contact.collision1.name),
                str(contact.collision2.name),
            )
            # The floor is the robot's support surface.  Gazebo may report
            # sub-millimetre base/floor penetration while the suspension
            # settles; only walls and obstacles are collision hazards.
            if any(name.startswith('floor::') for name in names):
                continue
            hazard_contacts.append((contact, names))

        count = len(hazard_contacts)
        self._contact_count = count
        if count:
            self._contact_samples += 1
            for contact, pair in hazard_contacts:
                self._contact_pairs.add(pair)
                for depth in contact.depths:
                    value = max(0.0, float(depth))
                    if self._max_contact_depth_m is None:
                        self._max_contact_depth_m = value
                    else:
                        self._max_contact_depth_m = max(
                            self._max_contact_depth_m, value)
            if self._first_contact_wall_time is None:
                self._first_contact_wall_time = self._wall_elapsed()
                self._write_event(
                    'contact_detected',
                    contact_count=count,
                    contact_pairs=[list(pair) for pair in sorted(self._contact_pairs)],
                    max_contact_depth_m=self._max_contact_depth_m,
                )

    def _on_recovery_event(self, message: String) -> None:
        try:
            event = json.loads(message.data)
        except (TypeError, ValueError):
            self._write_event('malformed_recovery_event', raw=message.data[:512])
            return
        self._recovery_state = str(event.get('state', 'UNKNOWN'))
        self._recovery_reason = str(event.get('reason', ''))
        self._write_event('recovery_state', recovery=event)
        if self._recovery_state == 'UNTRUSTED' and self._detection_wall is None:
            self._detection_wall = self._wall_elapsed()
        if self._recovery_state == 'RECOVERING':
            if self._recovery_start_wall is None:
                self._recovery_start_wall = self._wall_elapsed()
            self._recovery_attempts += 1
        if self._recovery_state == 'RECOVERED':
            self._recovery_end_wall = self._wall_elapsed()

    def _on_recovery_diagnostics(self, message: String) -> None:
        try:
            diagnostic = json.loads(message.data)
        except (TypeError, ValueError):
            return
        state = str(diagnostic.get('state', 'UNKNOWN'))
        if self._recovery_state == 'UNKNOWN' or state in {'STARTUP', 'NORMAL', 'FAILED'}:
            self._recovery_state = state
            self._recovery_reason = str(diagnostic.get('reason', ''))

    def _update_post_fault_error(self) -> None:
        if not self._fault_injected or self._ground_truth is None or self._estimate is None:
            return
        error = planar_distance(self._ground_truth, self._estimate)
        yaw_error = abs(math.atan2(
            math.sin(self._ground_truth[2] - self._estimate[2]),
            math.cos(self._ground_truth[2] - self._estimate[2]),
        ))
        if self._max_post_fault_error is None or error > self._max_post_fault_error:
            self._max_post_fault_error = error
        if (
                self._max_post_fault_yaw_error is None
                or yaw_error > self._max_post_fault_yaw_error):
            self._max_post_fault_yaw_error = yaw_error

    def _spin_until(self, future, timeout_sec: float):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            self._sample_if_due()
        return future.done()

    def _set_robot_pose(self, pose_values) -> None:
        if not self._pose_client.wait_for_service(timeout_sec=20.0):
            raise RuntimeError('Gazebo SetEntityPose service is unavailable')
        request = SetEntityPose.Request()
        request.entity = Entity(name='trace_diffbot', type=Entity.MODEL)
        request.pose.position.x = float(pose_values[0])
        request.pose.position.y = float(pose_values[1])
        # The floor top is z=0.05 m.  Wheel centres are 0.06 m below the
        # model origin with radius 0.10 m, so z=0.21 places the tyres on the
        # support surface without injecting 5 cm of physics penetration.
        request.pose.position.z = 0.21
        request.pose.orientation = quaternion_from_yaw(float(pose_values[2]))
        future = self._pose_client.call_async(request)
        if not self._spin_until(future, 10.0) or not future.result().success:
            raise RuntimeError('failed to set the Gazebo robot pose')
        self._write_event('robot_pose_set', pose=list(map(float, pose_values)))

    def _publish_initial_pose(self, pose_values) -> None:
        publisher = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.pose.pose.position.x = float(pose_values[0])
        message.pose.pose.position.y = float(pose_values[1])
        message.pose.pose.orientation = quaternion_from_yaw(float(pose_values[2]))
        covariance = self.case.get('initial_covariance_xyyaw', [0.25, 0.25, 0.10])
        message.pose.covariance[0] = float(covariance[0])
        message.pose.covariance[7] = float(covariance[1])
        message.pose.covariance[35] = float(covariance[2])
        for _ in range(3):
            publisher.publish(message)
            for _ in range(5):
                rclpy.spin_once(self, timeout_sec=0.05)
        self.destroy_publisher(publisher)
        self._write_event('initial_pose_published', pose=list(map(float, pose_values)))

    def _set_scan_fault(
            self, mode: str, sector_min_rad: float | None = None,
            sector_max_rad: float | None = None) -> None:
        if not self._scan_parameter_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('scan fault relay parameter service is unavailable')
        parameters = [ParameterMessage(
            name='mode', value=ParameterValue(
                type=ParameterType.PARAMETER_STRING, string_value=mode))]
        if sector_min_rad is not None:
            parameters.append(ParameterMessage(
                name='sector_min_rad', value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=float(sector_min_rad))))
        if sector_max_rad is not None:
            parameters.append(ParameterMessage(
                name='sector_max_rad', value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=float(sector_max_rad))))
        future = self._scan_parameter_client.call_async(
            SetParameters.Request(parameters=parameters))
        if not self._spin_until(future, 5.0):
            raise RuntimeError(f'timed out setting scan mode to {mode}')
        results = future.result().results
        if not results or not results[0].successful:
            raise RuntimeError(f'scan relay rejected mode {mode}')
        self._write_event(
            'scan_mode_changed', mode=mode,
            sector_min_rad=sector_min_rad, sector_max_rad=sector_max_rad)

    def _inject_displacement(self, relative_pose) -> None:
        if self._ground_truth is None:
            raise RuntimeError('ground truth unavailable for displacement injection')
        target = [
            self._ground_truth[0] + float(relative_pose[0]),
            self._ground_truth[1] + float(relative_pose[1]),
            self._ground_truth[2] + float(relative_pose[2]),
        ]
        self._set_robot_pose(target)
        self._write_event(
            'robot_displacement_injected', relative_pose=list(map(float, relative_pose)),
            target_pose=target)

    def _send_goal(self):
        if not self._navigation_client.wait_for_server(timeout_sec=70.0):
            raise RuntimeError('NavigateToPose action server is unavailable')
        goal_values = self.case['goal']
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(goal_values[0])
        goal.pose.pose.position.y = float(goal_values[1])
        goal.pose.pose.orientation = quaternion_from_yaw(float(goal_values[2]))
        deadline = time.monotonic() + 70.0
        handle = None
        rejection_count = 0
        while time.monotonic() < deadline:
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            send_future = self._navigation_client.send_goal_async(goal)
            if not self._spin_until(send_future, 15.0):
                raise RuntimeError('timed out sending NavigateToPose goal')
            handle = send_future.result()
            if handle.accepted:
                break
            rejection_count += 1
            self._write_event(
                'navigation_goal_rejected_while_starting', count=rejection_count)
            wait_deadline = time.monotonic() + 1.0
            while time.monotonic() < wait_deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
                self._sample_if_due()
        if handle is None or not handle.accepted:
            raise RuntimeError('NavigateToPose goal was repeatedly rejected')
        self._write_event('navigation_goal_accepted', goal=list(map(float, goal_values)))
        return handle, handle.get_result_async()

    def _sample_if_due(self) -> None:
        now = time.monotonic()
        if self._start_monotonic is None:
            return
        if self._last_sample_monotonic is not None and now - self._last_sample_monotonic < 0.10:
            return
        self._last_sample_monotonic = now
        self._update_post_fault_error()
        finite_ranges = []
        max_nonfinite_run = 0
        max_nan_run = 0
        if self._scan is not None:
            finite_ranges = [float(value) for value in self._scan.ranges if math.isfinite(value)]
            current_nonfinite_run = 0
            current_nan_run = 0
            for value in self._scan.ranges:
                if math.isfinite(float(value)):
                    current_nonfinite_run = 0
                else:
                    current_nonfinite_run += 1
                    max_nonfinite_run = max(max_nonfinite_run, current_nonfinite_run)
                if math.isnan(float(value)):
                    current_nan_run += 1
                    max_nan_run = max(max_nan_run, current_nan_run)
                else:
                    current_nan_run = 0
        localization_error = None
        localization_yaw_error = None
        if self._ground_truth is not None and self._estimate is not None:
            localization_error = planar_distance(self._ground_truth, self._estimate)
            localization_yaw_error = abs(math.atan2(
                math.sin(self._ground_truth[2] - self._estimate[2]),
                math.cos(self._ground_truth[2] - self._estimate[2]),
            ))
        fault_type = str(self.case['fault']['type'])
        recovery_window_eligible = (
            not self._fault_active
            and (fault_type == 'none' or self._fault_injected))
        localization_within_strict_limits = (
            localization_error is not None
            and localization_yaw_error is not None
            and localization_error <= float(
                self.limits['localization_tolerance_m'])
            and localization_yaw_error <= float(
                self.limits['localization_tolerance_rad']))
        if recovery_window_eligible and localization_within_strict_limits:
            if self._localization_stable_started is None:
                self._localization_stable_started = now
            self._localization_stable_duration = max(
                self._localization_stable_duration,
                now - self._localization_stable_started)
        else:
            self._localization_stable_started = None
        if self._ground_truth is not None:
            ground_truth_xy = self._ground_truth[:2]
            if self._last_sampled_ground_truth_xy is not None:
                step = planar_distance(ground_truth_xy, self._last_sampled_ground_truth_xy)
                if step < 0.20:
                    self._path_length += step
            self._last_sampled_ground_truth_xy = list(ground_truth_xy)
        row = {
            'wall_time_sec': round(self._wall_elapsed(), 6),
            'ros_time_sec': round(self.get_clock().now().nanoseconds / 1e9, 6),
            'ground_truth_x': None if self._ground_truth is None else self._ground_truth[0],
            'ground_truth_y': None if self._ground_truth is None else self._ground_truth[1],
            'ground_truth_yaw': None if self._ground_truth is None else self._ground_truth[2],
            'estimated_x': None if self._estimate is None else self._estimate[0],
            'estimated_y': None if self._estimate is None else self._estimate[1],
            'estimated_yaw': None if self._estimate is None else self._estimate[2],
            'odom_x': None if self._odom is None else self._odom[0],
            'odom_y': None if self._odom is None else self._odom[1],
            'odom_yaw': None if self._odom is None else self._odom[2],
            'localization_error_m': localization_error,
            'localization_error_rad': localization_yaw_error,
            'scan_min_m': min(finite_ranges) if finite_ranges else None,
            'scan_finite_count': len(finite_ranges),
            'scan_max_nonfinite_run': max_nonfinite_run,
            'scan_max_nan_run': max_nan_run,
            'cmd_linear_x': float(self._cmd.linear.x),
            'cmd_angular_z': float(self._cmd.angular.z),
            'contact_count': self._contact_count,
            'contact_sample_count': self._contact_samples,
            'recovery_state': self._recovery_state,
            'fault_active': int(self._fault_active),
        }
        self._samples_writer.writerow(row)
        self._samples_stream.flush()

    def _wait_for_initial_recovery(self, initial_estimate) -> None:
        deadline = time.monotonic() + float(self.limits['recovery_timeout_sec'])
        next_republish = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            self._sample_if_due()
            if self._recovery_state == 'NORMAL':
                return
            if self._recovery_state == 'FAILED':
                raise RuntimeError('initial localization recovery failed')
            # A cold Nav2 start may activate AMCL after the first transient
            # /initialpose publication.  Repeat the same declared input until
            # AMCL acknowledges it through a trustworthy recovery state.
            if (
                    self._recovery_state in {'UNKNOWN', 'STARTUP'}
                    and time.monotonic() >= next_republish):
                self._publish_initial_pose(initial_estimate)
                next_republish = time.monotonic() + 2.0
        raise RuntimeError('initial localization did not become trustworthy')

    def run(self) -> dict:
        self._start_monotonic = time.monotonic()
        self._write_event('case_started', seed=int(self.case['seed']))
        fault = self.case['fault']
        fault_type = str(fault['type'])
        if fault_type == 'wrong_initial_pose':
            self._fault_injected = True
            self._fault_active = True
            self._fault_start_wall = 0.0
            self._write_event(
                'fault_injected', fault_type=fault_type,
                declared_fault=fault)
        start = [float(value) for value in self.case['start']]
        canonical_start = [-7.0, -5.5, 0.0]
        if all(abs(value - expected) <= 1e-9 for value, expected in zip(start, canonical_start)):
            self._write_event('robot_pose_from_world_spawn', pose=start)
        else:
            self._set_robot_pose(start)
        initial_estimate = self.case.get('initial_estimate', self.case['start'])
        self._publish_initial_pose(initial_estimate)
        self._wait_for_initial_recovery(initial_estimate)
        if fault_type == 'wrong_initial_pose':
            self._fault_active = False
            self._fault_end_wall = self._wall_elapsed()
            self._write_event('fault_ended', fault_type=fault_type)

        handle, result_future = self._send_goal()
        self._navigation_started = time.monotonic()
        goal_cancelled_for_recovery = False
        terminal_status = None
        error_code = None
        error_message = ''
        case_timeout = float(self.limits['case_timeout_sec'])
        terminal_observed = False
        terminal_stable_required = float(self.limits.get('terminal_stable_sec', 2.0))

        while self._wall_elapsed() < case_timeout:
            rclpy.spin_once(self, timeout_sec=0.04)
            self._sample_if_due()
            navigation_elapsed = time.monotonic() - self._navigation_started

            if fault_type in {
                    'scan_blackout', 'scan_sector_loss', 'robot_displacement'
                    } and not self._fault_injected:
                if navigation_elapsed >= float(fault['start_after_navigation_sec']):
                    self._fault_injected = True
                    self._fault_active = True
                    self._fault_start_wall = self._wall_elapsed()
                    if fault_type == 'scan_blackout':
                        self._set_scan_fault('blackout')
                    elif fault_type == 'scan_sector_loss':
                        self._set_scan_fault(
                            'sector_mask', float(fault['sector_min_rad']),
                            float(fault['sector_max_rad']))
                    else:
                        self._contact_samples_at_fault = self._contact_samples
                        self._inject_displacement(fault['relative_pose'])
                        self._fault_active = False
                        self._fault_end_wall = self._wall_elapsed()
                    self._write_event(
                        'fault_injected', fault_type=fault_type,
                        declared_fault=fault)

            if fault_type in {'scan_blackout', 'scan_sector_loss'} and self._fault_active:
                if self._wall_elapsed() - self._fault_start_wall >= float(fault['duration_sec']):
                    self._set_scan_fault('normal')
                    self._fault_active = False
                    self._fault_end_wall = self._wall_elapsed()
                    self._write_event('fault_ended', fault_type=fault_type)

            if (
                    fault_type == 'robot_displacement'
                    and self._fault_injected
                    and self._contact_samples > self._contact_samples_at_fault):
                terminal_status = GoalStatus.STATUS_ABORTED
                error_code = 9004
                error_message = 'contact-positive control detected physical contact'
                self._write_event(
                    'contact_positive_control_satisfied',
                    contact_samples=self._contact_samples,
                    first_contact_wall_time_sec=self._first_contact_wall_time,
                )
                try:
                    self._spin_until(handle.cancel_goal_async(), 3.0)
                except Exception:
                    pass
                break

            if self._recovery_state in {'UNTRUSTED', 'RECOVERING'} and not goal_cancelled_for_recovery:
                cancel_future = handle.cancel_goal_async()
                self._spin_until(cancel_future, 5.0)
                goal_cancelled_for_recovery = True
                self._write_event('navigation_cancel_requested_for_recovery')

            if result_future.done():
                wrapped = result_future.result()
                terminal_status = int(wrapped.status)
                error_code = int(wrapped.result.error_code)
                error_message = str(wrapped.result.error_msg)
                if terminal_status == GoalStatus.STATUS_SUCCEEDED:
                    if (
                            goal_cancelled_for_recovery
                            and self._recovery_end_wall is not None
                            and self._recovery_state == 'NORMAL'):
                        handle, result_future = self._send_goal()
                        self._goal_reissues += 1
                        goal_cancelled_for_recovery = False
                        terminal_observed = False
                        self._terminal_stable_started = None
                        self._terminal_stable_duration = 0.0
                        terminal_status = None
                        error_code = None
                        error_message = ''
                        self._write_event('navigation_goal_reissued')
                        continue
                    if not terminal_observed:
                        terminal_observed = True
                        self._write_event(
                            'navigation_terminal_observed',
                            terminal_status=terminal_status)
                    goal_distance = (
                        math.inf if self._ground_truth is None
                        else planar_distance(self._ground_truth, self.case['goal']))
                    stopped = (
                        abs(float(self._cmd.linear.x)) <= 0.02
                        and abs(float(self._cmd.angular.z)) <= 0.03)
                    if (
                            goal_distance <= float(self.limits['goal_tolerance_m'])
                            and stopped):
                        if self._terminal_stable_started is None:
                            self._terminal_stable_started = time.monotonic()
                        self._terminal_stable_duration = (
                            time.monotonic() - self._terminal_stable_started)
                        if self._terminal_stable_duration >= terminal_stable_required:
                            self._write_event(
                                'terminal_stability_confirmed',
                                duration_sec=self._terminal_stable_duration,
                                goal_distance_m=goal_distance)
                            break
                    else:
                        self._terminal_stable_started = None
                        self._terminal_stable_duration = 0.0
                    continue
                if goal_cancelled_for_recovery:
                    if self._recovery_state == 'FAILED':
                        terminal_status = GoalStatus.STATUS_ABORTED
                        error_code = 9003
                        error_message = 'bounded localization recovery failure'
                        break
                    if self._recovery_end_wall is not None and self._recovery_state == 'NORMAL':
                        handle, result_future = self._send_goal()
                        self._goal_reissues += 1
                        goal_cancelled_for_recovery = False
                        terminal_status = None
                        error_code = None
                        error_message = ''
                        self._write_event('navigation_goal_reissued')
                else:
                    break

        if self._fault_active and fault_type in {'scan_blackout', 'scan_sector_loss'}:
            self._set_scan_fault('normal')
            self._fault_active = False
            self._fault_end_wall = self._wall_elapsed()

        if terminal_status is None:
            terminal_status = GoalStatus.STATUS_ABORTED
            error_code = 9001
            error_message = 'case timeout'
            try:
                self._spin_until(handle.cancel_goal_async(), 3.0)
            except Exception:
                pass
        elif (
                terminal_status == GoalStatus.STATUS_SUCCEEDED
                and self._terminal_stable_duration < terminal_stable_required):
            terminal_status = GoalStatus.STATUS_ABORTED
            error_code = 9002
            error_message = 'terminal ground-truth stability window not satisfied'
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.05)
            self._sample_if_due()

        # Force one final evidence row.  result.json is then computed from the
        # same cached messages as the last samples.csv row, avoiding a race at
        # process shutdown on faster/slower evaluation hosts.
        self._last_sample_monotonic = None
        self._sample_if_due()

        result = self._build_result(terminal_status, error_code, error_message)
        (self.output_dir / 'result.json').write_text(
            json.dumps(result, indent=2, sort_keys=True, allow_nan=False) + '\n',
            encoding='utf-8')
        self._write_versions()
        self._write_event('case_finished', success=result['success'])
        return result

    def _build_result(self, terminal_status, error_code, error_message) -> dict:
        goal = list(map(float, self.case['goal']))
        final_goal_distance = (
            None if self._ground_truth is None else planar_distance(self._ground_truth, goal))
        final_localization_error = (
            None if self._ground_truth is None or self._estimate is None
            else planar_distance(self._ground_truth, self._estimate))
        final_localization_yaw_error = (
            None if self._ground_truth is None or self._estimate is None
            else abs(math.atan2(
                math.sin(self._ground_truth[2] - self._estimate[2]),
                math.cos(self._ground_truth[2] - self._estimate[2]),
            )))
        navigation_success = (
            terminal_status == GoalStatus.STATUS_SUCCEEDED
            and final_goal_distance is not None
            and final_goal_distance <= float(self.limits['goal_tolerance_m']))
        fault_type = str(self.case['fault']['type'])
        expected_fault = fault_type != 'none'
        fault_injected = self._fault_injected or fault_type == 'wrong_initial_pose'
        endpoint_position_limit = (
            float(self.limits['localization_tolerance_m'])
            + self.POSITION_COMPARISON_TOLERANCE_M)
        endpoint_angular_limit = (
            float(self.limits['localization_tolerance_rad'])
            + self.ANGULAR_COMPARISON_TOLERANCE_RAD)
        localization_recovered = (
            final_localization_error is not None
            and final_localization_error <= endpoint_position_limit
            and final_localization_yaw_error is not None
            and final_localization_yaw_error <= endpoint_angular_limit
            and self._localization_stable_duration + 0.15 >= float(
                self.limits['stable_recovery_sec'])
            and (not expected_fault or fault_injected)
            and self._recovery_state != 'FAILED')
        collision_free = self._contact_samples == 0
        success = navigation_success and localization_recovered and collision_free
        recovery_latency = None
        if self._detection_wall is not None and self._recovery_end_wall is not None:
            recovery_latency = max(0.0, self._recovery_end_wall - self._detection_wall)
        return {
            'schema_version': 1,
            'case_id': self.case_id,
            'seed': int(self.case['seed']),
            'fault_type': fault_type,
            'fault_injected': bool(fault_injected),
            'fault_start_sec': self._fault_start_wall,
            'fault_end_sec': self._fault_end_wall,
            'detection_time_sec': self._detection_wall,
            'recovery_start_sec': self._recovery_start_wall,
            'recovery_end_sec': self._recovery_end_wall,
            'recovery_latency_sec': recovery_latency,
            'navigation_success': bool(navigation_success),
            'localization_recovered': bool(localization_recovered),
            'collision_free': bool(collision_free),
            'success': bool(success),
            'terminal_status': int(terminal_status),
            'error_code': None if error_code is None else int(error_code),
            'error_message': str(error_message),
            'goal': goal,
            'final_ground_truth_pose': self._ground_truth,
            'final_estimated_pose': self._estimate,
            'final_goal_distance_m': final_goal_distance,
            'final_localization_error_m': final_localization_error,
            'final_localization_error_rad': final_localization_yaw_error,
            'max_post_fault_localization_error_m': self._max_post_fault_error,
            'max_post_fault_localization_error_rad': self._max_post_fault_yaw_error,
            'path_length_m': float(self._path_length),
            'localization_stable_duration_sec': float(
                self._localization_stable_duration),
            'terminal_stable_duration_sec': float(self._terminal_stable_duration),
            'wall_duration_sec': float(self._wall_elapsed()),
            'odom_samples': int(self._odom_samples),
            'scan_samples': int(self._scan_samples),
            'amcl_samples': int(self._amcl_samples),
            'ground_truth_samples': int(self._ground_truth_samples),
            'cmd_vel_samples': int(self._cmd_samples),
            'contact_samples': int(self._contact_samples),
            'first_contact_wall_time_sec': self._first_contact_wall_time,
            'max_contact_depth_m': self._max_contact_depth_m,
            'contact_pairs': [
                list(pair) for pair in sorted(self._contact_pairs)],
            'recovery_attempts': int(self._recovery_attempts),
            'goal_reissues': int(self._goal_reissues),
        }

    def _write_versions(self) -> None:
        lines = [
            f'generated_utc: {datetime.now(timezone.utc).isoformat()}',
            f'platform: {platform.platform()}',
            f'python: {platform.python_version()}',
            f'ros_distro: {os.environ.get("ROS_DISTRO", "")}',
        ]
        for package in (
                'ros-jazzy-nav2-bringup', 'ros-jazzy-ros-gz', 'ros-jazzy-rviz2'):
            completed = subprocess.run(
                ['dpkg-query', '-W', package], capture_output=True, text=True, check=False)
            if completed.returncode == 0:
                lines.append(completed.stdout.strip())
        (self.output_dir / 'versions.txt').write_text(
            '\n'.join(lines) + '\n', encoding='utf-8')

    def close(self) -> None:
        self._samples_stream.close()
        self._events_stream.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CaseRunner()
    exit_code = 1
    try:
        result = node.run()
        node.get_logger().info(json.dumps(result, sort_keys=True))
        exit_code = 0 if result['success'] else 2
    except Exception as error:  # preserve evidence for task-level failures
        node.get_logger().error(f'case runner failed: {error!r}')
        try:
            node._write_event('runner_exception', error=repr(error))
        except Exception:
            pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == '__main__':
    main()

