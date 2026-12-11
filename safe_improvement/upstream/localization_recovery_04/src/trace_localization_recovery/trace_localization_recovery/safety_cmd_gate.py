#!/usr/bin/env python3
"""Fail-closed velocity gate controlled by localization trust state."""

import json
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from std_msgs.msg import String


class SafetyCommandGate(Node):
    """Forward Nav2 velocity only while the recovery supervisor says NORMAL."""

    def __init__(self) -> None:
        super().__init__('safety_cmd_gate')
        self.declare_parameter('state_timeout_sec', 1.0)
        self.declare_parameter('command_timeout_sec', 0.30)
        self._state_timeout = float(self.get_parameter('state_timeout_sec').value)
        self._command_timeout = float(
            self.get_parameter('command_timeout_sec').value)
        self._state = 'STARTUP'
        self._last_state_monotonic = None
        self._last_command_monotonic = None
        self._navigation_active = False
        self._publisher = self.create_publisher(Twist, '/cmd_vel', 20)
        self.create_subscription(Twist, '/cmd_vel_nav', self._on_command, 20)
        self.create_subscription(
            GoalStatusArray,
            '/navigate_to_pose/_action/status',
            self._on_navigation_status,
            20,
        )
        self.create_subscription(String, '/recovery/state', self._on_state, 20)
        self.create_subscription(
            String, '/recovery/diagnostics', self._on_diagnostics, 20)
        self.create_timer(0.05, self._enforce_stop)

    def _trusted(self) -> bool:
        return (
            self._state == 'NORMAL'
            and self._last_state_monotonic is not None
            and time.monotonic() - self._last_state_monotonic <= self._state_timeout
        )

    def _accept_state(self, message: String) -> None:
        try:
            payload = json.loads(message.data)
            state = str(payload['state'])
        except (KeyError, TypeError, ValueError):
            self._state = 'INVALID'
            self._last_state_monotonic = time.monotonic()
            return
        self._state = state
        self._last_state_monotonic = time.monotonic()
        if state != 'NORMAL':
            self._publisher.publish(Twist())

    def _on_state(self, message: String) -> None:
        self._accept_state(message)

    def _on_diagnostics(self, message: String) -> None:
        self._accept_state(message)

    def _on_navigation_status(self, message: GoalStatusArray) -> None:
        moving_states = {
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING,
        }
        self._navigation_active = any(
            status.status in moving_states for status in message.status_list)
        if not self._navigation_active:
            self._publisher.publish(Twist())

    def _on_command(self, message: Twist) -> None:
        self._last_command_monotonic = time.monotonic()
        self._publisher.publish(
            message if self._trusted() and self._navigation_active else Twist())

    def _enforce_stop(self) -> None:
        command_fresh = (
            self._last_command_monotonic is not None
            and time.monotonic() - self._last_command_monotonic
            <= self._command_timeout
        )
        if not self._trusted() or not self._navigation_active or not command_fresh:
            self._publisher.publish(Twist())


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetyCommandGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        if rclpy.ok():
            node._publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
