#!/usr/bin/env python3
"""Relay Gazebo scans and expose deterministic runtime fault controls."""

from copy import deepcopy
import math
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFaultRelay(Node):
    """Publish `/scan` from `/scan_raw` with parameter-controlled degradation."""

    def __init__(self) -> None:
        super().__init__('scan_fault_relay')
        self.declare_parameter('mode', 'normal')
        self.declare_parameter('sector_min_rad', -0.55)
        self.declare_parameter('sector_max_rad', 0.55)
        self.declare_parameter('noise_stddev_m', 0.0)
        self.declare_parameter('seed', 0)
        self._mode = str(self.get_parameter('mode').value)
        self._sector_min = float(self.get_parameter('sector_min_rad').value)
        self._sector_max = float(self.get_parameter('sector_max_rad').value)
        self._noise_stddev = float(self.get_parameter('noise_stddev_m').value)
        self._rng = random.Random(int(self.get_parameter('seed').value))
        self._publisher = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self._subscription = self.create_subscription(
            LaserScan, '/scan_raw', self._on_scan, qos_profile_sensor_data)
        self.add_on_set_parameters_callback(self._on_parameters)

    def _on_parameters(self, parameters):
        next_values = {
            'mode': self._mode,
            'sector_min_rad': self._sector_min,
            'sector_max_rad': self._sector_max,
            'noise_stddev_m': self._noise_stddev,
        }
        seed = None
        for parameter in parameters:
            if parameter.name in next_values:
                next_values[parameter.name] = parameter.value
            elif parameter.name == 'seed':
                seed = int(parameter.value)
        mode = str(next_values['mode'])
        if mode not in {'normal', 'blackout', 'sector_mask', 'noise'}:
            return SetParametersResult(successful=False, reason='unsupported scan mode')
        self._mode = mode
        self._sector_min = float(next_values['sector_min_rad'])
        self._sector_max = float(next_values['sector_max_rad'])
        self._noise_stddev = max(0.0, float(next_values['noise_stddev_m']))
        if seed is not None:
            self._rng.seed(seed)
        return SetParametersResult(successful=True)

    def _on_scan(self, msg: LaserScan) -> None:
        if self._mode == 'blackout':
            return
        output = deepcopy(msg)
        if self._mode == 'sector_mask':
            for index in range(len(output.ranges)):
                angle = output.angle_min + index * output.angle_increment
                if self._sector_min <= angle <= self._sector_max:
                    # A partial sensor dropout is represented as NaN samples,
                    # which LaserScan permits for invalid measurements and
                    # which is distinguishable from ordinary out-of-range inf.
                    output.ranges[index] = math.nan
        elif self._mode == 'noise' and self._noise_stddev > 0.0:
            for index, value in enumerate(output.ranges):
                if math.isfinite(value):
                    output.ranges[index] = min(
                        output.range_max,
                        max(output.range_min, value + self._rng.gauss(0.0, self._noise_stddev)),
                    )
        output.header.frame_id = 'lidar_link'
        self._publisher.publish(output)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScanFaultRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

