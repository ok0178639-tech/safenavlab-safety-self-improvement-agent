from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(get_package_share_directory('trace_localization_recovery'))
    ros_gz_share = Path(get_package_share_directory('ros_gz_sim'))
    world = package_share / 'worlds' / 'localization_lab.sdf'
    model_path = package_share / 'models'
    bridge_config = package_share / 'config' / 'bridge.yaml'
    urdf = (package_share / 'config' / 'trace_diffbot.urdf').read_text(encoding='utf-8')

    headless = LaunchConfiguration('headless')
    gz_args = ['-r -s ', str(world)]

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(model_path)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(ros_gz_share / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_bridge',
            output='screen',
            parameters=[{'config_file': str(bridge_config)}],
            arguments=[
                '/world/localization_lab/set_pose@ros_gz_interfaces/srv/SetEntityPose',
            ],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': urdf, 'use_sim_time': True}],
        ),
        Node(
            package='trace_localization_recovery',
            executable='odom_tf_broadcaster',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='trace_localization_recovery',
            executable='scan_fault_relay',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
    ])

