from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(get_package_share_directory('trace_localization_recovery'))
    nav2_share = Path(get_package_share_directory('nav2_bringup'))
    sim_launch = package_share / 'launch' / 'sim_only.launch.py'
    map_yaml = package_share / 'maps' / 'localization_lab.yaml'
    params_file = package_share / 'config' / 'nav2_params.yaml'
    rviz_config = nav2_share / 'rviz' / 'nav2_default_view.rviz'

    use_rviz = LaunchConfiguration('use_rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim_launch)),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2_share / 'launch' / 'bringup_launch.py')),
            launch_arguments={
                'map': str(map_yaml),
                'params_file': str(params_file),
                'use_sim_time': use_sim_time,
                'autostart': 'True',
                'use_composition': 'False',
                'use_respawn': 'False',
            }.items(),
        ),
        Node(
            package='trace_localization_recovery',
            executable='recovery_supervisor',
            name='recovery_supervisor',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'map_yaml': str(map_yaml),
            }],
        ),
        Node(
            package='trace_localization_recovery',
            executable='safety_cmd_gate',
            name='safety_cmd_gate',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', str(rviz_config)],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(use_rviz),
            output='screen',
        ),
    ])

