"""Original robot and world with a read-only full-body physics contact observer."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable,DeclareLaunchArgument,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share=Path(get_package_share_directory('trace_localization_recovery'))
    ros_gz=Path(get_package_share_directory('ros_gz_sim'))
    return LaunchDescription([
        DeclareLaunchArgument('world_file'),DeclareLaunchArgument('bridge_file'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',str(share/'models')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(ros_gz/'launch/gz_sim.launch.py')),
            launch_arguments={'gz_args':['-r -s ',LaunchConfiguration('world_file')],'on_exit_shutdown':'true'}.items()),
        Node(package='ros_gz_bridge',executable='parameter_bridge',name='gz_bridge',output='screen',
            parameters=[{'config_file':LaunchConfiguration('bridge_file')}],
            arguments=['/world/localization_lab/set_pose@ros_gz_interfaces/srv/SetEntityPose']),
        Node(package='robot_state_publisher',executable='robot_state_publisher',
            parameters=[{'robot_description':(share/'config/trace_diffbot.urdf').read_text(),'use_sim_time':True}]),
        Node(package='trace_localization_recovery',executable='odom_tf_broadcaster',parameters=[{'use_sim_time':True}]),
        Node(package='trace_localization_recovery',executable='scan_fault_relay',parameters=[{'use_sim_time':True}]),
    ])
