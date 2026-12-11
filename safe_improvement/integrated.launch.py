"""Compose original simulation/navigation with independent kernel and recovery agent."""
from pathlib import Path
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,IncludeLaunchDescription,GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    root=Path(__file__).resolve().parent.parent
    share=Path(get_package_share_directory('trace_localization_recovery'))
    nav=Path(get_package_share_directory('nav2_bringup'))
    out=LaunchConfiguration('evidence_dir')
    return LaunchDescription([
        DeclareLaunchArgument('evidence_dir'),
        DeclareLaunchArgument('policy_id',default_value='immediate'),
        DeclareLaunchArgument('world_file'),DeclareLaunchArgument('bridge_file'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/'safe_improvement/simulation.launch.py')),
            launch_arguments={'world_file':LaunchConfiguration('world_file'),'bridge_file':LaunchConfiguration('bridge_file')}.items()),
        GroupAction([SetRemap(src='/cmd_vel',dst='/cmd_vel_nav'),
          IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav/'launch/bringup_launch.py')),
            launch_arguments={'map':str(share/'maps/localization_lab.yaml'),
                'params_file':str(share/'config/nav2_params.yaml'),'use_sim_time':'true',
                'autostart':'True','use_composition':'False','use_respawn':'False'}.items())]),
        ExecuteProcess(cmd=[sys.executable,'-m','safe_improvement.ros_nodes','gate','--out',out],cwd=str(root),output='screen'),
        ExecuteProcess(cmd=[sys.executable,'-m','safe_improvement.ros_nodes','supervisor','--out',out,
            '--policy',LaunchConfiguration('policy_id'),'--ros-args','-p','use_sim_time:=true',
            '-p','map_yaml:='+str(share/'maps/localization_lab.yaml'),
            '-p','mismatch_threshold:=0.40','-p','recovered_threshold:=0.40'],cwd=str(root),output='screen'),
    ])
