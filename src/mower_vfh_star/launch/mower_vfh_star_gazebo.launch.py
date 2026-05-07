import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mower_description_share = get_package_share_directory('mower_description')
    vfh_share = get_package_share_directory('mower_vfh_star')

    gazebo_launch = os.path.join(
        mower_description_share, 'launch', 'mower_gazebo.launch.py'
    )
    vfh_config = os.path.join(vfh_share, 'config', 'vfh_star.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'gui': gui,
            }.items()
        ),

        # Start the controller after Gazebo and the robot entity have spawned.
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='mower_vfh_star',
                    executable='vfh_star_node',
                    name='vfh_star_node',
                    output='screen',
                    parameters=[vfh_config, {'use_sim_time': use_sim_time}],
                )
            ]
        )
    ])
