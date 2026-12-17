# Copyright 2026 Justo Dario Valverde
# Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).
"""GUI of the gait tuner, on your computer (the robot runs lsrc_mov_control/lsrc_gait_tuner.launch.py).

Arguments:
  robot_name         Namespace of the robot (the tuner is /<robot_name>/gait_tuner).
  local_output_file  Optional: the GUI also writes the saved gait here (e.g. the gait file of your repository).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='robot'),
        DeclareLaunchArgument('local_output_file', default_value=''),
        Node(package='lsrc_gait_tuner_gui', executable='gait_tuner_gui', name='gait_tuner_gui', output='screen',
             parameters=[{'robot_name': LaunchConfiguration('robot_name'),
                          'local_output_file': LaunchConfiguration('local_output_file')}]),
    ])
