# Copyright 2026 Justo Dario Valverde
# Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).
"""Tune the gait on the robot: gait_tuner + KT (the gait tuner replaces the FTG; do not run both).

Run it on the robot (with the controllers up and without the normal locomotion), and the GUI on your computer:
  ros2 launch lsrc_gait_tuner_gui gait_tuner_gui.launch.py robot_name:=<robot_name>

Arguments:
  robot_name    Namespace of the nodes and topics.
  params_file   YAML with the robot parameters (the same as for lsrc_movement.launch.py).
  gait_file     Optional YAML loaded after params_file (the gait tuned before): the tuner starts from it.
  output_file   Where gait_tuner/save writes the tuned gait (usually the same file as gait_file).
  use_sim_time  true in Gazebo.
  log_level     info, warn, debug...
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    name = LaunchConfiguration('robot_name').perform(context)
    params = [LaunchConfiguration('params_file').perform(context)]
    gait = LaunchConfiguration('gait_file').perform(context)
    if gait:
        params.append(gait)
    params.append({'use_sim_time': LaunchConfiguration('use_sim_time').perform(context) == 'true'})
    log = ['--ros-args', '--log-level', LaunchConfiguration('log_level').perform(context)]
    tuner_params = params + [{'tuner.output_file': LaunchConfiguration('output_file').perform(context)}]
    return [
        Node(package='lsrc_mov_control', executable='gait_tuner', name='gait_tuner', namespace=name,
             parameters=tuner_params, arguments=log, output='screen'),
        Node(package='lsrc_mov_control', executable='kinematic_translator', name='kinematic_translator',
             namespace=name, parameters=params, arguments=log, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='robot'),
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('gait_file', default_value=''),
        DeclareLaunchArgument('output_file', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=nodes),
    ])
