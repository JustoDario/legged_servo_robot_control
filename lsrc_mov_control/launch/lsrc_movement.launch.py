# Copyright 2026 Justo Dario Valverde
# Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).
"""Start the locomotion pipeline (FTG + KT) of one robot.

Arguments:
  robot_name    Namespace of the nodes and topics (e.g. /my_robot/cmd_vel).
  params_file   YAML with the robot parameters (legs, gaits, IK plugin...).
  gait_file     Optional YAML loaded after params_file: overrides the gait (`movement.*`, `speed.*`), e.g. the gait
                tuned on the real robot with lsrc_gait_tuner.launch.py.
  emotes_file   Optional YAML with the emotes (overrides `emotes_file` of params_file).
  use_sim_time  true in Gazebo.
  log_level     info, warn, debug...
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def robot_params(context):
    """Parameter list of the robot: params_file, then gait_file and emotes_file if given."""
    params = [LaunchConfiguration('params_file').perform(context)]
    gait = LaunchConfiguration('gait_file').perform(context)
    if gait:
        params.append(gait)
    params.append({'use_sim_time': LaunchConfiguration('use_sim_time').perform(context) == 'true'})
    emotes = LaunchConfiguration('emotes_file').perform(context)
    if emotes:
        params.append({'emotes_file': emotes})
    return params


def nodes(context):
    name = LaunchConfiguration('robot_name').perform(context)
    params = robot_params(context)
    log = ['--ros-args', '--log-level', LaunchConfiguration('log_level').perform(context)]
    return [
        Node(package='lsrc_mov_control', executable='foot_trajectory_generator',
             name='foot_trajectory_generator', namespace=name, parameters=params, arguments=log,
             output='screen'),
        Node(package='lsrc_mov_control', executable='kinematic_translator',
             name='kinematic_translator', namespace=name, parameters=params, arguments=log,
             output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='robot'),
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('gait_file', default_value=''),
        DeclareLaunchArgument('emotes_file', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=nodes),
    ])
