"""Pure pursuit + raceline visualizer in the simulator.

  ros2 launch pure_pursuit sim_pure_pursuit_launch.py                          # parameters from /sim_ws/config/sim_config.yaml
  ros2 launch pure_pursuit sim_pure_pursuit_launch.py raceline:=e7_floor5      # racelines/e7_floor5.csv
  ros2 launch pure_pursuit sim_pure_pursuit_launch.py raceline:=/sim_ws/src/student/waypoints_odom.csv
  ros2 launch pure_pursuit sim_pure_pursuit_launch.py pure_pursuit:=false      # only draw the raceline

Parameters come from the mounted /sim_ws/config/sim_config.yaml (vjezbe-primjeri/config/ on the host), so changing
them needs only a relaunch, no rebuild. Without that file, the package's config/sim_config.yaml is used.
config:=<path> picks another file.

raceline / waypoints_path: a file name in this package's racelines/ folder (".csv" optional) or an absolute path.
Columns x, y[, v]: without v the line is drawn in one colour, with v it is coloured by speed (blue slow .. red fast).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


MOUNTED_CONFIG = '/sim_ws/config/sim_config.yaml'
PACKAGE_CONFIG = os.path.join(get_package_share_directory('pure_pursuit'), 'config', 'sim_config.yaml')


def has_pure_pursuit(path):
    with open(path) as f:
        return 'pure_pursuit' in (yaml.safe_load(f) or {})


def setup(context):
    config = LaunchConfiguration('config').perform(context)
    if not config:
        config = MOUNTED_CONFIG if os.path.isfile(MOUNTED_CONFIG) and has_pure_pursuit(MOUNTED_CONFIG) \
            else PACKAGE_CONFIG
    if not os.path.isfile(config):
        raise RuntimeError(f'config:={config} does not exist')
    raceline = LaunchConfiguration('raceline').perform(context)
    params = [config] + ([{'waypoints_path': raceline}] if raceline else [])
    return [
        LogInfo(msg=f'[pure_pursuit] parameters from {config}'),
        Node(package='pure_pursuit', executable='pure_pursuit', name='pure_pursuit', output='screen',
             parameters=params, condition=IfCondition(LaunchConfiguration('pure_pursuit'))),
        Node(package='pure_pursuit', executable='waypoint_visualizer', name='waypoint_visualizer_node',
             output='screen', parameters=params),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='',
                              description='parameter file; empty = /sim_ws/config/sim_config.yaml if it has a '
                                          'pure_pursuit section, else the package config/sim_config.yaml'),
        DeclareLaunchArgument('raceline', default_value='',
                              description='file in racelines/ or an absolute path; empty = from the config'),
        DeclareLaunchArgument('pure_pursuit', default_value='true',
                              description='false: only the waypoint visualizer'),
        OpaqueFunction(function=setup),
    ])
