# MIT License

# Copyright (c) 2020 Hongrui Zheng

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo
from ament_index_python.packages import get_package_share_directory
import os
import yaml

# Maps live in this package's maps/ folder (installed to share/particle_filter/maps):
#   ros2 launch particle_filter localize_launch.py                 # map from localize.yaml (map_server: map)
#   ros2 launch particle_filter localize_launch.py map:=Silverstone_map   # <pkg>/maps/Silverstone_map.yaml
#   ros2 launch particle_filter localize_launch.py map:=/abs/path/to/map.yaml
#   ros2 launch particle_filter localize_launch.py maps_dir:=/other/maps map:=lab1
# Simulator: the simulator already serves its map on /map_server, so no map server is started
# here and the map argument is ignored; config/localize_sim.yaml is used:
#   ros2 launch particle_filter localize_launch.py sim:=true
PKG_SHARE = get_package_share_directory('particle_filter')
DEFAULT_MAPS_DIR = os.path.join(PKG_SHARE, 'maps')
CONFIG = os.path.join(PKG_SHARE, 'config', 'localize.yaml')
SIM_CONFIG = os.path.join(PKG_SHARE, 'config', 'localize_sim.yaml')


def is_true(value):
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def make_nodes(context):
    sim = is_true(LaunchConfiguration('sim').perform(context))
    config = LaunchConfiguration('localize_config').perform(context) or (SIM_CONFIG if sim else CONFIG)
    use_sim_time = is_true(LaunchConfiguration('use_sim_time').perform(context))

    params = [config, {'use_sim_time': use_sim_time}]
    rate = LaunchConfiguration('publish_rate').perform(context)
    if rate != '':
        params.append({'publish_rate': float(rate)})
    pf_node = Node(
        package='particle_filter',
        executable='particle_filter',
        name='particle_filter',
        output='screen',
        parameters=params
    )

    if sim:
        # the simulator runs its own map_server with its map: a second one would clash with it
        return [LogInfo(msg=f'particle_filter: simulator mode, map from the simulator, config {config}'),
                pf_node]

    map_arg = LaunchConfiguration('map').perform(context)
    if map_arg == '':
        map_arg = yaml.safe_load(open(config, 'r'))['map_server']['ros__parameters']['map']
    maps_dir = os.path.expanduser(LaunchConfiguration('maps_dir').perform(context))
    yaml_file = map_arg if map_arg.endswith('.yaml') else os.path.join(maps_dir, map_arg + '.yaml')
    if not os.path.isfile(yaml_file):
        raise RuntimeError(f'particle_filter: map not found: {yaml_file}')

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': yaml_file},
                    {'topic': 'map'},
                    {'frame_id': 'map'},
                    {'use_sim_time': use_sim_time}]
    )
    nav_lifecycle_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time},
                    {'autostart': True},
                    {'node_names': ['map_server']}]
    )
    return [LogInfo(msg=f'particle_filter: map {yaml_file}, config {config}'),
            nav_lifecycle_node, map_server_node, pf_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false',
                              description='true = run next to the F1TENTH simulator (its map, localize_sim.yaml)'),
        DeclareLaunchArgument('localize_config', default_value='',
                              description='parameter file; empty = localize.yaml (sim:=true: localize_sim.yaml)'),
        DeclareLaunchArgument('map', default_value='',
                              description='map name in maps_dir, or a path to a map .yaml; empty = from the config'),
        DeclareLaunchArgument('maps_dir', default_value=DEFAULT_MAPS_DIR,
                              description='folder with <map>.yaml/.pgm (default: particle_filter/maps)'),
        DeclareLaunchArgument('publish_rate', default_value='',
                              description='pose output rate in Hz (0 = every scan); empty = value from the config'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='use /clock (only if something publishes it, e.g. a rosbag with --clock)'),
        OpaqueFunction(function=make_nodes),
    ])
