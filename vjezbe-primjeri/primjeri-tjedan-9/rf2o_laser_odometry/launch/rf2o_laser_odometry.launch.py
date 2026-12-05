import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Parameters come from a yaml file in config/:
#   ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py                       # config/rf2o.yaml (real car)
#   ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py config:=<path>/rf2o_sim.yaml   # simulator


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('rf2o_laser_odometry'), 'config', 'rf2o.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='rf2o parameter file'),
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            parameters=[LaunchConfiguration('config')],
        ),
    ])
