import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('map_loader')
    default_map_yaml = os.path.join(pkg_dir, 'map', 'map.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_filename',
            default_value=default_map_yaml,
            description='Path to the map YAML file to load.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock.',
        ),
        Node(
            package='map_loader',
            executable='map_loader',
            parameters=[
                {
                    'map_filename': LaunchConfiguration('map_filename'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                }
            ],
            output='screen',
        ),
    ])
