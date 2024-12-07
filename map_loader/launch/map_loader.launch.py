import os
import sys
from glob import glob
from launch_ros.descriptions import ComposableNode
from launch_ros.actions import Node
from launch_ros.actions import ComposableNodeContainer
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription


def generate_launch_description():
    pkg_dir = get_package_share_directory('map_loader')
    list = [
        Node(
                package="map_loader",
                executable="map_loader",
                parameters=[
                    {
                        "map_filename": os.path.join(
                            pkg_dir, "map", "map.yaml"
                        )
                    }
                ],
                output="screen",
        )
    ]

    return LaunchDescription(list)