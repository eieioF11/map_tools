import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def launch_setup(context, *args, **kwargs):
    map_loader_dir = get_package_share_directory('map_loader')
    map_filename = LaunchConfiguration('map_filename').perform(context) or os.path.join(
        map_loader_dir, 'map', 'map.yaml'
    )
    use_dummy_scan = LaunchConfiguration('use_dummy_scan').perform(context).lower() in ('true', '1', 'yes')
    launch_rviz = LaunchConfiguration('rviz').perform(context).lower() in ('true', '1', 'yes')
    scan_topic = LaunchConfiguration('scan_topic').perform(context)

    container = ComposableNodeContainer(
        name='map_tools_test_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            # 1. Static YAML/PGM map -> /map
            ComposableNode(
                package='map_loader',
                plugin='map_tools::MapLoader',
                name='map_loader',
                parameters=[{
                    'map_filename': map_filename,
                    'map_loader.topic_name.map': '/map',
                    'map_loader.publish_rate': 1.0,
                    'map_loader.log_level': 'INFO',
                }],
            ),
            # 2. /map -> /map_tools/cost_map (distance field)
            ComposableNode(
                package='cost_map',
                plugin='map_tools::CostMap',
                name='cost_map_node',
                parameters=[{
                    'cost_map.topic_name.map': '/map',
                    'cost_map.topic_name.cost_map': '/map_tools/cost_map',
                    'cost_map.publish_rate': 1.0,
                    'cost_map.threshold': 20,
                    'cost_map.alpha': -0.2,
                    'cost_map.beta': -1.0,
                    'cost_map.log_level': 'INFO',
                }],
            ),
            # 3. 2D LaserScan -> /test/points
            ComposableNode(
                package='scan_to_pointcloud',
                plugin='map_tools::ScanToPointCloud',
                name='scan_to_pointcloud_node',
                parameters=[{
                    'scan_to_pointcloud.topic_name.laser': scan_topic,
                    'scan_to_pointcloud.topic_name.cloud': '/test/points',
                    'scan_to_pointcloud.filter.use_voxelgrid': False,
                    'scan_to_pointcloud.log_level': 'INFO',
                }],
            ),
            # 4. Crop box self-hit removal -> /test/points_removed
            ComposableNode(
                package='pointcloud_removal',
                plugin='map_tools::PointCloudRemoval',
                name='pointcloud_removal_node',
                parameters=[{
                    'pointcloud_removal.topic_name.in_cloud': '/test/points',
                    'pointcloud_removal.topic_name.out_cloud': '/test/points_removed',
                    'pointcloud_removal.limit.front': 0.4,
                    'pointcloud_removal.limit.rear': -0.4,
                    'pointcloud_removal.limit.left': 0.4,
                    'pointcloud_removal.limit.right': -0.4,
                    'pointcloud_removal.log_level': 'INFO',
                }],
            ),
            # 5. Filtered PointCloud2 -> /test/live_map & /test/storage_map
            ComposableNode(
                package='pointcloud_to_grid',
                plugin='map_tools::PointCloudToGrid',
                name='pointcloud_to_grid_node',
                parameters=[{
                    'pointcloud_to_grid.topic_name.cloud': '/test/points_removed',
                    'pointcloud_to_grid.topic_name.map': '/test/live_map',
                    'pointcloud_to_grid.topic_name.storage_map': '/test/storage_map',
                    'pointcloud_to_grid.tf_frame.map_frame': 'map',
                    'pointcloud_to_grid.tf_frame.robot_frame': 'base_link',
                    'pointcloud_to_grid.storage_map.publish_rate': 0.5,
                    'pointcloud_to_grid.storage_map.que_size': 5,
                    'pointcloud_to_grid.filter.voxelgrid_size': 0.1,
                    'pointcloud_to_grid.filter.h_min': -0.5,
                    'pointcloud_to_grid.filter.h_max': 1.5,
                    'pointcloud_to_grid.grid_map_info.resolution': 0.1,
                    'pointcloud_to_grid.grid_map_info.width': 12.0,
                    'pointcloud_to_grid.grid_map_info.height': 12.0,
                    'pointcloud_to_grid.log_level': 'INFO',
                }],
            ),
            # 6. Filtered PointCloud2 -> /test/reprojected_scan
            ComposableNode(
                package='pointcloud_to_scan',
                plugin='map_tools::PointCloudToScan',
                name='pointcloud_to_scan_node',
                parameters=[{
                    'pointcloud_to_scan.topic_name.cloud': '/test/points_removed',
                    'pointcloud_to_scan.topic_name.laser': '/test/reprojected_scan',
                    'pointcloud_to_scan.filter.h_min': -0.5,
                    'pointcloud_to_scan.filter.h_max': 1.5,
                    'pointcloud_to_scan.range.min': 0.1,
                    'pointcloud_to_scan.range.max': 15.0,
                    'pointcloud_to_scan.log_level': 'INFO',
                }],
            ),
        ],
        output='screen',
    )

    actions = [
        # Static TF map -> base_link for standalone testing
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_base_link_tf',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.0',
                '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                '--frame-id', 'map', '--child-frame-id', 'base_link',
            ],
        ),
        container,
    ]

    if use_dummy_scan:
        actions.append(
            Node(
                package='map_loader',
                executable='dummy_scan_pub.py',
                name='dummy_scan_publisher',
                parameters=[{'topic': scan_topic, 'frame_id': 'base_link', 'rate_hz': 10.0}],
                output='screen',
            )
        )

    if launch_rviz:
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'map_filename',
            default_value='',
            description='Path to map YAML file (empty uses bundled map_loader/map/map.yaml).',
        ),
        DeclareLaunchArgument(
            'scan_topic',
            default_value='/test/scan',
            description='Input LaserScan topic.',
        ),
        DeclareLaunchArgument(
            'use_dummy_scan',
            default_value='true',
            description='Publish synthetic 360-deg LaserScan automatically.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Also launch RViz2.',
        ),
        OpaqueFunction(function=launch_setup),
    ])
