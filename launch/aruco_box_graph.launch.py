from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('aruco_box_graph')
    default_params = os.path.join(pkg_share, 'config', 'node.yaml')

    params = LaunchConfiguration('params')
    camera_ns = LaunchConfiguration('camera_ns')

    return LaunchDescription([
        # default to the file in the package share
        DeclareLaunchArgument('params', default_value=default_params),
        DeclareLaunchArgument('camera_ns', default_value=''),

        Node(
            package='aruco_box_graph',
            executable='aruco_box_graph_node',
            name='aruco_box_graph',
            parameters=[params],
            remappings=[
                ('/camera/image_raw', [camera_ns, '/image_raw']),
                ('/camera/camera_info', [camera_ns, '/camera_info']),
            ],
        )
    ])
