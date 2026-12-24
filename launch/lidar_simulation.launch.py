from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    lidar_simulation_path = get_package_share_directory('lidar_simulation')

    urdf_path = os.path.join(
        lidar_simulation_path, 'urdf', 'lidar.urdf'
    )

    config_path = os.path.join(
        lidar_simulation_path, 'config', 'lidar_setting.yaml'
    )
    with open(urdf_path, 'r') as file:
        robot_description = file.read()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description
            }]
        ),
        Node(
            package='lidar_simulation',
            executable='lidar_publisher',
            parameters=[
                config_path
            ]
        )

    ])