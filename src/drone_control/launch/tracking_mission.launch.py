import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_control = get_package_share_directory('drone_control')
    config_file = os.path.join(pkg_control, 'config', 'tracker_params.yaml')

    detector_node = Node(
        package='drone_perception',
        executable='detector_node',
        name='detector_node',
        output='screen',
        parameters=[config_file]
    )

    controller_node = Node(
        package='drone_control',
        executable='tracker_controller',
        name='tracker_controller',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([
        detector_node,
        controller_node
    ])