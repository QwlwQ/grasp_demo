import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('grasp'),
        'config',
        'camera_target_transform.yaml')

    config_file_arg = DeclareLaunchArgument(
        'config_file', default_value=default_config,
        description='Camera target transformation YAML file')
    auto_execute_arg = DeclareLaunchArgument(
        'auto_execute', default_value='false',
        description='Immediately submit every valid camera target to MoveIt')

    node = Node(
        package='grasp',
        executable='camera_target_transform_node',
        name='camera_target_transform_node',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'auto_execute': LaunchConfiguration('auto_execute'),
            },
        ],
    )

    return LaunchDescription([
        config_file_arg,
        auto_execute_arg,
        node,
    ])
