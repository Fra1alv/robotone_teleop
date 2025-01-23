import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    # Declare launch arguments
    teleop_config = LaunchConfiguration('teleop_config')
    config_filepath = LaunchConfiguration('config_filepath')
    logger = LaunchConfiguration('log_level')

    # Declare launch arguments for flexibility
    ld = LaunchDescription([
        DeclareLaunchArgument('teleop_config', default_value='teleop',
                              description='teleop configuration (e.g., xbox, ps4)'),
        DeclareLaunchArgument('config_filepath', default_value=[TextSubstitution(text=os.path.join(
            get_package_share_directory('robotone_teleop'), 'config', '')), teleop_config,
            TextSubstitution(text='_config.yaml')],
            description='Path to the teleop configuration file'),
        DeclareLaunchArgument('log_level', default_value='debug',
                              description='Logging level (info or debug)')])

    # Define the teleop node with remappings and parameters
    teleop_node = Node(
        package='robotone_teleop',
        executable='robotone_teleop_node',
        name='robotone_teleop_node',
        output='screen',
        arguments=['--ros-args', '--log-level', logger],
        remappings=[('/twist', '/robotone_twist')],
        parameters=[config_filepath]
    )

    # Add the node to the launch description
    ld.add_action(teleop_node)

    return ld
