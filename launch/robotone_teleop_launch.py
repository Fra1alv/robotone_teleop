from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare launch arguments
    config_file_path = PathJoinSubstitution([
        FindPackageShare('robotone_teleop'),
        'config',
        'teleop_config.yaml'
    ])

    logger = LaunchConfiguration('log_level')

    # Declare launch arguments for flexibility
    ld = LaunchDescription([
        DeclareLaunchArgument(
            name='config_path',
            default_value=config_filepath,
            description='teleop configuration'
        ),

        DeclareLaunchArgument(
            name='log_level',
            default_value='info',
            description='Logging level (info or debug)'
            )
    ])

    # Define the teleop node with remappings and parameters
    teleop_node = Node(
        package='robotone_teleop',
        executable='robotone_teleop_node',
        name='robotone_teleop_node',
        output='screen',
        arguments=['--ros-args', '--log-level', logger],
        remappings=[('/twist', '/robotone_twist')],
        parameters=[config_file_path]
    )

    # Add the node to the launch description
    ld.add_action(teleop_node)

    return ld
