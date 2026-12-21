"""Turn the gamepad messages into velocity commands. Runs on the PC, next to the joystick."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare launch arguments
    config_filepath = PathJoinSubstitution([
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
    # The remapping only acts when topic_name is /cmd_vel, as in the package's own settings
    # file: then the commands go straight to the wheel controller. With the real-robot settings
    # the topic is /cmd_vel_joy, which the cmd_vel_arbiter on the robot reads.
    teleop_node = Node(
        package='robotone_teleop',
        executable='robotone_teleop_node',
        name='robotone_teleop_node',
        output='screen',
        arguments=['--ros-args', '--log-level', logger],
        remappings=[('/cmd_vel', '/diff_drive_controller/cmd_vel')],
        parameters=[LaunchConfiguration('config_path')]
    )

    # Add the node to the launch description
    ld.add_action(teleop_node)

    return ld
