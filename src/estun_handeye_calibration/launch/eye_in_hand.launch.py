from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration("config")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("estun_handeye_calibration"),
                        "config",
                        "eye_in_hand.yaml",
                    ]
                ),
            ),
            Node(
                package="estun_handeye_calibration",
                executable="handeye_node",
                name="estun_handeye_calibration",
                output="screen",
                parameters=[config],
            ),
        ]
    )
