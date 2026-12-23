from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from estun_vision.model_path import DEFAULT_MODEL_PATH


def generate_launch_description():
    start_camera = LaunchConfiguration("start_camera")
    model_path = LaunchConfiguration("model_path")
    publish_base_points = LaunchConfiguration("publish_base_points")

    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"]
            )
        ),
        launch_arguments={
            "align_depth.enable": "true",
            "enable_color": "true",
            "enable_depth": "true",
            "rgb_camera.color_profile": "640x480x30",
            "depth_module.depth_profile": "640x480x30",
        }.items(),
        condition=IfCondition(start_camera),
    )

    vision_node = Node(
        package="estun_vision",
        executable="estun_vision_node",
        name="estun_vision_node",
        output="screen",
        parameters=[
            PathJoinSubstitution(
                [FindPackageShare("estun_vision"), "config", "vision.yaml"]
            ),
            {
                "model_path": model_path,
                "publish_base_points": publish_base_points,
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_camera", default_value="false"),
            DeclareLaunchArgument(
                "model_path",
                default_value=DEFAULT_MODEL_PATH,
            ),
            DeclareLaunchArgument("publish_base_points", default_value="false"),
            camera_launch,
            vision_node,
        ]
    )
