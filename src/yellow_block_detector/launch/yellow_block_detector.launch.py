from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        # 启动RealSense相机
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='realsense2_camera_node',
            parameters=[{
                'align_depth': True,
                'enable_color': True,
                'enable_depth': True,
                'color_width': 640,
                'color_height': 480,
                'depth_width': 640,
                'depth_height': 480,
            }]
        ),
        
        # 启动黄色木块检测节点
        Node(
            package='yellow_block_detector',
            executable='yellow_block_detector',
            name='yellow_block_detector',
            parameters=[{
                'color_lower': [20, 100, 100],  # HSV下限 (黄色)
                'color_upper': [30, 255, 255],  # HSV上限 (黄色)
                'min_area': 500,  # 最小轮廓面积
            }]
        ),
    ])
