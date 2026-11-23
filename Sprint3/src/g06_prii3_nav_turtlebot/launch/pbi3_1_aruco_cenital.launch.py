from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='g06_prii3_nav_turtlebot',
            executable='aruco_cenital',
            name='aruco_cenital',
            output='screen',
            parameters=[{'camera_index': 0}]
        )
    ])
