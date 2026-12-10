import os
from glob import glob
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import PushRosNamespace, SetRemap

# Robot real. Antes de lanzar: export ROS_DOMAIN_ID=28 y ROS_LOCALHOST_ONLY=0
# Uso:  ros2 launch ./vision_real.launch.py                 (driver + control)
#       ros2 launch ./vision_real.launch.py control:=false  (solo driver, para pruebas)

AQUI = os.path.dirname(os.path.abspath(__file__))  # carpeta Sprint4
NAMESPACE = 'robot6'                                 # numero de grupo (G06)


def generate_launch_description():
    # Launch del driver del profe: el mismo que "ros2 launch jetbot_pro_ros2 jetbot.py"
    share = get_package_share_directory('jetbot_pro_ros2')
    driver = glob(os.path.join(share, '**', 'jetbot.py'), recursive=True)[0]

    return LaunchDescription([
        DeclareLaunchArgument('control', default_value='true',
                              description='Lanzar tambien aruco_servo_real.py'),

        # 1. Driver dentro de /robot6, para no mezclarse con los otros robots
        GroupAction([
            PushRosNamespace(NAMESPACE),
            # por si el driver usa el nombre absoluto /cmd_vel
            SetRemap(src='/cmd_vel', dst=f'/{NAMESPACE}/cmd_vel'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(driver)),
        ]),

        # 2. Control por vision (cuando el driver ya ha arrancado)
        TimerAction(period=8.0, actions=[ExecuteProcess(
            cmd=['python3', '-u', os.path.join(AQUI, 'aruco_servo_real.py')],
            cwd=AQUI, output='screen',
            condition=IfCondition(LaunchConfiguration('control')))]),
    ])
