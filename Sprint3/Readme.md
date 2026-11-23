Sprint 3 - Grupo 06 (Simulación)

Proyecto de percepción ArUco y navegación en ROS 2 Humble, Gazebo y Nav2.

Compilación

cd ~/ros2_ws
colcon build --packages-select g06_prii3_nav_turtlebot g06_prii3_nav_jetbot
source install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi


Ejecución

1. ArUco cámara cenital (PBI 3.1):

ros2 launch g06_prii3_nav_turtlebot pbi3_1_aruco_cenital.launch.py
ros2 topic echo /aruco_cenital_info


2. Navegación guiada en RViz2 (PBI 3.2):

ros2 launch g06_prii3_nav_turtlebot pbi3_2_guided.launch.py


3. Navegación predefinida (PBI 3.3):

ros2 launch g06_prii3_nav_turtlebot pbi3_3_predefined.launch.py


4. Navegación autónoma con ArUco (PBI 3.4):

ros2 launch g06_prii3_nav_turtlebot pbi3_4_autonomous.launch.py

