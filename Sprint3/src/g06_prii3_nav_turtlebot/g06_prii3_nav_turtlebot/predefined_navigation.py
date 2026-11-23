#!/usr/bin/env python3
import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped

def create_pose(navigator, x, y, z_orient=0.0, w_orient=1.0):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    pose.pose.orientation.z = float(z_orient)
    pose.pose.orientation.w = float(w_orient)
    return pose

def main():
    rclpy.init()
    navigator = BasicNavigator()

    # 1. Pose Inicial capturada de /amcl_pose
    initial_pose = create_pose(navigator, -1.00436, 3.65257, -0.01305, 0.99991)
    navigator.setInitialPose(initial_pose)

    navigator.get_logger().info('Esperando a que Nav2 este activo...')
    navigator.waitUntilNav2Active()

    # 2. Ruta predefinida: puerta -> destino final dentro del laboratorio F1L3
    waypoints = [
        create_pose(navigator, 0.75665, 0.40293),
        create_pose(navigator, -1.58517, 2.95841),
    ]

    navigator.get_logger().info('Iniciando navegacion predefinida...')
    navigator.followWaypoints(waypoints)

    while not navigator.isTaskComplete():
        rclpy.spin_once(navigator, timeout_sec=0.2)

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        navigator.get_logger().info('Navegacion predefinida completada con exito.')
    else:
        navigator.get_logger().warn('La navegacion no se pudo completar.')

    rclpy.shutdown()

if __name__ == '__main__':
    main()
