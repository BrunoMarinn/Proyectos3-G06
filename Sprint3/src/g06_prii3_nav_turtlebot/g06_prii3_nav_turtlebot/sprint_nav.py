#!/usr/bin/env python3
import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped

def create_pose(navigator, x, y, z_orient=0.0, w_orient=1.0):
    """Función auxiliar para crear un objeto PoseStamped"""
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

    # 1. Pose Inicial (3.59, 3.63)
    initial_pose = create_pose(navigator, 3.59499, 3.63092)
    navigator.setInitialPose(initial_pose)

    print("Esperando a que Nav2 esté activo...")
    navigator.waitUntilNav2Active()

    # 2. Ruta de Waypoints (Punto 1, NUEVO Punto 2, Punto 3)
    waypoints = [
        create_pose(navigator, -2.66925, 6.68151),                                # Punto 1
        create_pose(navigator, -3.419860363006592, 5.69347620010376, z_orient=0.707, w_orient=0.707), # Punto 2 (Actualizado)
        create_pose(navigator, -3.3210206031799316, 4.657169342041016)                                # Punto 3 (Meta final)
    ]

    print("Iniciando ruta secuencial por los 3 waypoints...")
    navigator.followWaypoints(waypoints)

    # 3. Monitorear progreso
    i = 0
    while not navigator.isTaskComplete():
        i += 1
        feedback = navigator.getFeedback()
        if feedback and i % 5 == 0:
            print(f'Navegando hacia waypoint {feedback.current_waypoint + 1} de {len(waypoints)}...')

    # 4. Resultado final
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print('¡Ruta completada con éxito!')
    elif result == TaskResult.CANCELED:
        print('Navegación cancelada.')
    elif result == TaskResult.FAILED:
        print('Falló la navegación en la ruta.')

    rclpy.shutdown()

if __name__ == '__main__':
    main()
