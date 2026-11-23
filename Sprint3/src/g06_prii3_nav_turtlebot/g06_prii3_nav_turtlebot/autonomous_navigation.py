#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from cv_bridge import CvBridge
import cv2

class ArucoReader(Node):
    def __init__(self):
        super().__init__('aruco_reader_nav')
        self.bridge = CvBridge()
        self.detected_id = None
        self.last_id = None
        self.streak = 0
        self.escuchando = False

        qos_cam = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.sub = self.create_subscription(Image, '/camera/image_raw', self.img_cb, qos_cam)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        try:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, cv2.aruco.DetectorParameters())
            self.use_new_api = True
        except AttributeError:
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_100)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
            self.use_new_api = False

    def img_cb(self, msg):
        if not self.escuchando or self.detected_id is not None:
            return

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.use_new_api:
            _, ids, _ = self.detector.detectMarkers(frame)
        else:
            _, ids, _ = cv2.aruco.detectMarkers(frame, self.aruco_dict, parameters=self.aruco_params)

        if ids is not None and len(ids) > 0:
            mid = int(ids.flatten()[0])
            if mid == self.last_id:
                self.streak += 1
            else:
                self.last_id = mid
                self.streak = 1

            if self.streak >= 3:
                self.detected_id = mid
                self.escuchando = False
        else:
            self.last_id = None
            self.streak = 0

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

def ir_a_pose(navigator, x, y, z_orient=0.0, w_orient=1.0):
    for _ in range(3):
        pose = create_pose(navigator, x, y, z_orient, w_orient)
        if navigator.goToPose(pose):
            while not navigator.isTaskComplete():
                rclpy.spin_once(navigator, timeout_sec=0.2)
            res = navigator.getResult()
            if res == TaskResult.SUCCEEDED:
                return res
        navigator.get_logger().warn(f'Reintentando ruta hacia ({x:.2f}, {y:.2f})...')
        navigator.clearAllCostmaps()
        for _ in range(10):
            rclpy.spin_once(navigator, timeout_sec=0.1)
    return navigator.getResult()

def main():
    rclpy.init()
    navigator = BasicNavigator()
    aruco_node = ArucoReader()

    pose_inicio = (-1.00436, 3.65257, -0.01305, 0.99991)
    pose_puerta = (0.75665, 0.40293, 0.0, 1.0)
    destinos = {
        1: (-1.58517, 2.95841),
        2: (0.63662, 7.13460),
        3: (-3.09869, 7.12005),
    }

    navigator.setInitialPose(create_pose(navigator, *pose_inicio))
    navigator.get_logger().info('Esperando a que Nav2 este activo...')
    navigator.waitUntilNav2Active()

    for ciclo in range(1, 4):
        navigator.get_logger().info(f'=== CICLO {ciclo} DE 3: Yendo a la puerta del laboratorio ===')
        navigator.clearAllCostmaps()
        if ir_a_pose(navigator, *pose_puerta) != TaskResult.SUCCEEDED:
            navigator.backup(backup_dist=0.25, backup_speed=0.15)
            while not navigator.isTaskComplete():
                rclpy.spin_once(navigator, timeout_sec=0.1)
            ir_a_pose(navigator, *pose_puerta)

        # Vaciar fotogramas antiguos de la cola antes de empezar a leer
        aruco_node.detected_id = None
        aruco_node.last_id = None
        aruco_node.streak = 0
        aruco_node.escuchando = False
        for _ in range(6):
            rclpy.spin_once(aruco_node, timeout_sec=0.05)

        navigator.get_logger().info('Buscando marcador ArUco en la puerta...')
        aruco_node.escuchando = True

        paso = 0
        while rclpy.ok() and aruco_node.detected_id is None:
            giro = Twist()
            if (paso % 12) < 5:
                giro.angular.z = 0.35
            else:
                giro.angular.z = 0.0
            aruco_node.cmd_pub.publish(giro)
            rclpy.spin_once(aruco_node, timeout_sec=0.1)
            rclpy.spin_once(navigator, timeout_sec=0.01)
            paso += 1

        aruco_node.cmd_pub.publish(Twist())
        marker_id = aruco_node.detected_id
        navigator.get_logger().info(f'ArUco confirmado (3 frames): ID {marker_id}')

        if marker_id in destinos:
            dx, dy = destinos[marker_id]
            navigator.get_logger().info(f'Navegando al destino del ID {marker_id}: ({dx:.2f}, {dy:.2f})')
            ir_a_pose(navigator, dx, dy)
            navigator.get_logger().info(f'Destino {marker_id} alcanzado.')
        else:
            navigator.get_logger().warn(f'ID {marker_id} no asignado (usa ID 1, 2 o 3).')

        if ciclo < 3:
            navigator.get_logger().info('Esperando 3s en destino y volviendo directo a la puerta...')
            for _ in range(30):
                rclpy.spin_once(navigator, timeout_sec=0.1)

    navigator.get_logger().info('Demostracion de los 3 marcadores ArUco completada.')
    aruco_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
