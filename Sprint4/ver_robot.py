import json
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# Muestra la posicion de nuestro robot segun la camara del laboratorio
# (para las fases 1 y 2 con el robot real)

ROBOT_ID = 56


class VerRobot(Node):
    def __init__(self):
        super().__init__('ver_robot')
        self.create_subscription(String, '/overhead_camera/estado', self.cb, 10)

    def cb(self, msg):
        for d in json.loads(msg.data)['detecciones']:
            if d['id'] == ROBOT_ID:
                print(f"x={d['x']:.3f} m  y={d['y']:.3f} m  "
                      f"yaw={d['yaw']:+.2f} rad ({math.degrees(d['yaw']):+.0f} grados)")
                return
        print(f'No se ve el ArUco {ROBOT_ID}')


rclpy.init()
rclpy.spin(VerRobot())
