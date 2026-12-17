import math
import sys
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

# PBI 4.1: detecta los ArUco (DICT_4X4_100) de la camara cenital y publica cada uno en
# /overhead_camera/aruco_<ID> como Float32MultiArray [id, x_px, y_px, angulo_rad].
# Si un ArUco deja de verse, su topic desaparece.
#
# Uso:  python3 aruco_camara.py            camara de la simulacion (/overhead_camera/image_raw)
#       python3 aruco_camara.py --usb      camara cenital real conectada por USB
#       python3 aruco_camara.py --usb 2    camara USB numero 2 (si la 0 es la del portatil)

IDS_VALIDOS = [20, 21, 22, 23, 51, 52, 53, 54, 55, 56, 57, 58, 59]
ROBOT_ID = 56            # ArUco de nuestro robot en simulacion (G06)
OFFSET_FRENTE = math.pi  # en simulacion el frente es contrario al eje x del marcador
PERDIDO = 1.0            # s sin ver un ArUco -> su topic desaparece

# Diccionario DICT_4X4_100 (vale para OpenCV viejo y nuevo)
dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
try:
    detector = cv2.aruco.ArucoDetector(dic, cv2.aruco.DetectorParameters())
    detectar = detector.detectMarkers
except AttributeError:
    params = cv2.aruco.DetectorParameters_create()
    detectar = lambda img: cv2.aruco.detectMarkers(img, dic, parameters=params)


class ArucoCamara(Node):
    def __init__(self, usb):
        super().__init__('aruco_camara')
        self.pubs = {}    # un publisher por cada id
        self.visto = {}   # cuando se vio cada id por ultima vez
        self.pub_debug = self.create_publisher(Image, '/overhead_camera/debug', 10)

        if usb is None:
            self.create_subscription(Image, '/overhead_camera/image_raw', self.imagen_ros, 10)
            print('Leyendo la camara de la simulacion')
        else:
            self.cap = cv2.VideoCapture(usb)
            if not self.cap.isOpened():
                raise RuntimeError(f'No se puede abrir la camara USB {usb}')
            self.create_timer(1 / 30, self.imagen_usb)
            print(f'Leyendo la camara USB {usb}')

    def imagen_ros(self, msg):
        # Mensaje ROS -> imagen OpenCV (sin cv_bridge)
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        img = img[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        else:
            img = img.copy()
        self.procesar(img)

    def imagen_usb(self):
        ok, img = self.cap.read()
        if ok:
            self.procesar(img)

    def procesar(self, img):
        esquinas, ids, _ = detectar(img)
        ahora = time.time()

        if ids is not None:
            for c, i in zip(esquinas, ids.flatten()):
                i = int(i)
                if i not in IDS_VALIDOS:
                    continue
                c = c[0]  # 4 esquinas, empezando arriba-izquierda, sentido horario
                x = float(c[:, 0].mean())  # centro en pixeles
                y = float(c[:, 1].mean())
                ang = math.atan2(c[1][1] - c[0][1], c[1][0] - c[0][0])  # eje x del marcador

                if i not in self.pubs:
                    self.pubs[i] = self.create_publisher(
                        Float32MultiArray, f'/overhead_camera/aruco_{i}', 10)
                    print(f'ArUco {i} detectado')
                self.visto[i] = ahora
                m = Float32MultiArray()
                m.data = [float(i), x, y, float(ang)]
                self.pubs[i].publish(m)

                # Punto en el centro de cada marcador
                cv2.circle(img, (int(x), int(y)), 6, (0, 0, 255), -1)
                # Flecha hacia el frente del robot
                if i == ROBOT_ID:
                    f = ang + OFFSET_FRENTE
                    punta = (int(x + 80 * math.cos(f)), int(y + 80 * math.sin(f)))
                    cv2.arrowedLine(img, (int(x), int(y)), punta, (255, 0, 0), 4, tipLength=0.3)

            cv2.aruco.drawDetectedMarkers(img, esquinas, ids)

        # Los ArUco que ya no se ven: su topic desaparece
        for i in [i for i in self.pubs if ahora - self.visto[i] > PERDIDO]:
            self.destroy_publisher(self.pubs.pop(i))
            print(f'ArUco {i} perdido')

        # Publicar la imagen de depuracion
        d = Image()
        d.header.stamp = self.get_clock().now().to_msg()
        d.header.frame_id = 'overhead_camera'
        d.height, d.width = img.shape[:2]
        d.encoding = 'bgr8'
        d.step = d.width * 3
        d.data = img.tobytes()
        self.pub_debug.publish(d)

        cv2.imshow('camara cenital', cv2.resize(img, None, fx=0.6, fy=0.6))
        cv2.waitKey(1)


usb = None
if '--usb' in sys.argv:
    k = sys.argv.index('--usb')
    usb = int(sys.argv[k + 1]) if k + 1 < len(sys.argv) and sys.argv[k + 1].isdigit() else 0

rclpy.init()
nodo = ArucoCamara(usb)
try:
    rclpy.spin(nodo)
except KeyboardInterrupt:
    pass
cv2.destroyAllWindows()
rclpy.shutdown()
