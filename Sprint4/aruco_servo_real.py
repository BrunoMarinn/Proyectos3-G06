import json
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

# Robot real: lleva el robot del centro a los ArUco 22, 20, 21, 23 y vuelve al centro,
# usando la camara cenital del laboratorio (/overhead_camera/estado, JSON en metros).
#
# Control continuo: con cada deteccion de la camara se recalcula a la vez la
# velocidad de avance y la de giro. Frena al acercarse al objetivo.

ROBOT_ID = 54
RUTA = ['22', '20', '21', '23', 'centro']
CENTRO = (1.5, 1.0)              # centro del tablero (m)
CMD_VEL = '/robot6/cmd_vel'      # namespace de nuestro grupo

OFFSET_FRENTE = 0.04  # rad: medido mirando al amarillo (yaw 3.10 -> pi - 3.10)
FACTOR_GIRO = 1       # comprobado: con angular.z > 0 el yaw sube

V_MAX = 0.12      # m/s
FRENAR = 0.25     # m: a menos de esta distancia empieza a frenar
K_W = 1.2         # ganancia de giro (rad/s por rad de error)
W_MAX = 0.8       # rad/s
W_MIN = 0.25      # rad/s: girando parado, por debajo el JetBot no se mueve
GIRO_PURO = 0.6   # rad: con mas error que esto gira sin avanzar
UMBRAL = 0.05     # m: objetivo alcanzado


def normalizar(a):
    return math.atan2(math.sin(a), math.cos(a))  # a [-pi, pi]


class ArucoServoReal(Node):
    def __init__(self):
        super().__init__('aruco_servo_real')
        self.pub = self.create_publisher(Twist, CMD_VEL, 10)
        self.objetivos = None    # posiciones (x, y) de los ArUco del tablero
        self.paso = 0            # indice dentro de RUTA
        self.cmd = Twist()       # ultima orden calculada
        self.t_robot = 0.0       # cuando se vio el robot por ultima vez
        self.terminado = False
        self.t0 = time.time()
        self.log = open('error_m.csv', 'w')
        self.log.write('t,objetivo,error_m\n')

        self.create_subscription(String, '/overhead_camera/estado', self.cb_estado, 10)
        self.create_timer(0.05, self.publicar)  # envia la orden 20 veces por segundo

    def cb_estado(self, msg):
        datos = json.loads(msg.data)
        if self.objetivos is None:
            self.objetivos = {k: tuple(v) for k, v in datos['tablero'].items()}
            self.objetivos['centro'] = CENTRO
        for d in datos['detecciones']:
            if d['id'] == ROBOT_ID:
                self.t_robot = time.time()
                self.control(d['x'], d['y'], d['yaw'])

    def publicar(self):
        if time.time() - self.t_robot > 0.5:  # si no se ve el robot, parar
            self.cmd = Twist()
        self.pub.publish(self.cmd)

    def control(self, rx, ry, ryaw):
        if self.terminado:
            return
        nombre = RUTA[self.paso]
        ox, oy = self.objetivos[nombre]
        dist = math.hypot(ox - rx, oy - ry)
        err = normalizar(math.atan2(oy - ry, ox - rx) - (ryaw + OFFSET_FRENTE))
        self.log.write(f'{time.time() - self.t0:.2f},{nombre},{dist:.3f}\n')

        if dist < UMBRAL:
            self.cmd = Twist()
            print(f'{nombre} alcanzado (error {dist * 100:.1f} cm)')
            self.paso += 1
            if self.paso == len(RUTA):
                print('Ruta completada')
                self.terminado = True
            return

        # Giro proporcional al error de rumbo
        w = max(-W_MAX, min(W_MAX, K_W * err))

        # Avance: frena cerca del objetivo y cuando no esta encarado
        if abs(err) > GIRO_PURO:
            v = 0.0
            if abs(w) < W_MIN:
                w = math.copysign(W_MIN, err)
        else:
            v = V_MAX * min(1.0, dist / FRENAR) * math.cos(err)

        self.cmd = Twist()
        self.cmd.linear.x = v
        self.cmd.angular.z = FACTOR_GIRO * w
        print(f'-> {nombre}: faltan {dist * 100:.0f} cm, rumbo {err:+.2f} rad, '
              f'v={v:.2f} w={w:+.2f}')


rclpy.init()
nodo = ArucoServoReal()
try:
    while rclpy.ok() and not nodo.terminado:
        rclpy.spin_once(nodo)
except KeyboardInterrupt:
    pass
nodo.pub.publish(Twist())
nodo.log.close()
rclpy.shutdown()
