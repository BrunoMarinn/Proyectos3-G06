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
# Idea: moverse a trozos. Girar o avanzar un rato calculado, parar, esperar a una
# deteccion nueva de la camara y volver a decidir. Asi el retraso de la camara no
# hace que el robot se pase.

ROBOT_ID = 54
RUTA = ['22', '20', '21', '23', 'centro']
CENTRO = (1.5, 1.0)              # centro del tablero (m)
CMD_VEL = '/robot6/cmd_vel'      # namespace de nuestro grupo

OFFSET_FRENTE = 0.04  # rad: medido mirando al amarillo (yaw 3.10 -> pi - 3.10)
FACTOR_GIRO = 1      # comprobado: con angular.z > 0 el yaw sube

V = 0.1              # m/s al avanzar
W = 0.5              # rad/s al girar
FRACCION = 0.8       # avanzar solo el 80% de lo que falta (para no pasarse)
PULSO_MAX = 1.5      # s: como mucho avanza 15 cm seguidos sin mirar
UMBRAL = 0.06        # m: objetivo alcanzado
ALINEADO = 0.15      # rad: encarado si el error de rumbo es menor
ESPERA = 0.8         # s: tras parar, esperar una deteccion nueva


def normalizar(a):
    return math.atan2(math.sin(a), math.cos(a))  # a [-pi, pi]


class ArucoServoReal(Node):
    def __init__(self):
        super().__init__('aruco_servo_real')
        self.pub = self.create_publisher(Twist, CMD_VEL, 10)
        self.objetivos = None    # posiciones (x, y) de los ArUco del tablero
        self.robot = None        # (x, y, yaw) del robot
        self.t_robot = 0.0       # cuando llego la ultima deteccion del robot
        self.paso = 0            # indice dentro de RUTA
        self.cmd = Twist()       # movimiento actual
        self.hasta = 0.0         # hasta cuando dura el movimiento actual
        self.decidir_desde = 0.0 # no decidir con detecciones anteriores a esto
        self.terminado = False
        self.t0 = time.time()
        self.log = open('error_m.csv', 'w')
        self.log.write('t,objetivo,error_m\n')

        self.create_subscription(String, '/overhead_camera/estado', self.cb_estado, 10)
        self.create_timer(0.05, self.bucle)

    def cb_estado(self, msg):
        datos = json.loads(msg.data)
        if self.objetivos is None:
            self.objetivos = {k: tuple(v) for k, v in datos['tablero'].items()}
            self.objetivos['centro'] = CENTRO
        for d in datos['detecciones']:
            if d['id'] == ROBOT_ID:
                self.robot = (d['x'], d['y'], d['yaw'])
                self.t_robot = time.time()

    def mover(self, v, w, duracion):
        self.cmd = Twist()
        self.cmd.linear.x = v
        self.cmd.angular.z = w
        self.hasta = time.time() + duracion

    def bucle(self):
        ahora = time.time()

        # 1. Si se esta moviendo: seguir hasta que acabe el tiempo, luego parar
        if self.hasta > 0:
            if ahora < self.hasta and ahora - self.t_robot < 1.0:
                self.pub.publish(self.cmd)
                return
            self.pub.publish(Twist())
            self.hasta = 0.0
            self.decidir_desde = ahora + ESPERA
            return

        # 2. Parado: esperar a tener una deteccion nueva
        if self.objetivos is None or self.robot is None:
            return
        if self.t_robot < self.decidir_desde:
            return
        if ahora - self.t_robot > 1.0:
            print(f'No veo el ArUco {ROBOT_ID}')
            return

        # 3. Decidir el siguiente movimiento
        nombre = RUTA[self.paso]
        ox, oy = self.objetivos[nombre]
        rx, ry, ryaw = self.robot
        dist = math.hypot(ox - rx, oy - ry)
        err = normalizar(math.atan2(oy - ry, ox - rx) - (ryaw + OFFSET_FRENTE))
        self.log.write(f'{ahora - self.t0:.2f},{nombre},{dist:.3f}\n')

        if dist < UMBRAL:
            print(f'{nombre} alcanzado (error {dist * 100:.1f} cm)')
            self.paso += 1
            if self.paso == len(RUTA):
                print('Ruta completada')
                self.terminado = True
            return

        if abs(err) > ALINEADO:
            giro = W if err > 0 else -W
            self.mover(0.0, FACTOR_GIRO * giro, abs(err) / W)
            print(f'-> {nombre}: giro {err:+.2f} rad')
        else:
            self.mover(V, 0.0, min(FRACCION * dist / V, PULSO_MAX))
            print(f'-> {nombre}: avanzo, faltan {dist * 100:.0f} cm')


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
