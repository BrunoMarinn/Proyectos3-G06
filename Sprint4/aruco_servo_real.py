import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from geometry_msgs.msg import Twist

# Robot real: lleva el robot del centro a los ArUco 22, 20, 21, 23 y vuelve al centro,
# usando la camara cenital del laboratorio (/overhead_camera/estado, JSON en metros).
#
# Para cada objetivo:
#   1. GIRAR en el sitio hasta apuntar al objetivo
#   2. AVANZAR recto hasta llegar (si se desvia mucho, vuelve a girar)
#   3. PARAR y pasar al siguiente objetivo

ROBOT_ID = 54
RUTA = ['22', '20', '21', '23', 'centro']
CENTRO = (1.5, 1.0)              # centro del tablero (m)
CMD_VEL = '/robot6/cmd_vel'      # namespace de nuestro grupo

OFFSET_FRENTE = 0.04  # rad: medido mirando al amarillo (yaw 3.10 -> pi - 3.10)
FACTOR_GIRO = 1       # comprobado: con angular.z > 0 el yaw sube

W_RAPIDO = 0.5    # rad/s: girar cuando falta mucho
W_LENTO = 0.25    # rad/s: girar cuando ya casi apunta (para no pasarse)
V_RAPIDO = 0.12   # m/s: avanzar cuando esta lejos
V_LENTO = 0.05    # m/s: avanzar cuando esta cerca (para no pasarse)
CERCA = 0.20      # m: a partir de aqui va lento
ALINEADO = 0.10   # rad: ya apunta al objetivo
DESVIADO = 0.35   # rad: avanzando, si se desvia mas que esto vuelve a girar
UMBRAL = 0.05     # m: objetivo alcanzado


def normalizar(a):
    return math.atan2(math.sin(a), math.cos(a))  # a [-pi, pi]


class ArucoServoReal(Node):
    def __init__(self):
        super().__init__('aruco_servo_real')
        self.pub = self.create_publisher(Twist, CMD_VEL, 10)
        self.objetivos = None    # posiciones (x, y) de los ArUco del tablero
        self.paso = 0            # indice dentro de RUTA
        self.estado = 'girar'    # 'girar' o 'avanzar'
        self.cmd = Twist()       # orden actual
        self.t_robot = 0.0       # cuando se vio el robot por ultima vez
        self.dt = 0.0            # tiempo entre las dos ultimas detecciones
        self.terminado = False
        self.t0 = time.time()
        self.log = open('error_m.csv', 'w')
        self.log.write('t,objetivo,error_m\n')

        # Cola de 1 mensaje: leer siempre la deteccion mas reciente, nunca una antigua
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(String, '/overhead_camera/estado', self.cb_estado, qos)
        self.create_timer(0.05, self.publicar)  # envia la orden 20 veces por segundo

    def cb_estado(self, msg):
        datos = json.loads(msg.data)
        if self.objetivos is None:
            self.objetivos = {k: tuple(v) for k, v in datos['tablero'].items()}
            self.objetivos['centro'] = CENTRO
        for d in datos['detecciones']:
            if d['id'] == ROBOT_ID:
                ahora = time.time()
                self.dt = ahora - self.t_robot  # tiempo desde la deteccion anterior
                self.t_robot = ahora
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
        self.cmd = Twist()  # por defecto, parado

        # 3. Llegada
        if dist < UMBRAL:
            print(f'{nombre} alcanzado (error {dist * 100:.1f} cm)')
            self.paso += 1
            self.estado = 'girar'
            if self.paso == len(RUTA):
                print('Ruta completada')
                self.terminado = True
            return

        # 1. Girar hasta apuntar
        if self.estado == 'girar':
            if abs(err) < ALINEADO:
                self.estado = 'avanzar'
                print(f'-> {nombre}: apuntando, avanzo')
                return
            w = W_RAPIDO if abs(err) > 0.5 else W_LENTO
            self.cmd.angular.z = FACTOR_GIRO * math.copysign(w, err)

        # 2. Avanzar recto
        else:
            # desviado (o se ha pasado del objetivo): parar y volver a girar
            if abs(err) > DESVIADO and dist > 0.10 or abs(err) > math.pi / 2:
                self.estado = 'girar'
                print(f'-> {nombre}: desviado, vuelvo a girar')
                return
            self.cmd.linear.x = V_RAPIDO if dist > CERCA else V_LENTO

        print(f'-> {nombre} [{self.estado}]: faltan {dist * 100:.0f} cm, rumbo {err:+.2f} rad '
              f'(camara cada {self.dt:.2f} s)')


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
