import json
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

# Robot real, todo en la IMAGEN de la camara (pixeles). Arranca en el centro mirando al amarillo.
#   0. CALIBRAR: quieto, calcula hacia donde apunta el frente del robot en la imagen
#   Para cada ArUco de la mesa:
#   1. GIRAR hasta que la linea del frente del robot apunte al ArUco de la mesa
#   2. AVANZAR hasta que el ArUco del robot TAPE al de la mesa (la camara deja de verlo)
#   Al final vuelve al centro: el punto de la imagen donde estaba el robot al arrancar.

ROBOT_ID = 54
RUTA = [22, 20, 21, 23, 'centro']
CMD_VEL = '/robot6/cmd_vel'
FACTOR_GIRO = 1        # comprobado: con angular.z > 0 el yaw del tablero sube

N_CALIB = 10           # medidas para calibrar
N_TAPADO = 2           # detecciones seguidas sin ver el ArUco de la mesa = tapado

W_MIN = 0.3       # rad/s: giro minimo (con menos el JetBot casi no gira)
W_MAX = 0.5       # rad/s
V = 0.08          # m/s
K_RUMBO = 0.8     # correccion suave del rumbo al avanzar
ALINEADO = 0.08   # rad: ya apunta
DESVIADO = 0.30   # rad: avanzando, si se tuerce mas vuelve a girar


def normalizar(a):
    return math.atan2(math.sin(a), math.cos(a))


def centro(esq):
    return (sum(p[0] for p in esq) / 4, sum(p[1] for p in esq) / 4)


def angulo(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])  # angulo en la imagen de a hacia b


class ArucoServoReal(Node):
    def __init__(self):
        super().__init__('aruco_servo_real')
        self.pub = self.create_publisher(Twist, CMD_VEL, 10)
        self.mesa = {}           # id -> centro en pixeles (ultima vez que se vio)
        self.centro_px = None    # donde estaba el robot al arrancar
        self.paso = 0
        self.estado = 'girar'
        self.offset = None       # frente del robot respecto al ArUco, en la imagen
        self.espejo = None       # +1 o -1: si la imagen esta "dada la vuelta" respecto al tablero
        self.calib = []
        self.sin_ver = 0         # detecciones seguidas sin ver el ArUco objetivo
        self.cmd = Twist()
        self.t_robot = 0.0
        self.terminado = False
        self.create_subscription(String, '/overhead_camera/estado', self.cb_estado, 1)
        self.create_timer(0.05, self.publicar)

    def cb_estado(self, msg):
        datos = json.loads(msg.data)
        dets = {d['id']: d for d in datos['detecciones']}
        for i in (20, 21, 22, 23):
            if i in dets:
                self.mesa[i] = centro(dets[i]['esquinas'])
        if ROBOT_ID not in dets:
            return
        self.t_robot = time.time()
        esq = dets[ROBOT_ID]['esquinas']
        self.control(centro(esq), angulo(esq[0], esq[1]), dets)

    def publicar(self):
        if time.time() - self.t_robot > 0.5:  # si no se ve el robot, parar
            self.cmd = Twist()
        self.pub.publish(self.cmd)

    def calibrar(self, robot, ang):
        if not all(i in self.mesa for i in (20, 21, 22)):
            print('Esperando a ver los ArUco 20, 21 y 22 de la mesa...')
            return
        if self.centro_px is None:
            self.centro_px = robot
        self.calib.append(ang)
        if len(self.calib) < N_CALIB:
            return
        # El lado amarillo, en la imagen, es la direccion del ArUco 21 al 20
        amarillo = angulo(self.mesa[21], self.mesa[20])
        s = sum(math.sin(a) for a in self.calib)
        c = sum(math.cos(a) for a in self.calib)
        self.offset = normalizar(amarillo - math.atan2(s, c))
        # Imagen dada la vuelta? Comparar el orden de 20, 21, 22 en el tablero y en la imagen
        a, b, d = self.mesa[20], self.mesa[21], self.mesa[22]
        giro_img = (b[0] - a[0]) * (d[1] - a[1]) - (b[1] - a[1]) * (d[0] - a[0])
        giro_tab = (2.4 - 0.6) * (0.6 - 1.4) - 0.0  # 20=(0.6,1.4) 21=(2.4,1.4) 22=(0.6,0.6)
        self.espejo = 1 if giro_img * giro_tab > 0 else -1
        print(f'Calibrado: offset = {self.offset:+.2f} rad, espejo = {self.espejo}')

    def control(self, robot, ang, dets):
        if self.terminado:
            return
        self.cmd = Twist()  # por defecto, parado
        if self.offset is None:
            self.calibrar(robot, ang)
            return

        nombre = RUTA[self.paso]
        objetivo = self.centro_px if nombre == 'centro' else self.mesa[nombre]
        dist = math.hypot(objetivo[0] - robot[0], objetivo[1] - robot[1])  # pixeles
        err = normalizar(angulo(robot, objetivo) - (ang + self.offset))
        lado = math.dist(*[(p[0], p[1]) for p in dets[ROBOT_ID]['esquinas'][:2]])  # lado del ArUco del robot (px)

        # 3. Llegada: el ArUco del robot tapa al de la mesa
        if nombre == 'centro':
            llegado = dist < lado / 2
        else:
            self.sin_ver = 0 if nombre in dets else self.sin_ver + 1
            llegado = self.sin_ver >= N_TAPADO and dist < 2 * lado
        if llegado:
            print(f'{nombre} alcanzado')
            self.paso += 1
            self.estado = 'girar'
            self.sin_ver = 0
            if self.paso == len(RUTA):
                print('Ruta completada')
                self.terminado = True
            return

        # 1. Girar hasta que la linea del robot apunte al ArUco
        if self.estado == 'girar':
            if abs(err) < ALINEADO:
                self.estado = 'avanzar'
                print(f'-> {nombre}: apuntando, avanzo')
                return
            w = max(W_MIN, min(W_MAX, abs(err)))
            self.cmd.angular.z = FACTOR_GIRO * self.espejo * math.copysign(w, err)

        # 2. Avanzar
        else:
            if abs(err) > math.pi / 2 or (abs(err) > DESVIADO and dist > 2 * lado):
                self.estado = 'girar'
                print(f'-> {nombre}: torcido, vuelvo a girar')
                return
            self.cmd.linear.x = V
            self.cmd.angular.z = FACTOR_GIRO * self.espejo * K_RUMBO * err

        print(f'-> {nombre} [{self.estado}] faltan {dist:.0f} px, rumbo {err:+.2f} rad')


rclpy.init()
nodo = ArucoServoReal()
try:
    while rclpy.ok() and not nodo.terminado:
        rclpy.spin_once(nodo)
except KeyboardInterrupt:
    pass
nodo.pub.publish(Twist())
rclpy.shutdown()
