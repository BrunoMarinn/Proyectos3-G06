import json
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

# Robot real. Arranca en el centro mirando al lado amarillo.
#   0. CALIBRAR: quieto, calcula como esta girado el ArUco sobre el robot
#   Para cada ArUco de la mesa:
#   1. GIRAR hasta apuntar al ArUco
#   2. AVANZAR hacia el ArUco
#   3. PARAR cuando la camara ve el ArUco del robot encima del de la mesa

ROBOT_ID = 54
RUTA = ['22', '20', '21', '23', 'centro']
CENTRO = (1.5, 1.0)              # centro del tablero (m), no tiene ArUco
CMD_VEL = '/robot6/cmd_vel'
FACTOR_GIRO = 1                  # comprobado: con angular.z > 0 el yaw sube

YAW_INICIAL = math.pi  # al arrancar mira al amarillo (azul = 0)
N_CALIB = 10           # medidas para calibrar

W_MIN = 0.3       # rad/s: giro minimo (con menos el JetBot casi no gira)
W_MAX = 0.5       # rad/s
V = 0.08          # m/s
K_RUMBO = 0.8     # correccion suave del rumbo al avanzar
ALINEADO = 0.08   # rad: ya apunta
DESVIADO = 0.30   # rad: avanzando, si se tuerce mas vuelve a girar
UMBRAL = 0.05     # m: llegada al centro


def normalizar(a):
    return math.atan2(math.sin(a), math.cos(a))


def centro_px(esq):
    return (sum(p[0] for p in esq) / 4, sum(p[1] for p in esq) / 4)


class ArucoServoReal(Node):
    def __init__(self):
        super().__init__('aruco_servo_real')
        self.pub = self.create_publisher(Twist, CMD_VEL, 10)
        self.mesa = {'centro': (CENTRO, None, 0)}  # nombre -> ((x, y) m, centro px, lado px)
        self.paso = 0
        self.estado = 'girar'
        self.offset = None
        self.calib = []
        self.cmd = Twist()
        self.t_robot = 0.0
        self.terminado = False
        self.create_subscription(String, '/overhead_camera/estado', self.cb_estado, 1)
        self.create_timer(0.05, self.publicar)

    def cb_estado(self, msg):
        datos = json.loads(msg.data)
        robot = None
        for d in datos['detecciones']:
            if d['id'] == ROBOT_ID:
                robot = d
            elif str(d['id']) in RUTA:
                # ArUco de la mesa tal y como lo ve la camara.
                # Se guarda: cuando el robot lo tape, seguimos sabiendo donde esta.
                esq = d['esquinas']
                self.mesa[str(d['id'])] = ((d['x'], d['y']), centro_px(esq),
                                           math.dist(esq[0], esq[1]))
        # si un ArUco de la mesa aun no se ha visto, usar la posicion del tablero
        for k, v in datos['tablero'].items():
            if k not in self.mesa:
                self.mesa[k] = (tuple(v), None, 0)
        if robot is not None:
            self.t_robot = time.time()
            self.control(robot)

    def publicar(self):
        if time.time() - self.t_robot > 0.5:  # si no se ve el robot, parar
            self.cmd = Twist()
        self.pub.publish(self.cmd)

    def control(self, robot):
        if self.terminado:
            return
        self.cmd = Twist()  # por defecto, parado

        # 0. Calibrar
        if self.offset is None:
            self.calib.append(robot['yaw'])
            if len(self.calib) == N_CALIB:
                s = sum(math.sin(a) for a in self.calib)
                c = sum(math.cos(a) for a in self.calib)
                self.offset = normalizar(YAW_INICIAL - math.atan2(s, c))
                print(f'Calibrado: offset = {self.offset:+.2f} rad')
            return

        nombre = RUTA[self.paso]
        (ox, oy), obj_px, lado = self.mesa[nombre]
        rx, ry = robot['x'], robot['y']
        dist = math.hypot(ox - rx, oy - ry)
        err = normalizar(math.atan2(oy - ry, ox - rx) - (robot['yaw'] + self.offset))

        # 3. Parar si el ArUco del robot esta encima del de la mesa
        if obj_px is not None:
            rpx = centro_px(robot['esquinas'])
            llegado = math.dist(rpx, obj_px) < lado / 2
        else:
            llegado = dist < UMBRAL
        if llegado:
            print(f'{nombre} alcanzado')
            self.paso += 1
            self.estado = 'girar'
            if self.paso == len(RUTA):
                print('Ruta completada')
                self.terminado = True
            return

        # 1. Girar
        if self.estado == 'girar':
            if abs(err) < ALINEADO:
                self.estado = 'avanzar'
                print(f'-> {nombre}: apuntando, avanzo')
                return
            w = max(W_MIN, min(W_MAX, abs(err)))
            self.cmd.angular.z = FACTOR_GIRO * math.copysign(w, err)

        # 2. Avanzar
        else:
            if abs(err) > math.pi / 2 or (abs(err) > DESVIADO and dist > 0.15):
                self.estado = 'girar'
                print(f'-> {nombre}: torcido, vuelvo a girar')
                return
            self.cmd.linear.x = V
            self.cmd.angular.z = FACTOR_GIRO * K_RUMBO * err

        print(f'-> {nombre} [{self.estado}] faltan {dist * 100:.0f} cm, rumbo {err:+.2f} rad')


rclpy.init()
nodo = ArucoServoReal()
try:
    while rclpy.ok() and not nodo.terminado:
        rclpy.spin_once(nodo)
except KeyboardInterrupt:
    pass
nodo.pub.publish(Twist())
rclpy.shutdown()
