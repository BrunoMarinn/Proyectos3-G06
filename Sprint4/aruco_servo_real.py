import json
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

# Robot real. Al arrancar: CALIBRAR (el robot en el centro mirando al lado amarillo).
# Despues, para cada ArUco de la mesa:
#   1. GIRAR hasta apuntar al ArUco (y parar a comprobar que apunta bien)
#   2. AVANZAR recto
#   3. PARAR cuando la camara ve el ArUco del robot encima del ArUco de la mesa

ROBOT_ID = 54
RUTA = ['22', '20', '21', '23', 'centro']
CENTRO = (1.5, 1.0)              # centro del tablero (m)
CMD_VEL = '/robot6/cmd_vel'

YAW_INICIAL = math.pi  # al arrancar el robot SIEMPRE mira al lado amarillo (azul = 0)
N_CALIB = 10           # medidas que se promedian para calibrar
FACTOR_GIRO = 1       # comprobado: con angular.z > 0 el yaw sube

W_MAX = 0.4       # rad/s: girar cuando falta mucho
W_MIN = 0.2       # rad/s: girar cuando casi apunta (por debajo el JetBot no gira)
ESPERA = 0.5      # s: al apuntar, parar y comprobar con una imagen nueva
V = 0.08          # m/s al avanzar
ALINEADO = 0.08   # rad: ya apunta al ArUco
DESVIADO = 0.25   # rad: avanzando, si se tuerce mas que esto para y vuelve a apuntar
K_RUMBO = 0.8     # correccion suave del rumbo mientras avanza
UMBRAL = 0.05     # m: llegada al centro (no tiene ArUco en la mesa)


def normalizar(a):
    return math.atan2(math.sin(a), math.cos(a))


def centro_px(esquinas):
    return (sum(p[0] for p in esquinas) / 4, sum(p[1] for p in esquinas) / 4)


class ArucoServoReal(Node):
    def __init__(self):
        super().__init__('aruco_servo_real')
        self.pub = self.create_publisher(Twist, CMD_VEL, 10)
        self.objetivos = None    # posicion (x, y) en metros de cada ArUco de la mesa
        self.mesa_px = {}        # centro y lado en pixeles de cada ArUco de la mesa
        self.paso = 0
        self.estado = 'girar'    # 'girar', 'comprobar' o 'avanzar'
        self.pausa_hasta = 0.0
        self.cmd = Twist()
        self.t_robot = 0.0
        self.terminado = False
        self.offset = None       # frente del robot respecto al ArUco, se calcula al arrancar
        self.calib = []          # yaw medidos durante la calibracion

        # cola de 1: usar siempre la ultima imagen de la camara
        self.create_subscription(String, '/overhead_camera/estado', self.cb_estado, 1)
        self.create_timer(0.05, self.publicar)

    def cb_estado(self, msg):
        datos = json.loads(msg.data)
        if self.objetivos is None:
            self.objetivos = {k: tuple(v) for k, v in datos['tablero'].items()}
            self.objetivos['centro'] = CENTRO

        robot = None
        for d in datos['detecciones']:
            c = d['esquinas']
            if str(d['id']) in self.objetivos:
                # se guarda la ultima vez que se vio: cuando el robot lo tape, seguimos sabiendo donde esta
                lado = math.dist(c[0], c[1])
                self.mesa_px[str(d['id'])] = (centro_px(c), lado)
            if d['id'] == ROBOT_ID:
                robot = d
        if robot is not None:
            self.t_robot = time.time()
            self.control(robot)

    def publicar(self):
        if time.time() - self.t_robot > 0.5:  # si no se ve el robot, parar
            self.cmd = Twist()
        self.pub.publish(self.cmd)

    def encima(self, nombre, robot):
        if nombre not in self.mesa_px:  # el centro no tiene ArUco: se mira en metros
            ox, oy = self.objetivos[nombre]
            return math.hypot(ox - robot['x'], oy - robot['y']) < UMBRAL
        (mx, my), lado = self.mesa_px[nombre]
        rx, ry = centro_px(robot['esquinas'])
        return math.hypot(mx - rx, my - ry) < lado / 2  # centro del robot dentro del ArUco

    def calibrar(self, yaw):
        self.calib.append(yaw)
        if len(self.calib) < N_CALIB:
            return
        # media de angulos con sin/cos (la media normal falla cerca de +-pi)
        s = sum(math.sin(a) for a in self.calib)
        c = sum(math.cos(a) for a in self.calib)
        self.offset = normalizar(YAW_INICIAL - math.atan2(s, c))
        print(f'Calibrado: offset = {self.offset:+.2f} rad. Empiezo la ruta')

    def control(self, robot):
        if self.terminado:
            return
        if self.offset is None:  # 0. Calibrar, quieto
            self.calibrar(robot['yaw'])
            return
        nombre = RUTA[self.paso]
        ox, oy = self.objetivos[nombre]
        rx, ry, ryaw = robot['x'], robot['y'], robot['yaw']
        err = normalizar(math.atan2(oy - ry, ox - rx) - (ryaw + self.offset))
        self.cmd = Twist()  # por defecto, parado

        # 3. Parar: el ArUco del robot esta encima del ArUco de la mesa
        if self.encima(nombre, robot):
            print(f'{nombre} alcanzado')
            self.paso += 1
            self.estado = 'girar'
            if self.paso == len(RUTA):
                print('Ruta completada')
                self.terminado = True
            return

        # 1. Girar hasta apuntar: mas despacio cuanto menos falta
        if self.estado == 'girar':
            if abs(err) < ALINEADO:
                self.estado = 'comprobar'
                self.pausa_hasta = time.time() + ESPERA
                return
            w = max(W_MIN, min(W_MAX, abs(err)))
            self.cmd.angular.z = FACTOR_GIRO * math.copysign(w, err)

        # 1b. Parado: comprobar con una imagen nueva que sigue apuntando
        elif self.estado == 'comprobar':
            if time.time() < self.pausa_hasta:
                return
            if abs(err) < ALINEADO:
                self.estado = 'avanzar'
                print(f'-> {nombre}: apuntando ({err:+.2f} rad), avanzo')
            else:
                self.estado = 'girar'
                print(f'-> {nombre}: me he pasado girando ({err:+.2f} rad), corrijo')
            return

        # 2. Avanzar recto (si se ha pasado o desviado mucho, vuelve a girar)
        else:
            dist = math.hypot(ox - rx, oy - ry)
            if abs(err) > math.pi / 2 or (abs(err) > DESVIADO and dist > 0.15):
                self.estado = 'girar'
                print(f'-> {nombre}: torcido ({err:+.2f} rad), vuelvo a apuntar')
                return
            self.cmd.linear.x = V
            self.cmd.angular.z = FACTOR_GIRO * K_RUMBO * err  # pequena correccion para ir derecho al ArUco

        print(f'-> {nombre} [{self.estado}] rumbo {err:+.2f} rad')


rclpy.init()
nodo = ArucoServoReal()
try:
    while rclpy.ok() and not nodo.terminado:
        rclpy.spin_once(nodo)
except KeyboardInterrupt:
    pass
nodo.pub.publish(Twist())
rclpy.shutdown()
