import json
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

# Robot real: lee las detecciones de la camara cenital del laboratorio
# (topic /overhead_camera/estado, JSON con x, y en metros y yaw en rad)

ROBOT_ID = 51
RUTA = ['22', '20', '21', '23', 'centro']  # orden de los ArUco y vuelta al centro
CENTRO = (1.5, 1.0)                        # centro del tablero (m)
CMD_VEL = '/robot6/cmd_vel'                # namespace de nuestro grupo

# Fase 1 automatica: al arrancar, el robot SIEMPRE mira al amarillo (azul = yaw 0)
YAW_INICIAL = math.pi  # yaw real del robot al arrancar
N_CALIB = 10           # detecciones que se promedian para calibrar
FACTOR_GIRO = 1      # Fase 2: PENDIENTE de comprobar con el robot real

# Control
K_W = 1.0          # ganancia de giro en el sitio
K_W_AVANCE = 0.5   # ganancia de giro mientras avanza (mas suave)
K_V = 0.3          # ganancia de avance (m/s por metro)
W_MAX = 0.5        # rad/s
W_MIN = 0.2        # rad/s: por debajo el JetBot no llega a girar
V_MAX = 0.1        # m/s
UMBRAL = 0.07      # m: distancia para dar el objetivo por alcanzado

# Angulos (rad)
ALINEADO = 0.15    # girando: por debajo de esto se considera encarado
ANG_AVANCE = 0.5   # avanzando: por encima de esto para y vuelve a girar
ZONA_MUERTA = 0.1  # avanzando: por debajo de esto no corrige el rumbo

ESPERA = 0.8       # s: tras parar, esperar a que llegue una deteccion actualizada


def normalizar(a):
    return math.atan2(math.sin(a), math.cos(a))  # a [-pi, pi]


def limitar(w, minimo, maximo):
    signo = 1 if w > 0 else -1
    return signo * max(minimo, min(maximo, abs(w)))


class ArucoServoReal(Node):
    def __init__(self):
        super().__init__('aruco_servo_real')
        self.pub = self.create_publisher(Twist, CMD_VEL, 10)
        self.robot = None        # (x, y, yaw) del robot en el tablero
        self.t_robot = 0.0
        self.objetivos = None    # posiciones de los ArUco del tablero
        self.paso = 0
        self.estado = 'girar'    # 'girar' o 'avanzar'
        self.pausa_hasta = 0.0
        self.terminado = False
        self.offset = None       # OFFSET_FRENTE, se calcula al arrancar
        self.calib = []          # yaw medidos para calibrar
        self.t0 = time.time()
        self.log = open('error_m.csv', 'w')
        self.log.write('t,objetivo,error_m\n')

        self.create_subscription(String, '/overhead_camera/estado', self.cb_estado, 10)
        self.create_timer(0.5, self.vigilar)

    def cb_estado(self, msg):
        datos = json.loads(msg.data)
        if self.objetivos is None:
            self.objetivos = {k: tuple(v) for k, v in datos['tablero'].items()}
            self.objetivos['centro'] = CENTRO
        for d in datos['detecciones']:
            if d['id'] == ROBOT_ID:
                self.robot = (d['x'], d['y'], d['yaw'])
                self.t_robot = time.time()
                if self.offset is None:
                    self.calibrar(d['yaw'])
                else:
                    self.control()  # decidir solo cuando llega una deteccion nueva

    def calibrar(self, yaw):
        self.calib.append(yaw)
        if len(self.calib) < N_CALIB:
            return
        # media de angulos con sin/cos (la media normal falla cerca de +-pi)
        s = sum(math.sin(a) for a in self.calib)
        c = sum(math.cos(a) for a in self.calib)
        self.offset = normalizar(YAW_INICIAL - math.atan2(s, c))
        print(f'Calibrado: OFFSET_FRENTE = {self.offset:+.2f} rad')

    def parar_y_esperar(self):
        self.pub.publish(Twist())
        self.pausa_hasta = time.time() + ESPERA

    def vigilar(self):
        if self.objetivos is None:
            print('Esperando /overhead_camera/estado...')
        elif self.robot is None:
            print(f'La camara no ve el ArUco {ROBOT_ID}')
        elif not self.terminado and time.time() - self.t_robot > 1.0:
            self.pub.publish(Twist())
            print('No veo el robot')

    def control(self):
        if self.terminado or time.time() < self.pausa_hasta:
            return

        nombre = RUTA[self.paso]
        ox, oy = self.objetivos[nombre]
        rx, ry, ryaw = self.robot

        # Error de posicion (m) y de rumbo (rad)
        ex, ey = ox - rx, oy - ry
        dist = math.hypot(ex, ey)
        err_rumbo = normalizar(math.atan2(ey, ex) - (ryaw + self.offset))
        self.log.write(f'{time.time() - self.t0:.2f},{nombre},{dist:.3f}\n')

        if dist < UMBRAL:
            self.parar_y_esperar()
            print(f'{nombre} alcanzado')
            self.paso += 1
            self.estado = 'girar'
            if self.paso == len(RUTA):
                print('Ruta completada')
                self.terminado = True
            return

        cmd = Twist()
        if self.estado == 'girar':
            if abs(err_rumbo) < ALINEADO:
                self.parar_y_esperar()
                self.estado = 'avanzar'
                print(f'-> {nombre}: encarado, avanzo')
                return
            cmd.angular.z = limitar(FACTOR_GIRO * K_W * err_rumbo, W_MIN, W_MAX)

        else:  # avanzar
            if abs(err_rumbo) > ANG_AVANCE:
                self.parar_y_esperar()
                self.estado = 'girar'
                print(f'-> {nombre}: desviado, vuelvo a girar')
                return
            cmd.linear.x = min(V_MAX, K_V * dist)
            if abs(err_rumbo) > ZONA_MUERTA:
                cmd.angular.z = FACTOR_GIRO * K_W_AVANCE * err_rumbo

        self.pub.publish(cmd)
        print(f'-> {nombre} [{self.estado}]: error {dist:.2f} m, rumbo {err_rumbo:+.2f} rad')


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
