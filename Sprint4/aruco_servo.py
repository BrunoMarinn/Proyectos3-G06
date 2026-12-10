import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import Twist

ROBOT_ID = 56
RUTA = [22, 20, 21, 23, 'centro']   # orden de los ArUco y vuelta al centro
CMD_VEL = '/cmd_vel'                 # en el robot real: '/robot6/cmd_vel'

OFFSET_FRENTE = math.pi  # Fase 1: el frente es contrario al eje x del marcador
FACTOR_GIRO = -1         # Fase 2: en la imagen el giro va al reves

# Control
K_W = 0.5          # ganancia de giro en el sitio
K_W_AVANCE = 0.2   # ganancia de giro mientras avanza (mas suave)
K_V = 0.001        # ganancia de avance (m/s por pixel)
W_MAX = 0.3        # rad/s
V_MAX = 0.08       # m/s
UMBRAL = 20        # px: distancia para dar el objetivo por alcanzado

# Angulos (rad)
ALINEADO = 0.15    # girando: por debajo de esto se considera encarado
ANG_AVANCE = 0.5   # avanzando: por encima de esto para y vuelve a girar
ZONA_MUERTA = 0.1  # avanzando: por debajo de esto no corrige el rumbo

# Retraso de la camara: tras parar, esperar a que llegue una imagen actualizada
ESPERA = 1.0       # s


def normalizar(a):
    return math.atan2(math.sin(a), math.cos(a))  # a [-pi, pi]


class ArucoServo(Node):
    def __init__(self):
        super().__init__('aruco_servo')
        self.pub = self.create_publisher(Twist, CMD_VEL, 10)
        self.robot = None        # [x, y, ang] del robot en la imagen
        self.t_robot = 0.0       # cuando lo vimos por ultima vez
        self.objetivos = {}      # posicion (x, y) de cada ArUco del tablero
        self.paso = 0            # indice dentro de RUTA
        self.estado = 'girar'    # 'girar' o 'avanzar'
        self.pausa_hasta = 0.0   # hasta cuando esperar quieto
        self.terminado = False
        self.t0 = time.time()
        self.log = open('error_px.csv', 'w')
        self.log.write('t,objetivo,error_px\n')

        self.create_subscription(Float32MultiArray, f'/overhead_camera/aruco_{ROBOT_ID}',
                                 self.cb_robot, 10)
        for i in [20, 21, 22, 23]:
            self.create_subscription(Float32MultiArray, f'/overhead_camera/aruco_{i}',
                                     self.cb_objetivo, 10)
        self.create_timer(0.2, self.vigilar)  # para el robot si se deja de ver

    def cb_robot(self, msg):
        self.robot = msg.data[1:4]
        self.t_robot = time.time()
        if 'centro' not in self.objetivos:  # el robot empieza en el centro
            self.objetivos['centro'] = (msg.data[1], msg.data[2])
        self.control()  # decidir solo cuando llega una imagen nueva

    def cb_objetivo(self, msg):
        # Se guarda la ultima posicion vista: si el robot tapa el ArUco, seguimos sabiendo donde esta
        self.objetivos[int(msg.data[0])] = (msg.data[1], msg.data[2])

    def parar_y_esperar(self):
        self.pub.publish(Twist())
        self.pausa_hasta = time.time() + ESPERA

    def vigilar(self):
        if self.robot is None or len(self.objetivos) < 5:
            print('Esperando a ver todos los ArUco...')
        elif not self.terminado and time.time() - self.t_robot > 1.0:
            self.pub.publish(Twist())
            print('No veo el robot')

    def control(self):
        if self.terminado or len(self.objetivos) < 5:
            return
        if time.time() < self.pausa_hasta:  # quieto, esperando imagen actualizada
            return

        nombre = RUTA[self.paso]
        ox, oy = self.objetivos[nombre]
        rx, ry, rang = self.robot

        # Error visual (pixeles) y error de rumbo
        ex, ey = ox - rx, oy - ry
        dist = math.hypot(ex, ey)
        err_rumbo = normalizar(math.atan2(ey, ex) - (rang + OFFSET_FRENTE))
        self.log.write(f'{time.time() - self.t0:.2f},{nombre},{dist:.1f}\n')

        # Llegada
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
                self.parar_y_esperar()     # comprobar con una imagen nueva antes de avanzar
                self.estado = 'avanzar'
                print(f'-> {nombre}: encarado, avanzo')
                return
            cmd.angular.z = max(-W_MAX, min(W_MAX, FACTOR_GIRO * K_W * err_rumbo))

        else:  # avanzar
            if abs(err_rumbo) > ANG_AVANCE:
                self.parar_y_esperar()     # se ha desviado mucho: volver a girar
                self.estado = 'girar'
                print(f'-> {nombre}: desviado, vuelvo a girar')
                return
            cmd.linear.x = min(V_MAX, K_V * dist)
            if abs(err_rumbo) > ZONA_MUERTA:
                cmd.angular.z = FACTOR_GIRO * K_W_AVANCE * err_rumbo

        self.pub.publish(cmd)
        print(f'-> {nombre} [{self.estado}]: error {dist:.0f} px, rumbo {err_rumbo:+.2f} rad')


rclpy.init()
nodo = ArucoServo()
try:
    while rclpy.ok() and not nodo.terminado:
        rclpy.spin_once(nodo)
except KeyboardInterrupt:
    pass
nodo.pub.publish(Twist())
nodo.log.close()
rclpy.shutdown()
