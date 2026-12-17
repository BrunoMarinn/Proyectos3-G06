# Sprint 4 – Visión y navegación (Grupo G06)

Nodos de ROS 2 Humble para detectar los ArUco del tablero de Eurobot con la cámara cenital y para llevar el robot desde el centro a los ArUco 22, 20, 21 y 23 y de vuelta al centro, de dos formas: con odometría (Nav2) y con visión.

Todas las demos se lanzan desde un único fichero: `demo.launch.py`.

## Contenido

| Fichero | Para qué |
|---|---|
| `demo.launch.py` | **Launch único** de todas las demos (PBI 4.4) |
| `aruco_camara.py` | PBI 4.1: detecta los ArUco (`DICT_4X4_100`) y publica `/overhead_camera/aruco_<ID>` |
| `aruco_tour.py` | PBI 4.2: envía a Nav2 los ArUco y el centro, uno detrás de otro |
| `aruco_servo.py` | PBI 4.3 en simulación: control por visión (píxeles) |
| `aruco_servo_real.py` | PBI 4.3 en el robot real: control en la imagen de la cámara del laboratorio |
| `ver_robot.py` | Muestra la posición del robot según la cámara del laboratorio (pruebas) |
| `odom_sim.launch.py`, `odom_real.launch.py` | PBI 4.2: simulación y robot real |
| `vision_sim.launch.py`, `vision_real.launch.py` | PBI 4.3: simulación y robot real |
| `nav2_real.yaml` | Parámetros de Nav2 para el JetBot real |
| `eurobot_gazebo/` | Paquete del mundo de Gazebo, mapa del tablero y parámetros de Nav2 de la simulación |

## Instalación (ordenador)

```bash
sudo apt install ros-humble-turtlebot3-gazebo ros-humble-navigation2 ros-humble-nav2-bringup python3-opencv
git clone https://github.com/BrunoMarinn/Proyectos3-G06.git
cd Proyectos3-G06/Sprint4
colcon build
```

Hace falta OpenCV con el módulo `aruco` (`python3 -c "import cv2; cv2.aruco"` no debe dar error).

## Demos

En cada terminal, desde la carpeta `Sprint4`:

```bash
source install/setup.bash
```

### Simulación (en el ordenador)

```bash
killall -9 gzserver gzclient
export ROS_LOCALHOST_ONLY=1
ros2 launch ./demo.launch.py demo:=odom_sim      # PBI 4.2 – odometría
ros2 launch ./demo.launch.py demo:=vision_sim    # PBI 4.3 – visión
```

El robot sale en el centro del tablero mirando al lado amarillo y recorre 22 → 20 → 21 → 23 → centro.
`odom_sim` abre RViz; se puede quitar con `rviz:=false`.

### PBI 4.1 – Cámara cenital por USB (en el ordenador)

```bash
ros2 launch ./demo.launch.py demo:=camara        # si la cámara no es la 0: usb:=1
```

Se abre una ventana con los ArUco detectados. En otra terminal:

```bash
ros2 topic list | grep aruco
ros2 topic echo /overhead_camera/aruco_22
```

Cada topic publica `[id, x, y, ángulo]` (`std_msgs/Float32MultiArray`, posición en píxeles y ángulo en radianes).
Si se mueve el ArUco los valores cambian; si se tapa, a 1 s su topic desaparece de `ros2 topic list`.

### Robot real (en el JetBot)

En cada terminal del robot:

```bash
export ROS_DOMAIN_ID=28
export ROS_LOCALHOST_ONLY=0
source ~/ros2_ws/install/setup.bash          # driver del JetBot
cd ~/G06_ws/Proyectos3-G06/Sprint4
```

Colocar el robot **en el centro del tablero, mirando al lado amarillo**, y lanzar:

```bash
ros2 launch ./demo.launch.py demo:=odom_real     # PBI 4.2 – odometría (Nav2)
ros2 launch ./demo.launch.py demo:=vision_real   # PBI 4.3 – visión
```

Todo lo del robot va en el namespace `/robot6` (G06): el driver escucha en `/robot6/cmd_vel`, para no mover los robots de otros grupos.

## Cómo funciona

**PBI 4.2 – Odometría.** Nav2 con el mapa del tablero (`eurobot_gazebo/maps`) y sin AMCL: la transformada `map → odom` es fija y sitúa el robot en el centro (1,5, 1,0) mirando al amarillo. `aruco_tour.py` envía cada punto a la acción `navigate_to_pose`. Al no corregir con sensores externos, el error de la odometría se acumula durante el recorrido.

**PBI 4.3 – Visión.**
- *Simulación* (`aruco_servo.py`): usa los topics de `aruco_camara.py`. Gira hasta apuntar al ArUco, avanza y para al llegar. Como la cámara de Gazebo llega con retraso, se para y espera una imagen nueva antes de decidir.
- *Real* (`aruco_servo_real.py`): usa `/overhead_camera/estado` de la cámara del laboratorio. Al arrancar calibra cómo está girado el ArUco sobre el robot. Después gira hasta que el frente del robot apunta al ArUco de la mesa en la imagen y avanza hasta que el ArUco del robot lo tapa.

## Parámetros a revisar

- `aruco_servo_real.py`: `ROBOT_ID` (ArUco de nuestro robot, ahora 56) y `FACTOR_GIRO`.
- `aruco_camara.py` / `aruco_servo.py`: `ROBOT_ID = 56` en simulación.
- `nav2_real.yaml`: `robot_base_frame` (frame del driver del JetBot).
