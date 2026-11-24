# Sprint 1 - Grupo 06 (Turtlesim)

Paquete `g06_prii3_turtlesim`: nodo `draw_number` que dibuja con la tortuga y expone el servicio
`control_drawing` (`std_srvs/SetBool`) para pausar o reanudar el dibujo.

## Compilación

```bash
cd Sprint1
colcon build
source install/setup.bash
```

## Ejecución

```bash
ros2 launch g06_prii3_turtlesim turtlesim_launch.py
ros2 service call /control_drawing std_srvs/srv/SetBool "{data: false}"   # pausar
```
