# Proyectos3-G06

Bruno Marin Baixuali, Andreu Saez Candel y Mariam Boudallaa

Cada sprint es un workspace de ROS 2 independiente: se compila dentro de su carpeta.

| Carpeta | Contenido | Paquetes (`src/`) |
|---|---|---|
| `Sprint1/` | Turtlesim | `g06_prii3_turtlesim` |
| `Sprint2/` | Calibración de cámara y ArUco | `g06_prii3_calibracion` |
| `Sprint3/` | Simulación, Nav2 y ArUco (Gazebo) | `g06_prii3_nav_turtlebot`, `g06_prii3_nav_jetbot`, `f1l3_gazebo` |

```bash
cd SprintN
colcon build
source install/setup.bash
```

Instrucciones de ejecución en el `Readme.md` de cada sprint.
