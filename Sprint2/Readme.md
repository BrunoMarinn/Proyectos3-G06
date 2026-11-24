# Sprint 2 - Grupo 06 (Calibración de cámara y ArUco)

Paquete `g06_prii3_calibracion`. No hay nodos ROS: son scripts de Python + OpenCV.
Los scripts están en `src/g06_prii3_calibracion/scripts/` y los datos en `src/g06_prii3_calibracion/data/`.

## Compilación

```bash
cd Sprint2
colcon build
source install/setup.bash
```

## Ejecución

Los scripts usan rutas relativas (`./Imagenes_calibracion`, `camera_calibration.yml`), así que hay que ejecutarlos **desde la carpeta `data/`**:

```bash
cd src/g06_prii3_calibracion/data
unzip Imagenes_calibracion.zip          # solo la primera vez
python3 ../scripts/calibrate_camara.py  # genera camera_calibration.yml
python3 ../scripts/detecta_aruco.py
```

Scripts: `calibrate_camara.py`, `encontrar.py`, `descubrir_patron.py`,
`demostracion_funcionamiento_calibracion.py`, `detecta_aruco.py`, `test_arucos.py`.
