import cv2
import numpy as np
import os

# 1. Cargar calibración .yml generada por el script anterior
archivo_yml = "camera_calibration.yml"
fs = cv2.FileStorage(archivo_yml, cv2.FILE_STORAGE_READ)
if not fs.isOpened():
    print(f"Error: Ejecuta primero 'calibrate_camara.py' para generar '{archivo_yml}'")
    exit()

camera_matrix = fs.getNode("camera_matrix").mat()
dist_coeffs = fs.getNode("distortion_coefficients").mat()
fs.release()

# 2. Cargar imagen de prueba
ruta_imagen = "./Imagenes_calibracion/2026-10-08-185355.jpg"
img_original = cv2.imread(ruta_imagen)
h, w = img_original.shape[:2]

# 3. Aplicar desdistorsión
new_camera_matrix, _ = cv2.getOptimalNewCameraMatrix(camera_matrix, dist_coeffs, (w, h), 0, (w, h))
img_rectificada = cv2.undistort(img_original, camera_matrix, dist_coeffs, None, new_camera_matrix)

# 4. Dibujar línea amarilla de control
orig_linea = img_original.copy()
rect_linea = img_rectificada.copy()
y_ref = int(h * 0.315)
COLOR = (0, 255, 255)

cv2.line(orig_linea, (0, y_ref), (w, y_ref), COLOR, 3, cv2.LINE_AA)
cv2.line(rect_linea, (0, y_ref), (w, y_ref), COLOR, 3, cv2.LINE_AA)

cv2.putText(orig_linea, "1. Original (Linea Curva)", (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
cv2.putText(rect_linea, "2. Rectificada (Linea Recta)", (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

# 5. Mostrar ventana comparativa
comparativa = np.hstack((orig_linea, rect_linea))
ancho_laptop = 1280
alto_laptop = int(comparativa.shape[0] * (ancho_laptop / comparativa.shape[1]))
comparativa_res = cv2.resize(comparativa, (ancho_laptop, alto_laptop))

cv2.imshow("Demostracion PBI 2.3 - Comparativa de Rectificacion", comparativa_res)
cv2.waitKey(0)
cv2.destroyAllWindows()
