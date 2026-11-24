import cv2
import numpy as np

# --- 1. CARGAR CALIBRACIÓN (.YML) ---
archivo_yml = "camera_calibration.yml"
fs = cv2.FileStorage(archivo_yml, cv2.FILE_STORAGE_READ)

if not fs.isOpened():
    print(f"Error: No se encontró '{archivo_yml}'")
    exit()

camera_matrix = fs.getNode("camera_matrix").mat()
dist_coeffs = fs.getNode("distortion_coefficients").mat()
fs.release()

# --- 2. CARGAR IMAGEN DE PRUEBA ---
ruta_imagen = "./Imagenes_calibracion/2026-10-08-185355.jpg"
frame = cv2.imread(ruta_imagen)

if frame is None:
    print(f"Error al cargar '{ruta_imagen}'")
    exit()

h, w = frame.shape[:2]

# Rectificar imagen
new_camera_matrix, _ = cv2.getOptimalNewCameraMatrix(camera_matrix, dist_coeffs, (w, h), 0, (w, h))
frame_rect = cv2.undistort(frame, camera_matrix, dist_coeffs, None, new_camera_matrix)
gray = cv2.cvtColor(frame_rect, cv2.COLOR_BGR2GRAY)

# --- 3. DETECTAR ARUCOS ---
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
aruco_params = cv2.aruco.DetectorParameters()
TAMANO_ARUCO_M = 0.06  # 6 cm de lado

try:
    detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
    corners, ids, rejected = detector.detectMarkers(gray)
except AttributeError:
    corners, ids, rejected = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)

# --- 4. CÁLCULO DE POSE 3D COMPATIBLE CON OPENCV MODERNO ---
def estimar_pose_3d(corner, tamaño_m, K, dist):
    puntos_3d = np.array([
        [-tamaño_m / 2.0,  tamaño_m / 2.0, 0],
        [ tamaño_m / 2.0,  tamaño_m / 2.0, 0],
        [ tamaño_m / 2.0, -tamaño_m / 2.0, 0],
        [-tamaño_m / 2.0, -tamaño_m / 2.0, 0]
    ], dtype=np.float32)
    
    _, rvec, tvec = cv2.solvePnP(puntos_3d, corner[0], K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return rvec, tvec

if ids is not None:
    # Aplanar vector de IDs para evitar el error de índice escalar
    ids_planos = np.ravel(ids)
    
    print(f" Se han detectado {len(ids_planos)} marcadores ArUco.")

    # Dibujar bordes e IDs
    cv2.aruco.drawDetectedMarkers(frame_rect, corners, ids)

    for i in range(len(ids_planos)):
        # Estimar pose 3D
        rvec, tvec = estimar_pose_3d(corners[i], TAMANO_ARUCO_M, camera_matrix, dist_coeffs)

        # Dibujar ejes 3D (Rojo=X, Verde=Y, Azul=Z)
        cv2.drawFrameAxes(frame_rect, camera_matrix, dist_coeffs, rvec, tvec, 0.05)

        # Extraer ID de forma segura
        aruco_id = int(ids_planos[i])
        posicion = tvec.flatten()
        print(f" -> ArUco ID: {aruco_id} | Posición 3D (X, Y, Z metros): {posicion}")

        # Mostrar texto con el ID sobre la imagen
        c = corners[i][0][0]
        cv2.putText(frame_rect, f"ID: {aruco_id}", (int(c[0]), int(c[1]) - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

# --- 5. MOSTRAR RESULTADO EN PANTALLA ---
ancho_laptop = 1280
alto_laptop = int(h * (ancho_laptop / w))
frame_res = cv2.resize(frame_rect, (ancho_laptop, alto_laptop))

cv2.imshow("PBI 2.3 - Deteccion ArUco y Ejes 3D", frame_res)
cv2.waitKey(0)
cv2.destroyAllWindows()
