import cv2
import numpy as np

# 1. CARGAR PARÁMETROS DE CALIBRACIÓN (.YML) -> Estos son los parametros corregidos
archivo_yml = "camera_calibration.yml"
fs = cv2.FileStorage(archivo_yml, cv2.FILE_STORAGE_READ)

if not fs.isOpened():
    print(f"Error: No se encontró '{archivo_yml}'. Asegúrate de ejecutar primero la calibración.")
    exit()

camera_matrix = fs.getNode("camera_matrix").mat()
dist_coeffs = fs.getNode("distortion_coefficients").mat()
fs.release()

# 2. CONFIGURACIÓN ARUCO Y FUNCIÓN DE POSE 3D 
#Empieza cargando eñ diccionario de los marcadores ArUco
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100) #<---
aruco_params = cv2.aruco.DetectorParameters()
TAMANO_ARUCO_M = 0.06  # Tamaño real del lado del ArUco (6 cm = 0.06 m)
aruco_params.minMarkerPerimeterRate = 0.01
aruco_params.minDistanceToBorder = 0
aruco_params.adaptiveThreshWinSizeMin = 3
aruco_params.adaptiveThreshWinSizeMax = 23
aruco_params.adaptiveThreshWinSizeStep = 4
aruco_params.polygonalApproxAccuracyRate = 0.03
try:
    #Le dice que encuentre marcadores super pequeños, lejanos o con sombras.
    aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
except AttributeError:
    passTAMANO_ARUCO_M = 0.06


# Función de estimación de pose 3D con solvePnP (idéntica a test_arucos.py)
#Aqui ya sabemos que un aruco mide 6cm en el mundo real. Con solo mirar las 4 esquinas en la pantalla, calcula exactamente a cuantos metros de distancia está el ArUco y que tan inclinado está.
def estimar_pose_3d(corner, tamaño_m, K, dist):
    puntos_3d = np.array([
        [-tamaño_m / 2.0,  tamaño_m / 2.0, 0],
        [ tamaño_m / 2.0,  tamaño_m / 2.0, 0],
        [ tamaño_m / 2.0, -tamaño_m / 2.0, 0],
        [-tamaño_m / 2.0, -tamaño_m / 2.0, 0]
    ], dtype=np.float32)
    # tvec: distancia
    # rvec: inclinacion
    _, rvec, tvec = cv2.solvePnP(puntos_3d, corner[0], K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return rvec, tvec

# --- 3. INICIALIZAR CAPTURA DE CÁMARA DEL ROBOT EN TIEMPO REAL ---
# Usa 0 para la cámara web integrada/USB del robot
cap = cv2.VideoCapture(1)

if not cap.isOpened():
    print("Error: No se pudo conectar con el dispositivo de cámara.")
    exit()

print(" INICIANDO DETECCIÓN ARUCO Y EJES 3D EN VIVO")
print(" Presiona la tecla 'q' en la ventana para salir.")

# --- 4. BUCLE PRINCIPAL DE PROCESAMIENTO EN DIRECTO ---
while True:
    ret, frame = cap.read()
    if not ret:
        print("Error al recibir fotograma de la cámara.")
        break

    h, w = frame.shape[:2]

    # Rectificar la distorsión del fotograma en tiempo real
    new_camera_matrix, _ = cv2.getOptimalNewCameraMatrix(camera_matrix, dist_coeffs, (w, h), 0, (w, h))
    #pone los lentes al fotograma actual para enderezarlo y lo pasa a blanco y negro
    frame_rect = cv2.undistort(frame, camera_matrix, dist_coeffs, None, new_camera_matrix)
    gray = cv2.cvtColor(frame_rect, cv2.COLOR_BGR2GRAY)

    # Detectar marcadores ArUco
    try:
        detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
        corners, ids, rejected = detector.detectMarkers(gray)
    except AttributeError:
        corners, ids, rejected = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)

    # Si se detectan marcadores en el fotograma actual
    if ids is not None:
        ids_planos = np.ravel(ids)
        
        # Dibujar bordes de los ArUcos de color verde para mostrar que los ha detectado
        cv2.aruco.drawDetectedMarkers(frame_rect, corners, ids)

        for i in range(len(ids_planos)):
            # Estimar la pose 3D con solvePnP
            rvec, tvec = estimar_pose_3d(corners[i], TAMANO_ARUCO_M, camera_matrix, dist_coeffs)

            # Dibujar ejes 3D de orientación (Rojo=X, Verde=Y, Azul=Z)
            cv2.drawFrameAxes(frame_rect, camera_matrix, dist_coeffs, rvec, tvec, 0.05)

            # Extraer ID y posición 3D
            aruco_id = int(ids_planos[i])
            posicion = tvec.flatten()

            # Imprimir posición por terminal en tiempo real
            print(f"[EN VIVO] ArUco ID: {aruco_id} | Posición 3D -> X: {posicion[0]:.2f}m, Y: {posicion[1]:.2f}m, Z: {posicion[2]:.2f}m")

            # Escribir el ID encima del marcador en la ventana
            c = corners[i][0][0]
            cv2.putText(frame_rect, f"ID: {aruco_id}", (int(c[0]), int(c[1]) - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    # Mostrar ventana gráfica con la señal de cámara procesada
    cv2.imshow("PBI 2.3 - Detección ArUco en Vivo (Robot)", frame_rect)

    # Salir inmediatamente al pulsar la tecla 'q'
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# 5. LIBERAR RECURSOS
cap.release()
cv2.destroyAllWindows()
