import cv2
import numpy as np
import glob
import os

# --- 1. CARGAR TODAS LAS IMÁGENES ---
CARPETA = './Imagenes_calibracion'
EXTENSION = '*.jpg'
imagenes = sorted(glob.glob(os.path.join(CARPETA, EXTENSION)))

if not imagenes:
    print(f"Error: No se encontraron imágenes en '{CARPETA}'")
    exit()

print(f"Cargadas {len(imagenes)} imágenes. Analizando dimensiones de mayor a menor...\n")

# --- 2. GENERAR Y ORDENAR COMBINACIONES DE MAYOR A MENOR ÁREA ---
posibilidades = []
for c in range(6, 15):
    for r in range(4, 11):
        posibilidades.append((c, r))

# Ordenar de mayor a menor área (cols * rows)
posibilidades.sort(key=lambda x: x[0] * x[1], reverse=True)

# Cargar imágenes en grises a memoria para acelerar el análisis
imgs_gray = []
for path in imagenes:
    img = cv2.imread(path)
    if img is not None:
        imgs_gray.append((os.path.basename(path), cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), img))

resultados = {}
print("Procesando combinaciones (esto tomará unos segundos)...")

for cols, rows in posibilidades:
    detectadas = 0
    for name, gray, _ in imgs_gray:
        try:
            ret, _ = cv2.findChessboardCornersSB(gray, (cols, rows), cv2.CALIB_CB_EXHAUSTIVE)
        except AttributeError:
            ret, _ = cv2.findChessboardCorners(gray, (cols, rows))
        if ret:
            detectadas += 1
    
    # Solo registramos dimensiones que se detecten en más de 5 fotos
    if detectadas > 5:
        resultados[(cols, rows)] = detectadas
        print(f"  -> Tablero de {cols}x{rows} esquinas: detectado en {detectadas} / {len(imgs_gray)} fotos")

if not resultados:
    print("\nNo se detectó ningún patrón con más de 5 imágenes. Revisa las fotos de la carpeta.")
    exit()

# Seleccionar la mejor dimensión (la que tenga más detecciones entre las de área grande)
mejor_dimension = max(resultados.keys(), key=lambda k: (resultados[k], k[0] * k[1]))
mejor_cols, mejor_rows = mejor_dimension

print(f"\n==================================================")
print(f"¡TAMAÑO REAL IDENTIFICADO: {mejor_cols} COLUMNAS x {mejor_rows} FILAS!")
print(f"Detectado con éxito en {resultados[mejor_dimension]} de {len(imgs_gray)} imágenes.")
print(f"==================================================\n")

# --- 3. EJECUTAR CALIBRACIÓN CON LA DIMENSIÓN EXACTA ---
TAMANO_CUADRADO_MM = 20
objp = np.zeros((mejor_rows * mejor_cols, 3), np.float32)
objp[:, :2] = np.mgrid[0:mejor_cols, 0:mejor_rows].T.reshape(-1, 2) * TAMANO_CUADRADO_MM

objpoints = []
imgpoints = []
sample_img = None

for name, gray, img in imgs_gray:
    try:
        ret, corners = cv2.findChessboardCornersSB(gray, (mejor_cols, mejor_rows), cv2.CALIB_CB_EXHAUSTIVE)
    except AttributeError:
        ret, corners = cv2.findChessboardCorners(gray, (mejor_cols, mejor_rows))
    
    if ret:
        objpoints.append(objp)
        imgpoints.append(corners)
        if sample_img is None:
            sample_img = img

h, w = imgs_gray[0][1].shape

# Configuración para centrar la imagen y eliminar deformaciones
focal_estimada = w
camera_matrix_init = np.array([
    [focal_estimada, 0, w / 2.0],
    [0, focal_estimada, h / 2.0],
    [0, 0, 1.0]
], dtype=np.float64)

flags = (cv2.CALIB_USE_INTRINSIC_GUESS + 
         cv2.CALIB_FIX_PRINCIPAL_POINT + 
         cv2.CALIB_ZERO_TANGENT_DIST + 
         cv2.CALIB_FIX_K3)

ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
    objpoints, imgpoints, (w, h), camera_matrix_init, None, flags=flags
)

print(f"Calibración completada con éxito. Error medio de precisión: {ret:.3f} píxeles")

# Guardar archivo .yml exigido en el PBI 2.3
archivo_yml = "camera_calibration.yml"
fs = cv2.FileStorage(archivo_yml, cv2.FILE_STORAGE_WRITE)
fs.write("camera_matrix", camera_matrix)
fs.write("distortion_coefficients", dist_coeffs)
fs.release()
print(f"Archivo de calibración guardado como '{archivo_yml}'")

# --- 4. RECTIFICACIÓN CENTRADA Y PLANA ---
new_camera_matrix, roi = cv2.getOptimalNewCameraMatrix(camera_matrix, dist_coeffs, (w, h), 0, (w, h))
undistorted = cv2.undistort(sample_img, camera_matrix, dist_coeffs, None, new_camera_matrix)

comparativa = np.hstack((sample_img, undistorted))
cv2.putText(comparativa, "Original (Con Distorsion)", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
cv2.putText(comparativa, "Rectificada (Correcta)", (w + 20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

cv2.imshow("Rectificacion Final Eurobot 2026", comparativa)
cv2.waitKey(0)
cv2.destroyAllWindows()
